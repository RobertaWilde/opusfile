/*
 * Unit, boundary and performance tests for the correlation-guided seam
 * cross-fade / phase alignment / quality ledger module
 * (include/opusfile_seam.h, src/opusseam.c).
 *
 * Required boundary cases, covered one by one:
 *   1. seam at silence                 (test_silence_seam)
 *   2. the two segments have different sample rates
 *                                      (test_different_rates)
 *   3. overlay length is 0              (test_zero_fade)
 *   4. the correlation peak is not unique
 *                                      (test_nonunique_peak)
 * Plus record structure/CSV, exact peak recovery and overlay placement,
 * stereo and zone-metric checks, batch/chain API checks and the
 * performance gate of 1000 seams <= 1.0 s (test_performance_gate).
 *
 * Self-contained (only libc + libm):
 *   cc -std=c11 -O2 -Wall -Wextra -Iinclude \
 *      tests/opusseam_test.c src/opusseam.c -lm -o /tmp/opusseam_test
 */

#define _GNU_SOURCE
#define _USE_MATH_DEFINES

#include "opusfile_seam.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(_WIN32)
#include <windows.h>
#else
#include <time.h>
#endif

static int g_failures;
static int g_checks;

#define CHECK(cond)                                                            \
   do {                                                                       \
      ++g_checks;                                                             \
      if (!(cond))                                                            \
      {                                                                       \
         printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);           \
         ++g_failures;                                                       \
      }                                                                       \
   } while (0)

#define CHECK_NEAR(got, expected, tol)                                         \
   do {                                                                       \
      double got_ = (double)(got);                                            \
      double exp_ = (double)(expected);                                       \
      ++g_checks;                                                             \
      if (!(fabs(got_ - exp_) <= (double)(tol)))                              \
      {                                                                       \
         printf("  FAIL %s:%d: %s = %.9g, expected %.9g +- %.9g\n",            \
                __FILE__, __LINE__, #got, got_, exp_, (double)(tol));         \
         ++g_failures;                                                       \
      }                                                                       \
   } while (0)

static float *
xcalloc_frames(size_t frames, int channels)
{
   float *p = (float *)calloc(frames * (size_t)channels, sizeof(float));
   if (p == NULL)
   {
      fprintf(stderr, "out of memory allocating %lu frames\n",
              (unsigned long)frames);
      exit(2);
   }
   return p;
}

static double
bench_now_seconds(void)
{
#if defined(_WIN32)
   LARGE_INTEGER freq;
   LARGE_INTEGER counter;
   QueryPerformanceFrequency(&freq);
   QueryPerformanceCounter(&counter);
   return (double)counter.QuadPart / (double)freq.QuadPart;
#else
   struct timespec ts;
   clock_gettime(CLOCK_MONOTONIC, &ts);
   return (double)ts.tv_sec + (double)ts.tv_nsec / 1.0e9;
#endif
}

static int
all_finite(const float *pcm, size_t count)
{
   size_t i;
   for (i = 0; i < count; i++)
   {
      if (!isfinite(pcm[i]))
         return 0;
   }
   return 1;
}

static float
tone(float phase, double amplitude)
{
   return (float)(amplitude * sin(phase));
}

/* Deterministic LCG + one-pole low-pass: a smooth broadband signature
 * with a single sharp correlation peak and modest sample slopes. */
static uint32_t g_lcg_state = 0x12345678u;

static float
smooth_signature_sample(void)
{
   static double lowpass = 0.0;
   double white;
   g_lcg_state = g_lcg_state * 1664525u + 1013904223u;
   white = (double)((g_lcg_state >> 8) & 0x00FFFFFFu) /
           (double)0x01000000u * 2.0 - 1.0;
   lowpass += 0.10 * (white - lowpass);
   return (float)lowpass;
}

/* ---- section 0: the required record structure ------------------------ */

static void
test_record_structure(void)
{
   const char *header = opus_seam_record_csv_header();

   printf("[0] record structure / CSV columns\n");
   CHECK(offsetof(OpusSeamRecord, seam_index) == 0);
   CHECK(offsetof(OpusSeamRecord, correlation_peak) <
         offsetof(OpusSeamRecord, fade_length));
   CHECK(offsetof(OpusSeamRecord, fade_length) <
         offsetof(OpusSeamRecord, residual_discontinuity));
   printf("    csv header: %s\n", header);

   {
      OpusSeamRecord rec;
      char row[1024];
      int n;
      const char expected_header[] =
         "seam_index,correlation_peak,fade_length,residual_discontinuity,";
      memset(&rec, 0, sizeof(rec));
      rec.seam_index = 7;
      rec.correlation_peak = -13;
      rec.fade_length = 256;
      rec.residual_discontinuity = 0.0125;
      n = opus_seam_record_to_csv(&rec, row, sizeof(row));
      CHECK(n > 0);
      CHECK(strncmp(row, "7,-13,256,0.0125", 16) == 0);
      printf("    sample row : %s\n", row);
      CHECK(opus_seam_record_to_csv(&rec, row, 8) < 0);
      CHECK(strncmp(header, expected_header,
                    sizeof(expected_header) - 1) == 0);
   }

   CHECK(opus_seam_crossfade(NULL, NULL, NULL, NULL) ==
         OPUS_SEAM_EINVAL);
   CHECK(opus_seam_process_batch(NULL, -1, NULL, NULL, 0) ==
         OPUS_SEAM_EINVAL);
   CHECK(opus_seam_chain(NULL, 0, NULL, NULL, NULL, NULL, NULL, NULL, 0) ==
         OPUS_SEAM_EINVAL);
}

/* ---- boundary 1: seam at silence ------------------------------------- */

static OpusSeamRecord g_boundary_rows[4];

static void
test_silence_seam(void)
{
   enum { RATE = 48000, N = 2048 };
   float *a = xcalloc_frames((size_t)N, 1);
   float *b = xcalloc_frames((size_t)N, 1);
   OpusSeamSegment sa;
   OpusSeamSegment sb;
   OpusSeamConfig cfg;
   OpusSeamResult res;
   int n;
   double expected;

   printf("[1] boundary: seam at silence\n");
   /* A: tone in the first half, digital silence over the last 1024
    * frames (the correlation window). */
   for (n = 0; n < 1024; n++)
      a[n] = tone(2.0 * M_PI * 440.0 * (double)n / RATE, 0.6);
   /* B: silence over the first 1024 frames, tone afterwards starting
    * at phase 0. */
   for (n = 1024; n < N; n++)
      b[n] = tone(2.0 * M_PI * 440.0 * (double)(n - 1024) / RATE, 0.6);

   sa.samples = a; sa.frames = (size_t)N; sa.channels = 1;
   sa.sample_rate = RATE;
   sb.samples = b; sb.frames = (size_t)N; sb.channels = 1;
   sb.sample_rate = RATE;

   opus_seam_config_init(&cfg);
   memset(&res, 0, sizeof(res));
   CHECK(opus_seam_crossfade(&sa, &sb, &cfg, &res) == OPUS_SEAM_OK);
   CHECK((res.record.flags & OPUS_SEAM_FLAG_SILENT) != 0);
   /* Default geometry: W=512, automatic fade min(20 ms, W)=512, and the
    * silent peak at lag 0 places B at offset b0 = W + 0 - L = 0. */
   CHECK(res.record.fade_length == 512);
   CHECK(res.record.overlay_offset == 0);
   CHECK(res.frames == (size_t)(N + N - 0 - 512));
   CHECK(all_finite(res.samples, res.frames));
   CHECK(res.record.residual_discontinuity < 1.0e-9);
   /* The B tone starts at B frame 1024; with L=512 and b0=0 the B suffix
    * is appended at output frame N + (1024 - 512) = 2560. */
   expected = 0.6 * sin(2.0 * M_PI * 440.0 / RATE);
   CHECK_NEAR(res.samples[2560], 0.0, 1.0e-9);
   CHECK_NEAR(res.samples[2561], expected, 1.0e-6);
   CHECK_NEAR(res.samples[2562],
              0.6 * sin(2.0 * M_PI * 440.0 * 2.0 / RATE), 1.0e-6);
   printf("    peak=%d fade=%d b0=%d residual=%.3g frames=%lu\n",
          res.record.correlation_peak, res.record.fade_length,
          res.record.overlay_offset, res.record.residual_discontinuity,
          (unsigned long)res.frames);
   g_boundary_rows[0] = res.record;
   opus_seam_result_clear(&res);
   free(a);
   free(b);
}

/* ---- boundary 2: different sample rates ------------------------------ */

static void
run_rate_case(int rate_a, int n_a, int freq_a, int rate_b, int n_b,
              int forced_rate, const char *label)
{
   float *a = xcalloc_frames((size_t)n_a, 1);
   float *b = xcalloc_frames((size_t)n_b, 1);
   OpusSeamSegment sa;
   OpusSeamSegment sb;
   OpusSeamConfig cfg;
   OpusSeamResult res;
   int n;

   for (n = 0; n < n_a; n++)
      a[n] = tone(2.0 * M_PI * freq_a * (double)n / rate_a, 0.7);
   for (n = 0; n < n_b; n++)
      b[n] = tone(2.0 * M_PI * freq_a * (double)n / rate_b + 0.9, 0.7);

   sa.samples = a; sa.frames = (size_t)n_a; sa.channels = 1;
   sa.sample_rate = rate_a;
   sb.samples = b; sb.frames = (size_t)n_b; sb.channels = 1;
   sb.sample_rate = rate_b;

   opus_seam_config_init(&cfg);
   if (forced_rate > 0)
      cfg.sample_rate = forced_rate;
   memset(&res, 0, sizeof(res));
   CHECK(opus_seam_crossfade(&sa, &sb, &cfg, &res) == OPUS_SEAM_OK);
   CHECK(res.sample_rate == (forced_rate > 0 ? forced_rate : rate_a));
   CHECK((res.record.flags & OPUS_SEAM_FLAG_RATE_CONVERTED) != 0);
   CHECK(all_finite(res.samples, res.frames));
   CHECK(res.record.residual_discontinuity < 0.25);
   CHECK(res.record.residual_discontinuity < res.record.pre_discontinuity);
   printf("    %-28s %d->%d Hz: out=%d Hz frames=%lu peak=%d fade=%d "
          "pre=%.4f residual=%.4f\n",
          label, rate_a, rate_b, res.sample_rate,
          (unsigned long)res.frames,
          res.record.correlation_peak, res.record.fade_length,
          res.record.pre_discontinuity, res.record.residual_discontinuity);
   if (strcmp(label, "48k/44.1k default out") == 0)
      g_boundary_rows[1] = res.record;
   opus_seam_result_clear(&res);
   free(a);
   free(b);
}

static void
test_different_rates(void)
{
   printf("[2] boundary: different sample rates\n");
   run_rate_case(48000, 4800, 440, 44100, 4410, 0,
                 "48k/44.1k default out");
   run_rate_case(8000, 8000, 300, 48000, 24000, 0,
                 "8k/48k downsample B");
   run_rate_case(48000, 4800, 440, 44100, 4410, 22050,
                 "forced 22.05k out");
}

/* ---- boundary 3: overlay length 0 ------------------------------------- */

static void
test_zero_fade(void)
{
   enum { RATE = 48000, N = 4800 };
   float *a = xcalloc_frames((size_t)N, 1);
   float *b = xcalloc_frames((size_t)N, 1);
   OpusSeamSegment sa;
   OpusSeamSegment sb;
   OpusSeamConfig cfg;
   OpusSeamResult hard;
   OpusSeamResult smooth;
   double omega;
   double phi_a;
   int n;

   printf("[3] boundary: overlay length 0 (hard concat vs crossfade)\n");
   omega = 2.0 * M_PI * 440.0 / RATE;
   /* Choose A's phase so its last sample is +0.8... */
   phi_a = M_PI / 2.0 - omega * (double)(N - 1);
   for (n = 0; n < N; n++)
      a[n] = tone(omega * (double)n + phi_a, 0.8);
   /* ...and B starts at -0.8: the worst possible junction step (1.6). */
   for (n = 0; n < N; n++)
      b[n] = tone(omega * (double)n - M_PI / 2.0, 0.8);
   CHECK_NEAR(a[N - 1], 0.8, 1.0e-5);
   CHECK_NEAR(b[0], -0.8, 1.0e-5);

   sa.samples = a; sa.frames = (size_t)N; sa.channels = 1;
   sa.sample_rate = RATE;
   sb.samples = b; sb.frames = (size_t)N; sb.channels = 1;
   sb.sample_rate = RATE;

   opus_seam_config_init(&cfg);
   cfg.fade_length = OPUS_SEAM_FADE_NONE;
   memset(&hard, 0, sizeof(hard));
   CHECK(opus_seam_crossfade(&sa, &sb, &cfg, &hard) == OPUS_SEAM_OK);
   CHECK(hard.record.fade_length == 0);
   CHECK((hard.record.flags & OPUS_SEAM_FLAG_ZERO_FADE) != 0);
   CHECK(hard.frames == (size_t)(2 * N));
   CHECK(hard.samples[N - 1] == a[N - 1]);
   CHECK(hard.samples[N] == b[0]);
   CHECK(hard.record.residual_discontinuity > 1.5);
   CHECK_NEAR(hard.record.residual_discontinuity,
              hard.record.pre_discontinuity, 1.0e-9);
   printf("    hard concat: pre=%.4f residual=%.4f (click preserved)\n",
          hard.record.pre_discontinuity,
          hard.record.residual_discontinuity);
   g_boundary_rows[2] = hard.record;
   opus_seam_result_clear(&hard);

   opus_seam_config_init(&cfg);
   cfg.correlation_window = 1024;
   cfg.max_shift = 128;
   cfg.fade_length = 960;
   memset(&smooth, 0, sizeof(smooth));
   CHECK(opus_seam_crossfade(&sa, &sb, &cfg, &smooth) == OPUS_SEAM_OK);
   CHECK(smooth.record.fade_length == 960);
   CHECK(all_finite(smooth.samples, smooth.frames));
   CHECK(smooth.record.residual_discontinuity < 0.15);
   CHECK(smooth.record.residual_discontinuity <
         0.1 * g_boundary_rows[2].residual_discontinuity);
   printf("    crossfade  : peak=%d fade=%d residual=%.4f "
          "(click removed)\n",
          smooth.record.correlation_peak, smooth.record.fade_length,
          smooth.record.residual_discontinuity);
   opus_seam_result_clear(&smooth);
   free(a);
   free(b);
}

/* ---- boundary 4: non-unique correlation peak ------------------------ */

static void
test_nonunique_peak(void)
{
   enum { RATE = 8000, FREQ = 200, PERIOD = 40, N = 4000 };
   float *a = xcalloc_frames((size_t)N, 1);
   float *b = xcalloc_frames((size_t)N, 1);
   OpusSeamSegment sa;
   OpusSeamSegment sb;
   OpusSeamConfig cfg;
   OpusSeamResult r1;
   OpusSeamResult r2;
   int n;

   printf("[4] boundary: non-unique correlation peak (periodic tone)\n");
   CHECK(N % PERIOD == 0);
   for (n = 0; n < N; n++)
   {
      float v = tone(2.0 * M_PI * FREQ * (double)n / RATE, 0.7);
      a[n] = v;
      b[n] = v;
   }
   sa.samples = a; sa.frames = (size_t)N; sa.channels = 1;
   sa.sample_rate = RATE;
   sb.samples = b; sb.frames = (size_t)N; sb.channels = 1;
   sb.sample_rate = RATE;

   opus_seam_config_init(&cfg);
   cfg.correlation_window = 400;   /* 10 exact periods */
   cfg.max_shift = 120;            /* +-3 periods */
   cfg.fade_length = 200;
   memset(&r1, 0, sizeof(r1));
   memset(&r2, 0, sizeof(r2));
   CHECK(opus_seam_crossfade(&sa, &sb, &cfg, &r1) == OPUS_SEAM_OK);
   CHECK(opus_seam_crossfade(&sa, &sb, &cfg, &r2) == OPUS_SEAM_OK);
   CHECK((r1.record.flags & OPUS_SEAM_FLAG_PEAK_AMBIGUOUS) != 0);
   CHECK(r1.record.peak_unique == 0);
   CHECK(r1.record.tied_peak_count >= 2);
   CHECK(r1.record.correlation_peak == r2.record.correlation_peak);
   CHECK(all_finite(r1.samples, r1.frames));
   CHECK(r1.record.residual_discontinuity < 0.25);
   printf("    tied_peaks=%d chosen_peak=%d ncc=%.4f unique=%d "
          "residual=%.4f (deterministic across runs)\n",
          r1.record.tied_peak_count, r1.record.correlation_peak,
          r1.record.peak_correlation, r1.record.peak_unique,
          r1.record.residual_discontinuity);
   g_boundary_rows[3] = r1.record;
   opus_seam_result_clear(&r1);
   opus_seam_result_clear(&r2);
   free(a);
   free(b);
}

/* ---- exact correlation recovery and overlay placement ---------------- */

static void
test_correlation_alignment(void)
{
   enum { SIGLEN = 8192, W = 512, K0 = 37, N = 4096, L = 256, RATE = 16000 };
   static float sig[SIGLEN];
   float *a = xcalloc_frames((size_t)N, 1);
   float *b = xcalloc_frames((size_t)N, 1);
   OpusSeamSegment sa;
   OpusSeamSegment sb;
   OpusSeamConfig cfg;
   OpusSeamResult res;
   int n;
   int base_b;

   printf("[5] correlation peak recovery + overlay placement\n");
   /* A smooth broadband signature (low-pass filtered deterministic noise):
    * its autocorrelation has one sharp dominant peak and the sample slope
    * stays small, so perfect alignment leaves a tiny metric. */
   g_lcg_state = 0x9E3779B9u;
   for (n = 0; n < SIGLEN; n++)
      sig[n] = smooth_signature_sample();
   for (n = 0; n < N; n++)
      a[n] = sig[n];
   /* B's edge window is A's edge window shifted by exactly K0 samples in
    * the correlation convention y[i+K0] == x[i]. */
   base_b = N - W - K0;
   CHECK(base_b >= 0);
   CHECK(base_b + N <= SIGLEN);
   for (n = 0; n < N; n++)
      b[n] = sig[base_b + n];

   sa.samples = a; sa.frames = (size_t)N; sa.channels = 1;
   sa.sample_rate = RATE;
   sb.samples = b; sb.frames = (size_t)N; sb.channels = 1;
   sb.sample_rate = RATE;

   opus_seam_config_init(&cfg);
   cfg.correlation_window = W;
   cfg.max_shift = 128;
   cfg.fade_length = L;
   memset(&res, 0, sizeof(res));
   CHECK(opus_seam_crossfade(&sa, &sb, &cfg, &res) == OPUS_SEAM_OK);
   CHECK(res.record.correlation_peak == K0);
   CHECK(res.record.peak_unique == 1);
   CHECK(res.record.tied_peak_count == 1);
   CHECK(res.record.peak_correlation > 0.99);
   CHECK(res.record.overlay_offset == W + K0 - L);
   CHECK(res.record.residual_discontinuity < 0.25);
   /* The blended region is the identical signature slice on both sides,
    * so the rendered junction continues the source waveform exactly. */
   CHECK_NEAR(res.samples[N - 1], sig[N - 1], 1.0e-6);
   CHECK_NEAR(res.samples[N], sig[N], 1.0e-6);
   printf("    recovered peak=%d (true %d) ncc=%.6f unique=%d b0=%d "
          "pre=%.4f residual=%.4f\n",
          res.record.correlation_peak, K0, res.record.peak_correlation,
          res.record.peak_unique,
          res.record.overlay_offset, res.record.pre_discontinuity,
          res.record.residual_discontinuity);
   opus_seam_result_clear(&res);
   free(a);
   free(b);
}

/* ---- stereo path + direct metric helper ------------------------------- */

static void
test_stereo_and_metrics(void)
{
   enum { RATE = 48000, N = 4096 };
   float *a = xcalloc_frames((size_t)N, 2);
   float *b = xcalloc_frames((size_t)N, 2);
   OpusSeamSegment sa;
   OpusSeamSegment sb;
   OpusSeamConfig cfg;
   OpusSeamResult res;
   double rms;
   double jump;
   int n;

   printf("[6] stereo interleaved path and zone metrics\n");
   for (n = 0; n < N; n++)
   {
      a[(size_t)n * 2 + 0] = tone(2.0 * M_PI * 440.0 * n / RATE, 0.6);
      a[(size_t)n * 2 + 1] = tone(2.0 * M_PI * 660.0 * n / RATE, 0.5);
      b[(size_t)n * 2 + 0] = tone(2.0 * M_PI * 440.0 * n / RATE + 0.4, 0.6);
      b[(size_t)n * 2 + 1] = tone(2.0 * M_PI * 660.0 * n / RATE + 0.7, 0.5);
   }
   sa.samples = a; sa.frames = (size_t)N; sa.channels = 2;
   sa.sample_rate = RATE;
   sb.samples = b; sb.frames = (size_t)N; sb.channels = 2;
   sb.sample_rate = RATE;

   opus_seam_config_init(&cfg);
   memset(&res, 0, sizeof(res));
   CHECK(opus_seam_crossfade(&sa, &sb, &cfg, &res) == OPUS_SEAM_OK);
   CHECK(res.channels == 2);
   CHECK(res.record.channels_out == 2);
   CHECK(all_finite(res.samples, res.frames * 2));
   CHECK(res.record.residual_discontinuity < 0.3);

   jump = opus_seam_zone_metrics(res.samples, res.frames, 2,
                                 res.record.seam_output_start,
                                 (size_t)N, &rms);
   CHECK_NEAR(jump, res.record.residual_discontinuity, 1.0e-12);
   CHECK(rms > 0.0);
   printf("    stereo residual max=%.4f rms=%.4f frames=%lu\n",
          res.record.residual_discontinuity, rms,
          (unsigned long)res.frames);
   opus_seam_result_clear(&res);
   free(a);
   free(b);
}

/* ---- batch API and record capacity ----------------------------------- */

static void
test_batch_api(void)
{
   enum { PAIRS = 6, CAP = 8 };
   OpusSeamPair pairs[PAIRS];
   OpusSeamRecord recs[CAP];
   float *storage_a[PAIRS];
   float *storage_b[PAIRS];
   OpusSeamConfig cfg;
   int i;
   int rc;

   printf("[7] batch processing and record ledger\n");
   memset(recs, 0x7F, sizeof(recs));
   opus_seam_config_init(&cfg);
   cfg.correlation_window = 256;
   cfg.max_shift = 32;
   for (i = 0; i < PAIRS; i++)
   {
      int n;
      storage_a[i] = xcalloc_frames(1024, 1);
      storage_b[i] = xcalloc_frames(1024, 1);
      for (n = 0; n < 1024; n++)
      {
         storage_a[i][n] = tone(2.0 * M_PI * (300 + 20 * i) * n / 8000.0,
                                0.5);
         storage_b[i][n] = tone(2.0 * M_PI * (300 + 20 * i) * n / 8000.0 +
                                0.3 * i, 0.5);
      }
      pairs[i].a.samples = storage_a[i];
      pairs[i].a.frames = 1024;
      pairs[i].a.channels = 1;
      pairs[i].a.sample_rate = 8000;
      pairs[i].b.samples = storage_b[i];
      pairs[i].b.frames = 1024;
      pairs[i].b.channels = 1;
      pairs[i].b.sample_rate = 8000;
   }

   rc = opus_seam_process_batch(pairs, PAIRS, &cfg, recs, CAP);
   CHECK(rc == PAIRS);
   for (i = 0; i < PAIRS; i++)
   {
      CHECK(recs[i].seam_index == i);
      CHECK(isfinite(recs[i].residual_discontinuity));
      CHECK(recs[i].fade_length > 0);
   }

   /* Capacity smaller than count: processing still completes; only the
    * first CAP rows are stored. */
   memset(recs, 0, sizeof(recs));
   rc = opus_seam_process_batch(pairs, PAIRS, &cfg, recs, 3);
   CHECK(rc == PAIRS);
   CHECK(recs[0].seam_index == 0);
   CHECK(recs[2].seam_index == 2);

   /* NULL records is allowed (full processing without a ledger). */
   rc = opus_seam_process_batch(pairs, PAIRS, &cfg, NULL, 0);
   CHECK(rc == PAIRS);

   for (i = 0; i < PAIRS; i++)
   {
      free(storage_a[i]);
      free(storage_b[i]);
   }
}

/* ---- performance gate: 1000 seams <= 1 s ----------------------------- */

static void
test_performance_gate(void)
{
   enum {
      PERF_SEAMS = 1000,
      PERF_SEGMENTS = PERF_SEAMS + 1,
      PERF_FRAMES = 2048,
      PERF_RATE = 48000
   };
   OpusSeamSegment *segments;
   float **pcm;
   OpusSeamRecord *records;
   OpusSeamConfig cfg;
   float *out = NULL;
   size_t out_frames = 0;
   int out_channels = 0;
   int out_rate = 0;
   int i;
   int rc;
   double t0;
   double t1;
   double elapsed;
   int bad = 0;
   int ambiguous = 0;
   int silent = 0;
   int clamped = 0;
   FILE *csv;

   printf("[8] performance gate: %d seams, budget 1.0 s\n", PERF_SEAMS);
   segments = (OpusSeamSegment *)calloc((size_t)PERF_SEGMENTS,
                                         sizeof(OpusSeamSegment));
   pcm = (float **)calloc((size_t)PERF_SEGMENTS, sizeof(float *));
   records = (OpusSeamRecord *)calloc((size_t)PERF_SEAMS,
                                      sizeof(OpusSeamRecord));
   CHECK(segments != NULL && pcm != NULL && records != NULL);

   for (i = 0; i < PERF_SEGMENTS; i++)
   {
      int n;
      pcm[i] = xcalloc_frames((size_t)PERF_FRAMES, 1);
      for (n = 0; n < PERF_FRAMES; n++)
      {
         pcm[i][n] =
             0.5f * (float)sin(2.0 * M_PI * 440.0 * (double)n / PERF_RATE +
                               (double)i * 0.73) +
             0.05f * (float)sin(2.0 * M_PI * 110.0 * (double)n / PERF_RATE +
                               (double)i * 1.31);
      }
      segments[i].samples = pcm[i];
      segments[i].frames = (size_t)PERF_FRAMES;
      segments[i].channels = 1;
      segments[i].sample_rate = PERF_RATE;
   }

   opus_seam_config_init(&cfg);

   /* Warm-up (allocators / caches), not measured. */
   rc = opus_seam_chain(segments, PERF_SEGMENTS, &cfg,
                        &out, &out_frames, &out_channels, &out_rate,
                        records, PERF_SEAMS);
   CHECK(rc == OPUS_SEAM_OK);
   CHECK(out != NULL);
   free(out);
   out = NULL;

   t0 = bench_now_seconds();
   rc = opus_seam_chain(segments, PERF_SEGMENTS, &cfg,
                        &out, &out_frames, &out_channels, &out_rate,
                        records, PERF_SEAMS);
   t1 = bench_now_seconds();
   elapsed = t1 - t0;

   CHECK(rc == OPUS_SEAM_OK);
   CHECK(out_channels == 1);
   CHECK(out_rate == PERF_RATE);
   CHECK(all_finite(out, out_frames));
   printf("    1000 seams processed in %.3f ms "
          "(%.2f us/seam); output %lu frames\n",
          elapsed * 1.0e3, elapsed * 1.0e6 / (double)PERF_SEAMS,
          (unsigned long)out_frames);
   printf("    gate (<= 1000 ms): %s\n", elapsed <= 1.0 ? "PASS" : "FAIL");
   CHECK(elapsed <= 1.0);

   for (i = 0; i < PERF_SEAMS; i++)
   {
      if (records[i].seam_index != i)
         bad++;
      if (records[i].fade_length <= 0)
         bad++;
      if (!isfinite(records[i].residual_discontinuity))
         bad++;
      if (records[i].flags & OPUS_SEAM_FLAG_PEAK_AMBIGUOUS)
         ambiguous++;
      if (records[i].flags & OPUS_SEAM_FLAG_SILENT)
         silent++;
      if (records[i].flags & OPUS_SEAM_FLAG_PLACEMENT_CLAMPED)
         clamped++;
   }
   CHECK(bad == 0);
   printf("    ledger rows validated: %d; ambiguous=%d silent=%d "
          "clamped=%d\n", PERF_SEAMS - bad, ambiguous, silent, clamped);

#if !defined(_WIN32)
   csv = fopen("/tmp/opusseam_chain_1000.csv", "w");
   if (csv != NULL)
   {
      opus_seam_records_dump_csv(records, PERF_SEAMS, csv);
      fclose(csv);
      printf("    full 1000-row ledger written to "
             "/tmp/opusseam_chain_1000.csv\n");
   }
#endif

   free(out);
   free(records);
   for (i = 0; i < PERF_SEGMENTS; i++)
      free(pcm[i]);
   free(pcm);
   free(segments);
}

static void
print_boundary_ledger(void)
{
   printf("\n=== required ledger record "
          "(seam - correlation_peak - fade_length - "
          "residual_discontinuity) ===\n");
   opus_seam_records_dump_csv(g_boundary_rows, 4, stdout);
}

/* ---- extra robustness: curves, tiny buffers, mixed-rate chain --------- */

static void
test_robustness(void)
{
   static float tiny_a[4] = {0.1f, -0.2f, 0.3f, -0.4f};
   static float tiny_b[4] = {-0.4f, 0.2f, -0.1f, 0.3f};
   static float tone_a[2048];
   static float tone_b[2048];
   static float stereo[2048 * 2];
   static float mono[2048];
   static float chain_pcm[5][1024];
   OpusSeamSegment tiny_sa = {tiny_a, 4, 1, 48000};
   OpusSeamSegment tiny_sb = {tiny_b, 4, 1, 48000};
   OpusSeamConfig cfg;
   OpusSeamResult res;
   int n;

   printf("[9] robustness: curves, tiny buffers, chain formats\n");

   /* Tiny buffers must never crash and must honour explicit geometry. */
   opus_seam_config_init(&cfg);
   memset(&res, 0, sizeof(res));
   CHECK(opus_seam_crossfade(&tiny_sa, &tiny_sb, &cfg, &res) ==
         OPUS_SEAM_OK);
   CHECK(all_finite(res.samples, res.frames));
   opus_seam_result_clear(&res);

   cfg.fade_length = 1;
   memset(&res, 0, sizeof(res));
   CHECK(opus_seam_crossfade(&tiny_sa, &tiny_sb, &cfg, &res) ==
         OPUS_SEAM_OK);
   CHECK(res.record.fade_length == 1);
   CHECK(res.frames == 7);
   opus_seam_result_clear(&res);

   cfg.fade_length = OPUS_SEAM_FADE_NONE;
   memset(&res, 0, sizeof(res));
   CHECK(opus_seam_crossfade(&tiny_sa, &tiny_sb, &cfg, &res) ==
         OPUS_SEAM_OK);
   CHECK(res.record.fade_length == 0);
   CHECK(res.frames == 8);
   opus_seam_result_clear(&res);

   /* Equal-power curve path stays finite and smooth. */
   for (n = 0; n < 2048; n++)
   {
      tone_a[n] = tone(2.0 * M_PI * 440.0 * n / 48000.0, 0.7f);
      tone_b[n] = tone(2.0 * M_PI * 440.0 * n / 48000.0 + 1.1, 0.7f);
   }
   {
      OpusSeamSegment sa = {tone_a, 2048, 1, 48000};
      OpusSeamSegment sb = {tone_b, 2048, 1, 48000};
      opus_seam_config_init(&cfg);
      cfg.curve = OPUS_SEAM_CURVE_EQUAL_POWER;
      cfg.fade_length = 512;
      memset(&res, 0, sizeof(res));
      CHECK(opus_seam_crossfade(&sa, &sb, &cfg, &res) == OPUS_SEAM_OK);
      CHECK(all_finite(res.samples, res.frames));
      CHECK(res.record.residual_discontinuity < 0.3);
      opus_seam_result_clear(&res);
   }

   /* Chain with four different rates; NULL records is legal; count == 1
    * is a passthrough. */
   {
      enum { CNT = 5 };
      int rates[CNT] = {48000, 44100, 8000, 48000, 22050};
      OpusSeamSegment segs[CNT];
      OpusSeamRecord recs[CNT - 1];
      float *out = NULL;
      size_t out_frames = 0;
      int out_channels = 0;
      int out_rate = 0;
      int i;
      for (i = 0; i < CNT; i++)
      {
         for (n = 0; n < 1024; n++)
            chain_pcm[i][n] =
                tone(2.0 * M_PI * (300 + 50 * i) * n / rates[i], 0.5f);
         segs[i].samples = chain_pcm[i];
         segs[i].frames = 1024;
         segs[i].channels = 1;
         segs[i].sample_rate = rates[i];
      }
      opus_seam_config_init(&cfg);
      CHECK(opus_seam_chain(segs, CNT, &cfg, &out, &out_frames,
                            &out_channels, &out_rate, NULL, 0) ==
            OPUS_SEAM_OK);
      CHECK(out_rate == 48000);
      CHECK(all_finite(out, out_frames));
      free(out);
      out = NULL;
      CHECK(opus_seam_chain(segs, CNT, &cfg, &out, &out_frames,
                            &out_channels, &out_rate, recs, CNT - 1) ==
            OPUS_SEAM_OK);
      for (i = 0; i < CNT - 1; i++)
      {
         CHECK(recs[i].seam_index == i);
         CHECK(isfinite(recs[i].residual_discontinuity));
      }
      free(out);
      out = NULL;
      CHECK(opus_seam_chain(segs, 1, &cfg, &out, &out_frames,
                            &out_channels, &out_rate, NULL, 0) ==
            OPUS_SEAM_OK);
      CHECK(out_frames == 1024);
      free(out);
   }

   /* Stereo A + mono B normalized to mono. */
   for (n = 0; n < 2048; n++)
   {
      stereo[(size_t)n * 2 + 0] =
          tone(2.0 * M_PI * 440.0 * n / 48000.0, 0.6f);
      stereo[(size_t)n * 2 + 1] =
          tone(2.0 * M_PI * 660.0 * n / 48000.0, 0.5f);
      mono[n] = tone(2.0 * M_PI * 440.0 * n / 48000.0 + 0.2, 0.6f);
   }
   {
      OpusSeamSegment sa = {stereo, 2048, 2, 48000};
      OpusSeamSegment sb = {mono, 2048, 1, 48000};
      opus_seam_config_init(&cfg);
      cfg.channels = 1;
      memset(&res, 0, sizeof(res));
      CHECK(opus_seam_crossfade(&sa, &sb, &cfg, &res) == OPUS_SEAM_OK);
      CHECK(res.channels == 1);
      CHECK((res.record.flags & OPUS_SEAM_FLAG_CHANNEL_CONVERTED) != 0);
      opus_seam_result_clear(&res);
   }
}

int
main(void)
{
   printf("opusfile seam cross-fade / alignment / ledger tests\n");
   printf("library version: %d.%d.%d\n", OPUS_SEAM_VERSION_MAJOR,
          OPUS_SEAM_VERSION_MINOR, OPUS_SEAM_VERSION_PATCH);

   test_record_structure();
   test_silence_seam();
   test_different_rates();
   test_zero_fade();
   test_nonunique_peak();
   test_correlation_alignment();
   test_stereo_and_metrics();
   test_batch_api();
   test_performance_gate();
   test_robustness();
   print_boundary_ledger();

   printf("\nopusseam_test: %d checks, %d failures -> %s\n",
          g_checks, g_failures, g_failures == 0 ? "ALL PASSED" : "FAILED");
   return g_failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
