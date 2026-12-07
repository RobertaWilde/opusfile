/*
 * seam_concat_example.c -- correlation-guided seam cross-fade and the
 * seam quality ledger for decoded/interleaved float PCM segments.
 *
 * The example is self-contained (it synthesizes PCM so it needs no
 * .opus input) and only uses the public opusfile_seam.h API, which is
 * shipped with libopusfile. A real application feeds the float buffers
 * returned by op_read_float()/op_read_float_stereo() into
 * OpusSeamSegment and calls opus_seam_crossfade() or opus_seam_chain().
 *
 * Usage:
 *   seam_concat_example            click-removal demo on one bad seam
 *   seam_concat_example --chain N  stitch N synthesized segments (N-1
 *                                  seams) and print the CSV ledger
 *   seam_concat_example --csv      print the ledger CSV in the pair demo
 */

#include "opusfile_seam.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef SEAM_EXAMPLE_PI
#define SEAM_EXAMPLE_PI 3.14159265358979323846
#endif

enum
{
   DEMO_RATE = 48000,
   DEMO_FRAMES = 4800,
   CHAIN_FRAMES = 2048
};

static void
synth_tone(float *buf, size_t frames, int rate, double freq,
           double phase, double amplitude)
{
   size_t n;
   double omega = 2.0 * SEAM_EXAMPLE_PI * freq / (double)rate;
   for (n = 0; n < frames; n++)
      buf[n] = (float)(amplitude * sin(omega * (double)n + phase));
}

static int
print_record_csv(const OpusSeamRecord *rec)
{
   char row[1024];
   int n = opus_seam_record_to_csv(rec, row, sizeof(row));
   if (n < 0)
   {
      fprintf(stderr, "opus_seam_record_to_csv failed\n");
      return -1;
   }
   printf("%s\n", row);
   return 0;
}

/* One deliberately bad junction: A's last sample is +0.8 and B's first
 * sample is -0.8, a 1.6 amplitude step (a loud click). The seam module
 * correlates the edge windows, places the overlap on the correlation
 * peak and blends it, then reports the residual discontinuity. */
static int
run_pair_demo(int as_csv)
{
   float *a;
   float *b;
   OpusSeamSegment sa;
   OpusSeamSegment sb;
   OpusSeamConfig cfg;
   OpusSeamResult res;
   double omega;
   double phi_a;
   int rc;

   a = (float *)malloc((size_t)DEMO_FRAMES * sizeof(float));
   b = (float *)malloc((size_t)DEMO_FRAMES * sizeof(float));
   if (a == NULL || b == NULL)
   {
      fprintf(stderr, "out of memory\n");
      free(a);
      free(b);
      return 1;
   }

   omega = 2.0 * SEAM_EXAMPLE_PI * 440.0 / (double)DEMO_RATE;
   phi_a = SEAM_EXAMPLE_PI / 2.0 - omega * (double)(DEMO_FRAMES - 1);
   synth_tone(a, (size_t)DEMO_FRAMES, DEMO_RATE, 440.0, phi_a, 0.8);
   synth_tone(b, (size_t)DEMO_FRAMES, DEMO_RATE, 440.0,
              -SEAM_EXAMPLE_PI / 2.0, 0.8);

   sa.samples = a;
   sa.frames = (size_t)DEMO_FRAMES;
   sa.channels = 1;
   sa.sample_rate = DEMO_RATE;
   sb.samples = b;
   sb.frames = (size_t)DEMO_FRAMES;
   sb.channels = 1;
   sb.sample_rate = DEMO_RATE;

   opus_seam_config_init(&cfg);
   memset(&res, 0, sizeof(res));
   rc = opus_seam_crossfade(&sa, &sb, &cfg, &res);
   if (rc != OPUS_SEAM_OK)
   {
      fprintf(stderr, "opus_seam_crossfade failed: %d\n", rc);
      free(a);
      free(b);
      return 1;
   }

   if (as_csv)
   {
      printf("%s\n", opus_seam_record_csv_header());
      (void)print_record_csv(&res.record);
   }
   else
   {
      printf("pair demo: %d frames each @ %d Hz\n",
             DEMO_FRAMES, DEMO_RATE);
      printf("  raw junction jump (pre-discontinuity): %.4f\n",
             res.record.pre_discontinuity);
      printf("  correlation peak lag                 : %d frames "
             "(ncc=%.4f, unique=%d, tied=%d)\n",
             res.record.correlation_peak,
             res.record.peak_correlation,
             res.record.peak_unique,
             res.record.tied_peak_count);
      printf("  fade length / overlay offset        : %d / %d frames\n",
             res.record.fade_length, res.record.overlay_offset);
      printf("  residual discontinuity after blend   : %.6f\n",
             res.record.residual_discontinuity);
      printf("  output frames                       : %lu\n",
             (unsigned long)res.frames);
      printf("  flags                               : 0x%08x\n",
             res.record.flags);
   }

   opus_seam_result_clear(&res);
   free(a);
   free(b);
   return 0;
}

/* Stitch N segments with opus_seam_chain() and dump the ledger of the
 * N-1 seams as CSV. Segments use slightly different frequencies/phases so
 * every seam has its own correlation decision. */
static int
run_chain_demo(int count)
{
   OpusSeamSegment *segments;
   OpusSeamRecord *records;
   float **pcm;
   float *out = NULL;
   size_t out_frames = 0;
   int out_channels = 0;
   int out_rate = 0;
   OpusSeamConfig cfg;
   int i;
   int rc;

   if (count < 2)
      count = 2;
   if (count > 10000)
      count = 10000;

   segments = (OpusSeamSegment *)calloc((size_t)count,
                                        sizeof(OpusSeamSegment));
   records = (OpusSeamRecord *)calloc((size_t)(count - 1),
                                      sizeof(OpusSeamRecord));
   pcm = (float **)calloc((size_t)count, sizeof(float *));
   if (segments == NULL || records == NULL || pcm == NULL)
   {
      fprintf(stderr, "out of memory\n");
      free(segments);
      free(records);
      free(pcm);
      return 1;
   }

   for (i = 0; i < count; i++)
   {
      double freq = 300.0 + 20.0 * (double)(i % 17);
      double phase = 0.37 * (double)i;
      pcm[i] = (float *)malloc((size_t)CHAIN_FRAMES * sizeof(float));
      if (pcm[i] == NULL)
      {
         int j;
         for (j = 0; j < i; j++)
            free(pcm[j]);
         free(pcm);
         free(records);
         free(segments);
         return 1;
      }
      synth_tone(pcm[i], (size_t)CHAIN_FRAMES, DEMO_RATE, freq, phase,
                 0.5);
      segments[i].samples = pcm[i];
      segments[i].frames = (size_t)CHAIN_FRAMES;
      segments[i].channels = 1;
      segments[i].sample_rate = DEMO_RATE;
   }

   opus_seam_config_init(&cfg);
   rc = opus_seam_chain(segments, count, &cfg, &out, &out_frames,
                        &out_channels, &out_rate, records, count - 1);
   if (rc != OPUS_SEAM_OK)
   {
      fprintf(stderr, "opus_seam_chain failed: %d\n", rc);
      i = 0;
      while (i < count)
      {
         free(pcm[i]);
         i++;
      }
      free(pcm);
      free(records);
      free(segments);
      return 1;
   }

   printf("%s\n", opus_seam_record_csv_header());
   for (i = 0; i < count - 1; i++)
      (void)print_record_csv(&records[i]);
   fprintf(stderr,
           "chain: %d segments -> %lu output frames @ %d Hz, %d channel(s)\n",
           count, (unsigned long)out_frames, out_rate, out_channels);

   free(out);
   i = 0;
   while (i < count)
   {
      free(pcm[i]);
      i++;
   }
   free(pcm);
   free(records);
   free(segments);
   return 0;
}

int
main(int argc, char **argv)
{
   if (argc >= 2 && strcmp(argv[1], "--chain") == 0)
   {
      int count = argc >= 3 ? atoi(argv[2]) : 8;
      return run_chain_demo(count);
   }
   if (argc >= 2 && strcmp(argv[1], "--csv") == 0)
      return run_pair_demo(1);
   if (argc >= 2 && (strcmp(argv[1], "-h") == 0 ||
                     strcmp(argv[1], "--help") == 0))
   {
      printf("usage: %s [--csv | --chain N]\n", argv[0]);
      return 0;
   }
   return run_pair_demo(0);
}
