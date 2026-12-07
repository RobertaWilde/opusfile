/*
 * Correlation-guided seam cross-fade, phase alignment and seam quality
 * ledger implementation (see include/opusfile_seam.h).
 *
 * Processing model for two normalized segments A (na frames) and B
 * (nb frames) sharing rate R and channel count C:
 *
 *   output: | A prefix [0, na-L) | blend [na-L, na) | B suffix |
 *
 * A's last L frames are blended in place at output frames [na-L, na)
 * with B frames [b0, b0+L). Correlation compares A's last W frames
 * x[i] = A[na-W+i] against B's first W frames y[i] = B[i] at signed
 * lags k with the pairing x[i] <-> y[i+k]. At the selected lag k*,
 * the correlated points coincide in the rendered output exactly when
 *
 *     b0 = W + k* - L
 *
 * because the A blend pair sits at window position (W-L+i) and its
 * correlated B partner sits at window position (W-L+i)+k*. If that
 * placement does not fit the buffers it is clamped to b0 = 0 and the
 * PLACEMENT_CLAMPED flag is recorded.
 */

#define _POSIX_C_SOURCE 200809L

#include "opusfile_seam.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define SEAM_PI 3.1415926535897932384626433832795

/* Default correlation edge window in output frames (512 frames is
 * ~10.7 ms at 48 kHz). */
#define SEAM_DEFAULT_WINDOW 512
/* Default tie band (normalized correlation) for non-unique peak counts. */
#define SEAM_DEFAULT_TIE_TOL 0.02
/* Default minimum normalized correlation for a peak to be trusted. */
#define SEAM_DEFAULT_CORR_THRESHOLD 0.25
/* Mean-square edge energy below which a window is treated as silence
 * (RMS below 1e-6). */
#define SEAM_SILENCE_MEAN_SQ 1.0e-12
/* Correlation differences at or below this are numerically tied. */
#define SEAM_PEAK_MATCH_EPS 1.0e-9
/* Automatic fade length in milliseconds. */
#define SEAM_AUTO_FADE_MS 20

typedef struct SeamBuf
{
   float  *data;
   size_t  frames;
   int     channels;
   int     rate;
   int     owned;
} SeamBuf;

typedef struct SeamRCfg
{
   int    window;
   int    shift;
   int    curve;
   double tie_tol;
   double corr_thresh;
} SeamRCfg;

typedef struct SeamPlan
{
   int      peak;
   int      place_k;
   int      fade;
   int      b0;
   double   ncc;
   int      unique;
   int      tied;
   unsigned int flags;
   double   pre_jump;
} SeamPlan;

typedef struct SeamVec
{
   float  *data;
   size_t  frames;
   size_t  cap;
   int     channels;
} SeamVec;

static int
seam_valid_segment(const OpusSeamSegment *s)
{
   return s != NULL && s->samples != NULL && s->frames > 0 &&
          s->channels > 0 && s->sample_rate > 0;
}

static void
seam_buf_free(SeamBuf *buf)
{
   if (buf != NULL)
   {
      if (buf->owned && buf->data != NULL)
         free(buf->data);
      buf->data = NULL;
      buf->frames = 0;
      buf->channels = 0;
      buf->rate = 0;
      buf->owned = 0;
   }
}

/* Normalize a borrowed segment to the common output rate/channel count.
 * When no conversion is needed the result aliases the input buffer. */
static int
seam_normalize(const OpusSeamSegment *seg, int out_rate, int out_channels,
               SeamBuf *out)
{
   int     src_ch;
   size_t  out_frames;
   float  *data;
   float  *row;
   size_t  of;
   int     c;

   if (!seam_valid_segment(seg) || out == NULL ||
       out_rate <= 0 || out_channels <= 0)
      return OPUS_SEAM_EINVAL;

   out->data = NULL;
   out->frames = 0;
   out->channels = 0;
   out->rate = out_rate;
   out->owned = 0;

   if (out_rate == seg->sample_rate && out_channels == seg->channels)
   {
      out->data = (float *)seg->samples;
      out->frames = seg->frames;
      out->channels = seg->channels;
      out->rate = seg->sample_rate;
      out->owned = 0;
      return OPUS_SEAM_OK;
   }

   src_ch = seg->channels;
   if (out_rate == seg->sample_rate)
      out_frames = seg->frames;
   else
   {
      double scaled = (double)seg->frames * (double)out_rate /
                      (double)seg->sample_rate;
      out_frames = (size_t)(scaled + 0.5);
      if (out_frames == 0)
         out_frames = 1;
   }

   data = (float *)malloc(out_frames * (size_t)out_channels * sizeof(float));
   row = (float *)malloc((size_t)src_ch * sizeof(float));
   if (data == NULL || row == NULL)
   {
      free(data);
      free(row);
      return OPUS_SEAM_ENOMEM;
   }

   for (of = 0; of < out_frames; of++)
   {
      if (out_rate == seg->sample_rate)
      {
         for (c = 0; c < src_ch; c++)
            row[c] = seg->samples[of * (size_t)src_ch + (size_t)c];
      }
      else
      {
         double pos = (double)of * (double)seg->frames /
                      (double)out_frames;
         size_t i0 = (size_t)floor(pos);
         double frac = pos - (double)i0;
         size_t i1;
         if (i0 >= seg->frames)
         {
            i0 = seg->frames - 1;
            frac = 0.0;
         }
         i1 = i0 + 1 < seg->frames ? i0 + 1 : i0;
         for (c = 0; c < src_ch; c++)
         {
            float v0 = seg->samples[i0 * (size_t)src_ch + (size_t)c];
            float v1 = seg->samples[i1 * (size_t)src_ch + (size_t)c];
            row[c] = (float)((double)v0 * (1.0 - frac) +
                             (double)v1 * frac);
         }
      }

      for (c = 0; c < out_channels; c++)
      {
         float value;
         if (out_channels == 1 && src_ch > 1)
         {
            double sum = 0.0;
            int sc;
            for (sc = 0; sc < src_ch; sc++)
               sum += (double)row[sc];
            value = (float)(sum / (double)src_ch);
         }
         else
         {
            value = row[c % src_ch];
         }
         data[of * (size_t)out_channels + (size_t)c] = value;
      }
   }

   free(row);
   out->data = data;
   out->frames = out_frames;
   out->channels = out_channels;
   out->rate = out_rate;
   out->owned = 1;
   return OPUS_SEAM_OK;
}

static void
seam_resolve_config(const OpusSeamConfig *cfg, SeamRCfg *r)
{
   r->window = cfg->correlation_window > 0 ? cfg->correlation_window
                                            : SEAM_DEFAULT_WINDOW;
   r->shift = cfg->max_shift > 0 ? cfg->max_shift : r->window / 8;
   if (r->shift < 1)
      r->shift = 1;
   r->curve = cfg->curve == OPUS_SEAM_CURVE_EQUAL_POWER
                  ? OPUS_SEAM_CURVE_EQUAL_POWER
                  : OPUS_SEAM_CURVE_LINEAR;
   r->tie_tol = cfg->peak_tie_tolerance > 0.0
                    ? cfg->peak_tie_tolerance
                    : SEAM_DEFAULT_TIE_TOL;
   if (cfg->correlation_threshold > 0.0)
      r->corr_thresh = cfg->correlation_threshold;
   else if (cfg->correlation_threshold == 0.0)
      r->corr_thresh = SEAM_DEFAULT_CORR_THRESHOLD;
   else
      r->corr_thresh = 0.0;
}

double
opus_seam_zone_metrics(const float *pcm, size_t frames, int channels,
                       size_t diff_lo, size_t diff_hi, double *rms)
{
   double max_jump = 0.0;
   double sum_sq = 0.0;
   size_t count = 0;
   size_t n;

   if (rms != NULL)
      *rms = 0.0;
   if (pcm == NULL || frames < 2 || channels <= 0)
      return 0.0;
   if (diff_lo < 1)
      diff_lo = 1;
   if (diff_hi > frames - 1)
      diff_hi = frames - 1;
   if (diff_lo > diff_hi)
      return 0.0;

   for (n = diff_lo; n <= diff_hi; n++)
   {
      int c;
      for (c = 0; c < channels; c++)
      {
         double delta = (double)pcm[n * (size_t)channels + (size_t)c] -
                        (double)pcm[(n - 1) * (size_t)channels + (size_t)c];
         double abs_delta = fabs(delta);
         if (abs_delta > max_jump)
            max_jump = abs_delta;
         sum_sq += delta * delta;
         count++;
      }
   }
   if (rms != NULL && count > 0)
      *rms = sqrt(sum_sq / (double)count);
   return max_jump;
}

/* Blend L aligned frames. dst may alias a_tail (chain in-place path). */
static void
seam_blend(float *dst, const float *a_tail, const float *b_part,
           int length, int channels, int curve)
{
   int t;
   int c;

   for (t = 0; t < length; t++)
   {
      double x = length == 1 ? 0.5 : (double)t / (double)(length - 1);
      double gain_a;
      double gain_b;
      if (curve == OPUS_SEAM_CURVE_EQUAL_POWER)
      {
         double angle = SEAM_PI * 0.5 * x;
         gain_a = cos(angle);
         gain_b = sin(angle);
      }
      else
      {
         gain_a = 1.0 - x;
         gain_b = x;
      }
      for (c = 0; c < channels; c++)
      {
         float av = a_tail[(size_t)t * (size_t)channels + (size_t)c];
         float bv = b_part[(size_t)t * (size_t)channels + (size_t)c];
         dst[(size_t)t * (size_t)channels + (size_t)c] =
             (float)(gain_a * (double)av + gain_b * (double)bv);
      }
   }
}

/* Run correlation analysis and decide the overlay geometry. Both buffers
 * already share the output rate and channel count. */
static int
seam_plan(const SeamBuf *a, const SeamBuf *b, const OpusSeamConfig *cfg,
          int output_rate, SeamPlan *plan)
{
   SeamRCfg rc;
   int      window;
   int      shift;
   int      k;
   int      j;
   double  *x = NULL;
   double  *y = NULL;
   double  *px = NULL;
   double  *py = NULL;
   double  *ncc = NULL;
   double   c_max = -2.0;
   int      significant = 0;
   int      chosen_k = 0;
   double   chosen_ncc = 0.0;
   int      have_chosen = 0;
   int      fade_requested;
   int      length;
   int      b0;
   double   pre_jump = 0.0;
   int      c;
   size_t   i;

   memset(plan, 0, sizeof(*plan));
   seam_resolve_config(cfg, &rc);

   for (c = 0; c < a->channels; c++)
   {
      double d = fabs((double)a->data[(a->frames - 1) *
                                      (size_t)a->channels + (size_t)c] -
                      (double)b->data[(size_t)c]);
      if (d > pre_jump)
         pre_jump = d;
   }
   plan->pre_jump = pre_jump;

   window = rc.window;
   if ((size_t)window > a->frames)
      window = (int)a->frames;
   if ((size_t)window > b->frames)
      window = (int)b->frames;
   if (window < 1)
      window = 1;
   shift = rc.shift;
   if (shift > window / 2)
      shift = window / 2;
   if (shift < 0)
      shift = 0;

   x = (double *)malloc((size_t)window * sizeof(double));
   y = (double *)malloc((size_t)window * sizeof(double));
   px = (double *)malloc(((size_t)window + 1) * sizeof(double));
   py = (double *)malloc(((size_t)window + 1) * sizeof(double));
   ncc = (double *)malloc((size_t)(2 * shift + 1) * sizeof(double));
   if (x == NULL || y == NULL || px == NULL || py == NULL || ncc == NULL)
   {
      free(x);
      free(y);
      free(px);
      free(py);
      free(ncc);
      return OPUS_SEAM_ENOMEM;
   }

   /* Mono edge windows (channel average): one shared lag aligns every
    * channel because the phase offset is common to the interleaved
    * frames. */
   for (i = 0; i < (size_t)window; i++)
   {
      double sx = 0.0;
      double sy = 0.0;
      int ch;
      size_t ai = a->frames - (size_t)window + i;
      for (ch = 0; ch < a->channels; ch++)
         sx += (double)a->data[ai * (size_t)a->channels + (size_t)ch];
      x[i] = sx / (double)a->channels;
      for (ch = 0; ch < b->channels; ch++)
         sy += (double)b->data[i * (size_t)b->channels + (size_t)ch];
      y[i] = sy / (double)b->channels;
      px[i + 1] = px[i] + x[i] * x[i];
      py[i + 1] = py[i] + y[i] * y[i];
   }

   if (px[window] / (double)window < SEAM_SILENCE_MEAN_SQ &&
       py[window] / (double)window < SEAM_SILENCE_MEAN_SQ)
   {
      /* Both edge windows are digital silence: there is no waveform
       * correlation to anchor the alignment. */
      plan->flags |= OPUS_SEAM_FLAG_SILENT;
      plan->unique = 1;
      plan->tied = 0;
      plan->peak = 0;
      plan->place_k = 0;
      plan->ncc = 0.0;
   }
   else
   {
      for (k = -shift; k <= shift; k++)
      {
         int idx = k + shift;
         int i0 = k > 0 ? 0 : -k;
         int i1 = k >= 0 ? window - k : window;
         double dot = 0.0;
         double ex;
         double ey;
         double denom;
         double value;
         int ii;

         if (i1 < i0)
            i1 = i0;
         for (ii = i0; ii < i1; ii++)
            dot += x[ii] * y[ii + k];
         ex = px[i1] - px[i0];
         ey = py[i1 + k] - py[i0 + k];
         denom = sqrt(ex * ey);
         value = denom > 1.0e-30 ? dot / denom : 0.0;
         if (value > 1.0)
            value = 1.0;
         if (value < -1.0)
            value = -1.0;
         ncc[idx] = value;
         if (value > c_max)
            c_max = value;
      }

      /* Count distinct significant local maxima inside the tie band of
       * the global maximum. Periodic material produces several tied
       * peaks and is reported as non-unique. */
      for (j = 0; j <= 2 * shift; j++)
      {
         int kk = j - shift;
         int is_local =
            (j == 0 || ncc[j] >= ncc[j - 1]) &&
            (j == 2 * shift || ncc[j] >= ncc[j + 1]);
         if (!is_local || ncc[j] < c_max - rc.tie_tol)
            continue;
         significant++;
         if (!have_chosen ||
             ncc[j] > chosen_ncc + SEAM_PEAK_MATCH_EPS ||
             (fabs(ncc[j] - chosen_ncc) <= SEAM_PEAK_MATCH_EPS &&
              (abs(kk) < abs(chosen_k) ||
               (abs(kk) == abs(chosen_k) && kk < chosen_k))))
         {
            chosen_k = kk;
            chosen_ncc = ncc[j];
            have_chosen = 1;
         }
      }

      plan->tied = significant;
      plan->unique = significant == 1 ? 1 : 0;
      if (significant > 1)
         plan->flags |= OPUS_SEAM_FLAG_PEAK_AMBIGUOUS;

      plan->peak = chosen_k;
      plan->ncc = chosen_ncc;
      if (chosen_ncc < rc.corr_thresh)
      {
         plan->flags |= OPUS_SEAM_FLAG_WEAK_CORRELATION;
         plan->place_k = 0;
      }
      else
      {
         plan->place_k = chosen_k;
      }
      if (chosen_k == shift || chosen_k == -shift)
         plan->flags |= OPUS_SEAM_FLAG_PEAK_AT_RANGE_BOUNDARY;
   }

   free(x);
   free(y);
   free(px);
   free(py);
   free(ncc);

   /* ---- decide fade length and overlay position ------------------ */
   fade_requested = cfg->fade_length;
   if (fade_requested == OPUS_SEAM_FADE_NONE)
   {
      length = 0;
      b0 = 0;
      plan->flags |= OPUS_SEAM_FLAG_ZERO_FADE;
   }
   else
   {
      if (fade_requested > 0)
      {
         length = fade_requested;
      }
      else
      {
         length = (int)((double)output_rate *
                        (double)SEAM_AUTO_FADE_MS / 1000.0 + 0.5);
         if (length > window)
            length = window;
         if (length < 1)
            length = 1;
      }
      if ((size_t)length > a->frames)
         length = (int)a->frames;
      if ((size_t)length > b->frames)
         length = (int)b->frames;
      if (length <= 0)
      {
         length = 0;
         b0 = 0;
         plan->flags |= OPUS_SEAM_FLAG_ZERO_FADE;
      }
      else
      {
         b0 = window + plan->place_k - length;
         if (b0 < 0 || b0 + length > (int)b->frames)
         {
            /* The correlation-guided placement does not fit; use the
             * nominal overlay at the start of B. */
            b0 = 0;
            plan->flags |= OPUS_SEAM_FLAG_PLACEMENT_CLAMPED;
         }
      }
   }

   plan->fade = length;
   plan->b0 = b0;
   return OPUS_SEAM_OK;
}

static int
seam_vec_reserve(SeamVec *vec, size_t required_frames)
{
   size_t new_cap;
   float *new_data;

   if (required_frames <= vec->cap)
      return OPUS_SEAM_OK;
   new_cap = vec->cap == 0 ? (required_frames > 64 ? required_frames : 64)
                           : vec->cap;
   while (new_cap < required_frames)
      new_cap *= 2;
   new_data = (float *)realloc(vec->data,
                               new_cap * (size_t)vec->channels *
                               sizeof(float));
   if (new_data == NULL)
      return OPUS_SEAM_ENOMEM;
   vec->data = new_data;
   vec->cap = new_cap;
   return OPUS_SEAM_OK;
}

static void
seam_vec_free(SeamVec *vec)
{
   if (vec->data != NULL)
      free(vec->data);
   vec->data = NULL;
   vec->frames = 0;
   vec->cap = 0;
}

static void
seam_fill_record(OpusSeamRecord *rec, int index, const SeamPlan *plan,
                 int rate_a, int rate_b, int rate_out, int channels_out,
                 size_t blend_start, double residual, double rms,
                 unsigned int extra_flags)
{
   memset(rec, 0, sizeof(*rec));
   rec->seam_index = index;
   rec->correlation_peak = plan->peak;
   rec->fade_length = plan->fade;
   rec->residual_discontinuity = residual;
   rec->pre_discontinuity = plan->pre_jump;
   rec->residual_rms = rms;
   rec->peak_correlation = plan->ncc;
   rec->peak_unique = plan->unique;
   rec->tied_peak_count = plan->tied;
   rec->overlay_offset = plan->b0;
   rec->seam_output_start = (int)blend_start;
   rec->sample_rate_a = rate_a;
   rec->sample_rate_b = rate_b;
   rec->sample_rate_out = rate_out;
   rec->channels_out = channels_out;
   rec->flags = plan->flags | extra_flags;
}

void
opus_seam_config_init(OpusSeamConfig *cfg)
{
   if (cfg == NULL)
      return;
   memset(cfg, 0, sizeof(*cfg));
   cfg->sample_rate = 0;
   cfg->channels = 0;
   cfg->correlation_window = SEAM_DEFAULT_WINDOW;
   cfg->max_shift = 0;
   cfg->fade_length = OPUS_SEAM_FADE_AUTO;
   cfg->curve = OPUS_SEAM_CURVE_LINEAR;
   cfg->peak_tie_tolerance = SEAM_DEFAULT_TIE_TOL;
   cfg->correlation_threshold = SEAM_DEFAULT_CORR_THRESHOLD;
   cfg->reserved_flags = 0;
}

void
opus_seam_result_clear(OpusSeamResult *result)
{
   if (result == NULL)
      return;
   if (result->samples != NULL)
      free(result->samples);
   memset(result, 0, sizeof(*result));
}

int
opus_seam_crossfade(const OpusSeamSegment *a, const OpusSeamSegment *b,
                    const OpusSeamConfig *cfg_in, OpusSeamResult *result)
{
   OpusSeamConfig default_cfg;
   const OpusSeamConfig *cfg;
   SeamBuf na;
   SeamBuf nb;
   SeamPlan plan;
   float  *out = NULL;
   size_t  suffix;
   size_t  out_frames;
   size_t  blend_start;
   double  rms = 0.0;
   double  residual;
   unsigned int extra_flags = 0;
   int     rate_out;
   int     ch_out;
   int     rc;

   if (result == NULL)
      return OPUS_SEAM_EINVAL;
   memset(result, 0, sizeof(*result));
   if (!seam_valid_segment(a) || !seam_valid_segment(b))
      return OPUS_SEAM_EINVAL;

   if (cfg_in == NULL)
   {
      opus_seam_config_init(&default_cfg);
      cfg = &default_cfg;
   }
   else
   {
      cfg = cfg_in;
   }

   rate_out = cfg->sample_rate > 0 ? cfg->sample_rate : a->sample_rate;
   ch_out = cfg->channels > 0 ? cfg->channels : a->channels;
   if (rate_out <= 0 || ch_out <= 0)
      return OPUS_SEAM_EINVAL;

   rc = seam_normalize(a, rate_out, ch_out, &na);
   if (rc != OPUS_SEAM_OK)
      return rc;
   rc = seam_normalize(b, rate_out, ch_out, &nb);
   if (rc != OPUS_SEAM_OK)
   {
      seam_buf_free(&na);
      return rc;
   }

   rc = seam_plan(&na, &nb, cfg, rate_out, &plan);
   if (rc != OPUS_SEAM_OK)
   {
      seam_buf_free(&na);
      seam_buf_free(&nb);
      return rc;
   }

   suffix = nb.frames - (size_t)plan.b0 - (size_t)plan.fade;
   out_frames = na.frames + suffix;
   out = (float *)malloc(out_frames * (size_t)ch_out * sizeof(float));
   if (out == NULL)
   {
      seam_buf_free(&na);
      seam_buf_free(&nb);
      return OPUS_SEAM_ENOMEM;
   }

   memcpy(out, na.data, na.frames * (size_t)ch_out * sizeof(float));

   blend_start = na.frames - (size_t)plan.fade;
   if (plan.fade > 0)
   {
      seam_blend(out + blend_start * (size_t)ch_out,
                 na.data + blend_start * (size_t)ch_out,
                 nb.data + (size_t)plan.b0 * (size_t)ch_out,
                 plan.fade, ch_out, cfg->curve);
   }
   memcpy(out + na.frames * (size_t)ch_out,
          nb.data + ((size_t)plan.b0 + (size_t)plan.fade) *
                     (size_t)ch_out,
          suffix * (size_t)ch_out * sizeof(float));

   residual = opus_seam_zone_metrics(out, out_frames, ch_out,
                                     blend_start, na.frames, &rms);

   if (a->sample_rate != rate_out || b->sample_rate != rate_out)
      extra_flags |= OPUS_SEAM_FLAG_RATE_CONVERTED;
   if (a->channels != ch_out || b->channels != ch_out)
      extra_flags |= OPUS_SEAM_FLAG_CHANNEL_CONVERTED;

   result->samples = out;
   result->frames = out_frames;
   result->channels = ch_out;
   result->sample_rate = rate_out;
   seam_fill_record(&result->record, 0, &plan,
                    a->sample_rate, b->sample_rate,
                    rate_out, ch_out, blend_start,
                    residual, rms, extra_flags);

   seam_buf_free(&na);
   seam_buf_free(&nb);
   return OPUS_SEAM_OK;
}

int
opus_seam_process_batch(const OpusSeamPair *pairs, int count,
                        const OpusSeamConfig *cfg_in,
                        OpusSeamRecord *records, int record_capacity)
{
   OpusSeamConfig default_cfg;
   const OpusSeamConfig *cfg;
   int i;

   if (count < 0 || (count > 0 && pairs == NULL))
      return OPUS_SEAM_EINVAL;
   if (record_capacity < 0 || (records == NULL && record_capacity > 0))
      return OPUS_SEAM_EINVAL;

   if (cfg_in == NULL)
   {
      opus_seam_config_init(&default_cfg);
      cfg = &default_cfg;
   }
   else
   {
      cfg = cfg_in;
   }

   for (i = 0; i < count; i++)
   {
      OpusSeamResult result;
      int rc = opus_seam_crossfade(&pairs[i].a, &pairs[i].b, cfg,
                                   &result);
      if (rc != OPUS_SEAM_OK)
         return rc;
      if (records != NULL && i < record_capacity)
      {
         result.record.seam_index = i;
         records[i] = result.record;
      }
      opus_seam_result_clear(&result);
   }
   return count;
}

int
opus_seam_chain(const OpusSeamSegment *segments, int count,
                const OpusSeamConfig *cfg_in,
                float **out_samples, size_t *out_frames,
                int *out_channels, int *out_sample_rate,
                OpusSeamRecord *records, int record_capacity)
{
   OpusSeamConfig default_cfg;
   const OpusSeamConfig *cfg;
   SeamVec  vec;
   int      rate_out;
   int      ch_out;
   int      i;
   int      rc;

   if (out_samples == NULL || out_frames == NULL ||
       out_channels == NULL || out_sample_rate == NULL)
      return OPUS_SEAM_EINVAL;
   *out_samples = NULL;
   *out_frames = 0;
   *out_channels = 0;
   *out_sample_rate = 0;
   if (count <= 0 || segments == NULL)
      return OPUS_SEAM_EINVAL;
   for (i = 0; i < count; i++)
   {
      if (!seam_valid_segment(&segments[i]))
         return OPUS_SEAM_EINVAL;
   }
   if (record_capacity < 0 || (records == NULL && record_capacity > 0))
      return OPUS_SEAM_EINVAL;

   if (cfg_in == NULL)
   {
      opus_seam_config_init(&default_cfg);
      cfg = &default_cfg;
   }
   else
   {
      cfg = cfg_in;
   }

   rate_out = cfg->sample_rate > 0 ? cfg->sample_rate
                                   : segments[0].sample_rate;
   ch_out = cfg->channels > 0 ? cfg->channels : segments[0].channels;
   if (rate_out <= 0 || ch_out <= 0)
      return OPUS_SEAM_EINVAL;

   vec.data = NULL;
   vec.frames = 0;
   vec.cap = 0;
   vec.channels = ch_out;

   {
      SeamBuf first;
      rc = seam_normalize(&segments[0], rate_out, ch_out, &first);
      if (rc != OPUS_SEAM_OK)
         return rc;
      rc = seam_vec_reserve(&vec, first.frames);
      if (rc == OPUS_SEAM_OK)
      {
         memcpy(vec.data, first.data,
                first.frames * (size_t)ch_out * sizeof(float));
         vec.frames = first.frames;
      }
      seam_buf_free(&first);
      if (rc != OPUS_SEAM_OK)
      {
         seam_vec_free(&vec);
         return rc;
      }
   }

   for (i = 1; i < count; i++)
   {
      SeamBuf next;
      SeamBuf accumulated;
      SeamPlan plan;
      size_t  old_frames;
      size_t  suffix;
      size_t  blend_start;
      double  rms = 0.0;
      double  residual;
      unsigned int extra_flags = 0;

      rc = seam_normalize(&segments[i], rate_out, ch_out, &next);
      if (rc != OPUS_SEAM_OK)
      {
         seam_vec_free(&vec);
         return rc;
      }

      accumulated.data = vec.data;
      accumulated.frames = vec.frames;
      accumulated.channels = ch_out;
      accumulated.rate = rate_out;
      accumulated.owned = 0;

      rc = seam_plan(&accumulated, &next, cfg, rate_out, &plan);
      if (rc != OPUS_SEAM_OK)
      {
         seam_buf_free(&next);
         seam_vec_free(&vec);
         return rc;
      }

      old_frames = vec.frames;
      suffix = next.frames - (size_t)plan.b0 - (size_t)plan.fade;
      rc = seam_vec_reserve(&vec, old_frames + suffix);
      if (rc != OPUS_SEAM_OK)
      {
         seam_buf_free(&next);
         seam_vec_free(&vec);
         return rc;
      }

      blend_start = old_frames - (size_t)plan.fade;
      if (plan.fade > 0)
      {
         seam_blend(vec.data + blend_start * (size_t)ch_out,
                    vec.data + blend_start * (size_t)ch_out,
                    next.data + (size_t)plan.b0 * (size_t)ch_out,
                    plan.fade, ch_out, cfg->curve);
      }
      memcpy(vec.data + old_frames * (size_t)ch_out,
             next.data + ((size_t)plan.b0 + (size_t)plan.fade) *
                        (size_t)ch_out,
             suffix * (size_t)ch_out * sizeof(float));
      vec.frames = old_frames + suffix;

      residual = opus_seam_zone_metrics(vec.data, vec.frames, ch_out,
                                        blend_start, old_frames, &rms);

      if (segments[i - 1].sample_rate != rate_out ||
          segments[i].sample_rate != rate_out)
         extra_flags |= OPUS_SEAM_FLAG_RATE_CONVERTED;
      if (segments[i - 1].channels != ch_out ||
          segments[i].channels != ch_out)
         extra_flags |= OPUS_SEAM_FLAG_CHANNEL_CONVERTED;

      if (records != NULL && (i - 1) < record_capacity)
      {
         seam_fill_record(&records[i - 1], i - 1, &plan,
                          segments[i - 1].sample_rate,
                          segments[i].sample_rate,
                          rate_out, ch_out, blend_start,
                          residual, rms, extra_flags);
      }
      seam_buf_free(&next);
   }

   *out_samples = vec.data;
   *out_frames = vec.frames;
   *out_channels = ch_out;
   *out_sample_rate = rate_out;
   return OPUS_SEAM_OK;
}

const char *
opus_seam_record_csv_header(void)
{
   return "seam_index,correlation_peak,fade_length,residual_discontinuity,"
          "pre_discontinuity,residual_rms,peak_correlation,peak_unique,"
          "tied_peak_count,overlay_offset,seam_output_start,"
          "sample_rate_a,sample_rate_b,sample_rate_out,channels_out,flags";
}

int
opus_seam_record_to_csv(const OpusSeamRecord *record, char *buf,
                        size_t buf_size)
{
   int written;
   if (record == NULL || buf == NULL || buf_size == 0)
      return OPUS_SEAM_EINVAL;
   written = snprintf(buf, buf_size,
                       "%d,%d,%d,%.9g,%.9g,%.9g,%.9g,%d,%d,%d,%d,%d,%d,%d,%d,%u",
                       record->seam_index, record->correlation_peak,
                       record->fade_length, record->residual_discontinuity,
                       record->pre_discontinuity, record->residual_rms,
                       record->peak_correlation, record->peak_unique,
                       record->tied_peak_count, record->overlay_offset,
                       record->seam_output_start, record->sample_rate_a,
                       record->sample_rate_b, record->sample_rate_out,
                       record->channels_out, record->flags);
   if (written < 0)
      return OPUS_SEAM_EINVAL;
   if ((size_t)written >= buf_size)
      return OPUS_SEAM_EINVAL;
   return written;
}

void
opus_seam_records_dump_csv(const OpusSeamRecord *records, int count,
                           FILE *stream)
{
   char row[1024];
   int i;
   if (stream == NULL)
      return;
   fputs(opus_seam_record_csv_header(), stream);
   fputc('\n', stream);
   if (records == NULL)
      return;
   for (i = 0; i < count; i++)
   {
      if (opus_seam_record_to_csv(&records[i], row, sizeof(row)) > 0)
      {
         fputs(row, stream);
         fputc('\n', stream);
      }
   }
}
