/*
 * Seam cross-fade with correlation-guided phase alignment and a seam
 * quality ledger for decoded interleaved PCM segments.
 *
 * The module is independent of libopus/libogg: it consumes float PCM of
 * the kind returned by op_read_float() and can be used with any PCM
 * buffers. It is built as part of libopusfile so applications that link
 * libopusfile can call opus_seam_chain() directly on decoded segments.
 */

#if !defined(_opusfile_seam_h)
# define _opusfile_seam_h (1)

#include <stddef.h>
#include <stdio.h>

#if defined(__cplusplus)
extern "C" {
#endif

#if defined(__GNUC__) && (__GNUC__ >= 4)
#  pragma GCC visibility push(default)
#endif

#define OPUS_SEAM_VERSION_MAJOR (1)
#define OPUS_SEAM_VERSION_MINOR (0)
#define OPUS_SEAM_VERSION_PATCH (0)

/* Special value for OpusSeamConfig.fade_length: choose the automatic fade
 * length (20 ms at the output rate, bounded by the analysis window and the
 * available samples). This is the value set by opus_seam_config_init(). */
#define OPUS_SEAM_FADE_AUTO (0)

/* Special value for OpusSeamConfig.fade_length: force a zero-length overlay
 * (plain sample-to-sample concatenation). The record then carries
 * OpusSeamRecord.fade_length == 0. */
#define OPUS_SEAM_FADE_NONE (-1)

/* Return codes. */
enum OpusSeamStatus
{
   OPUS_SEAM_OK = 0,
   OPUS_SEAM_EINVAL = -1,
   OPUS_SEAM_ENOMEM = -2,
   OPUS_SEAM_ESHORT = -3
};

/* Blend curve for the overlap region. */
enum OpusSeamCurve
{
   OPUS_SEAM_CURVE_LINEAR = 0,
   OPUS_SEAM_CURVE_EQUAL_POWER = 1
};

/* Per-seam diagnostic flags stored in OpusSeamRecord.flags. */
enum OpusSeamFlag
{
   OPUS_SEAM_FLAG_SILENT = 1u << 0,
   OPUS_SEAM_FLAG_PEAK_AMBIGUOUS = 1u << 1,
   OPUS_SEAM_FLAG_PLACEMENT_CLAMPED = 1u << 2,
   OPUS_SEAM_FLAG_RATE_CONVERTED = 1u << 3,
   OPUS_SEAM_FLAG_CHANNEL_CONVERTED = 1u << 4,
   OPUS_SEAM_FLAG_ZERO_FADE = 1u << 5,
   OPUS_SEAM_FLAG_WEAK_CORRELATION = 1u << 6,
   OPUS_SEAM_FLAG_PEAK_AT_RANGE_BOUNDARY = 1u << 7
};

/* One decoded PCM segment. Samples are interleaved by channel:
 * samples[frame * channels + channel]. The buffer is borrowed; the seam
 * functions never free it. */
typedef struct OpusSeamSegment
{
   const float *samples;
   size_t       frames;
   int          channels;
   int          sample_rate;
} OpusSeamSegment;

/* Configuration for seam analysis and rendering. Pass NULL to the
 * processing functions for the defaults from opus_seam_config_init().
 * A zero field selects its built-in default. */
typedef struct OpusSeamConfig
{
   int    sample_rate;
   int    channels;
   int    correlation_window;
   int    max_shift;
   int    fade_length;
   int    curve;
   double peak_tie_tolerance;
   double correlation_threshold;
   unsigned int reserved_flags;
} OpusSeamConfig;

/*
 * One row of the seam ledger. The required record
 * "seam - correlation peak position - fade length - residual
 * discontinuity" is kept as the first four fields in that order and is
 * serialized first by opus_seam_record_to_csv().
 *
 * correlation_peak is the selected signed cross-correlation lag in output
 * frames with the convention ncc(k) = sum x[i] * y[i + k], where x is
 * A's last correlation_window frames and y is B's first such frames. A
 * positive lag means the matching point in B's edge window lies k frames
 * later than the corresponding position in A's window.
 *
 * residual_discontinuity is the largest absolute adjacent-sample step
 * |out[n+1] - out[n]| over the seam zone (worst channel), in float
 * amplitude units.
 */
typedef struct OpusSeamRecord
{
   int    seam_index;
   int    correlation_peak;
   int    fade_length;
   double residual_discontinuity;

   double pre_discontinuity;
   double residual_rms;
   double peak_correlation;
   int    peak_unique;
   int    tied_peak_count;
   int    overlay_offset;
   int    seam_output_start;
   int    sample_rate_a;
   int    sample_rate_b;
   int    sample_rate_out;
   int    channels_out;
   unsigned int flags;
} OpusSeamRecord;

/* Result of stitching exactly two segments: owned interleaved output PCM
 * and the seam ledger row. Release with opus_seam_result_clear(). */
typedef struct OpusSeamResult
{
   float          *samples;
   size_t          frames;
   int             channels;
   int             sample_rate;
   OpusSeamRecord  record;
} OpusSeamResult;

/* A pair of segments forming one seam, for batch processing. */
typedef struct OpusSeamPair
{
   OpusSeamSegment a;
   OpusSeamSegment b;
} OpusSeamPair;

/* Fill cfg with the built-in defaults. Never fails. */
void opus_seam_config_init(OpusSeamConfig *cfg);

/* Analyze and stitch exactly two segments with a correlation-guided
 * cross-fade and phase alignment. Returns OPUS_SEAM_OK or a negative
 * OpusSeamStatus. */
int opus_seam_crossfade(const OpusSeamSegment *a,
                        const OpusSeamSegment *b,
                        const OpusSeamConfig *cfg,
                        OpusSeamResult *result);

/* Release the output buffer owned by result and reset it. */
void opus_seam_result_clear(OpusSeamResult *result);

/* Process an array of independent seam pairs. Every pair runs the full
 * analyze + blend + metric pipeline; ledger rows are written to records
 * (at most record_capacity rows, seam_index set to the pair ordinal).
 * Output audio is not retained by this entry point. Returns the number of
 * seams processed (== count) on success, or a negative status. */
int opus_seam_process_batch(const OpusSeamPair *pairs, int count,
                            const OpusSeamConfig *cfg,
                            OpusSeamRecord *records, int record_capacity);

/* Concatenate count segments into one owned output buffer, applying a
 * correlation-guided cross-fade at each of the count-1 seams. All segments
 * are normalized to the common output rate/channel count (default: the
 * format of segments[0]). Records are written in order; at most
 * record_capacity rows are stored. *out_samples must be released with
 * free(). Returns OPUS_SEAM_OK or a negative status. */
int opus_seam_chain(const OpusSeamSegment *segments, int count,
                    const OpusSeamConfig *cfg,
                    float **out_samples, size_t *out_frames,
                    int *out_channels, int *out_sample_rate,
                    OpusSeamRecord *records, int record_capacity);

/* CSV column header; the first four columns are
 * seam_index,correlation_peak,fade_length,residual_discontinuity.
 * The returned string is static storage. */
const char *opus_seam_record_csv_header(void);

/* Format one record as a single CSV row (without trailing newline) into
 * buf. Returns the number of characters written excluding the NUL, or a
 * negative value if buf is too small / arguments are invalid. */
int opus_seam_record_to_csv(const OpusSeamRecord *record,
                            char *buf, size_t buf_size);

/* Dump count records as CSV (header plus one row per record) to stream. */
void opus_seam_records_dump_csv(const OpusSeamRecord *records, int count,
                                FILE *stream);

/* Largest absolute adjacent-sample difference and RMS difference over the
 * first-difference indices [diff_lo, diff_hi] (difference n compares
 * output frames n-1 and n). The worst channel is used for the maximum.
 * Returns the maximum jump; rms receives the RMS if non-NULL. */
double opus_seam_zone_metrics(const float *pcm, size_t frames, int channels,
                              size_t diff_lo, size_t diff_hi, double *rms);

#if defined(__GNUC__) && (__GNUC__ >= 4)
#  pragma GCC visibility pop
#endif

#if defined(__cplusplus)
}
#endif

#endif
