# Opusfile seam cross-fade and phase alignment

Two independently decoded audio segments joined by a plain
sample-to-sample concatenation often produce an audible **click** at the
junction: the last sample of segment A and the first sample of segment B
have unrelated amplitudes and phases, so the output contains a step — an
impulse-like broadband transient.

The seam module (`include/opusfile_seam.h`, `src/opusseam.c`) removes that
click with:

1. waveform cross-correlation of the edge windows of the two segments to
   find the correlation peak (the phase-alignment lag);
2. a correlation-guided placement of the overlap (cross-fade) window on
   that peak, so corresponding waveform points are overlaid;
3. a linear (equal-gain) or equal-power blend of the overlap;
4. a per-seam quality ledger row with the required record
   **seam index — correlation peak position — fade length — residual
   discontinuity**.

The module is pure C and only needs libm. It operates on interleaved
float PCM of the kind returned by `op_read_float()` /
`op_read_float_stereo()` and has no dependency on libopus or libogg, so
it can be used on any decoded PCM buffers. It is compiled into
`libopusfile` and installed as `opus/opusfile_seam.h`.

## The seam ledger record

Every processed seam produces an `OpusSeamRecord`. The four headline
columns are the first fields of the structure in this order and are the
first four CSV columns:

| Field | CSV column | Meaning |
| --- | --- | --- |
| `seam_index` | `seam_index` | Seam ordinal (between segment `i` and `i+1`), zero-based |
| `correlation_peak` | `correlation_peak` | Selected signed correlation lag in output frames |
| `fade_length` | `fade_length` | Overlap frames actually blended (`0` for a zero overlay) |
| `residual_discontinuity` | `residual_discontinuity` | Largest adjacent-sample step left in the seam zone |

Supporting diagnostics follow: raw `pre_discontinuity`, `residual_rms`,
`peak_correlation`, `peak_unique`, `tied_peak_count`, `overlay_offset`,
`seam_output_start`, declared/output sample rates and channel counts, and
a bitmask of `OpusSeamFlag` values.

`opus_seam_record_csv_header()` / `opus_seam_record_to_csv()` /
`opus_seam_records_dump_csv()` serialize the ledger for logging or
external checks.

## Algorithm

Both segments are first normalized to a common output rate and channel
count (default: the format of the first segment). Rate changes use linear
interpolation; channel conversion averages down (multi-channel → mono),
duplicates up (mono → multi-channel) or maps `c % src_channels`
otherwise.

Let `x[i]` be the mono mix of A's last `W` frames and `y[i]` the mono mix
of B's first `W` frames. The normalized cross-correlation at signed lag
`k` uses the pairing `x[i] <-> y[i+k]`:

```
ncc(k) = sum_i x[i] y[i+k] / sqrt( sum_i x[i]^2 * sum_i y[i+k]^2 )
```

The energy sums come from prefix-sum tables, so each lag is evaluated in
linear time over its valid overlap. Lags are searched over
`[-max_shift, +max_shift]` (default `max_shift = W/8`, default
`W = 512` frames).

The output timeline is:

```
| A prefix (unchanged) | blend [na-L, na) | B suffix (unchanged) |
```

A contributes its last `L` frames at output frames `[na-L, na)`; B
contributes frames `[b0, b0+L)` at the same positions. At the selected
peak `k*`, the correlated pairs coincide in the rendered output when

```
b0 = W + k* - L
```

This is the correlation-guided overlay position (`OpusSeamRecord.overlay_offset`).
If the computed placement does not fit inside B's buffers it is clamped
to the nominal `b0 = 0` and `OPUS_SEAM_FLAG_PLACEMENT_CLAMPED` is set.

The blend uses ramps over `L` frames:

- `OPUS_SEAM_CURVE_LINEAR` (default): `out = (1-t)·A + t·B`;
- `OPUS_SEAM_CURVE_EQUAL_POWER`: `out = cos(πt/2)·A + sin(πt/2)·B`.

The residual metric is the worst-channel maximum absolute first
difference `|out[n] - out[n-1]|` over the seam zone (difference indices
`[seam_output_start, na]`, covering the left ramp boundary, the blend
interior and the right suffix boundary); `opus_seam_zone_metrics()` also
returns the RMS.

## Boundary behaviour

| Case | Behaviour | Record / flag |
| --- | --- | --- |
| Seam at silence | Both edge windows are at/below the silence energy floor (mean square `< 1e-12`); correlation is skipped, peak is `0`, placement is the nominal one and the residual is `0` | `OPUS_SEAM_FLAG_SILENT` |
| Different sample rates | Each segment is resampled (linear) and channel-converted to the common output format; the record keeps both declared rates and the output rate | `OPUS_SEAM_FLAG_RATE_CONVERTED`, `OPUS_SEAM_FLAG_CHANNEL_CONVERTED` |
| Overlay length `0` | `fade_length = OPUS_SEAM_FADE_NONE` forces a hard concatenation; output is the two buffers back-to-back and the residual equals the raw junction jump | `fade_length == 0`, `OPUS_SEAM_FLAG_ZERO_FADE` |
| Non-unique correlation peak | Periodic material yields several tied local maxima within `peak_tie_tolerance` (default `0.02`) of the global maximum; they are counted and a deterministic tie-break picks the representative peak (strongest, then closest to lag `0`, then earliest lag) | `peak_unique == 0`, `tied_peak_count >= 2`, `OPUS_SEAM_FLAG_PEAK_AMBIGUOUS` |
| Weak correlation | Best normalized correlation below `correlation_threshold` (default `0.25`) | `OPUS_SEAM_FLAG_WEAK_CORRELATION`, alignment falls back to lag `0` |
| Peak at search edge | Selected peak equals `±max_shift` | `OPUS_SEAM_FLAG_PEAK_AT_RANGE_BOUNDARY` |
| Tiny / short buffers | The window and fade are clamped to the available frames; the API never over-reads or crashes | geometry fields reflect the clamped lengths |

## API entry points

- `opus_seam_crossfade()` — analyze and stitch exactly two segments,
  returning owned output PCM and one record.
- `opus_seam_process_batch()` — process an array of independent seam
  pairs (the throughput path); optionally store ledger rows.
- `opus_seam_chain()` — concatenate `count` segments into one owned
  buffer with one cross-fade per seam and a ledger row per seam.
- `opus_seam_config_init()` — defaults: `W = 512`, `max_shift = W/8`,
  automatic fade of `20 ms` bounded by `W`, linear curve, tie tolerance
  `0.02`, correlation threshold `0.25`.

Example (see `examples/seam_concat_example.c`):

```c
OpusSeamSegment a = { decoded_a, frames_a, channels, 48000 };
OpusSeamSegment b = { decoded_b, frames_b, channels, 48000 };
OpusSeamConfig cfg;
OpusSeamResult res;

opus_seam_config_init(&cfg);
if (opus_seam_crossfade(&a, &b, &cfg, &res) == OPUS_SEAM_OK) {
    printf("seam %d: peak=%d fade=%d residual=%.6f\n",
           res.record.seam_index, res.record.correlation_peak,
           res.record.fade_length, res.record.residual_discontinuity);
    /* use res.samples / res.frames ... */
    opus_seam_result_clear(&res);
}
```

## Performance

The correlation search is bounded by the configured window and shift
range and uses prefix-sum energies. The acceptance suite
(`tests/opusseam_test.c`, section 8) chains **1000 seams** on 1001
segments of 2048 frames at 48 kHz with the default configuration and
asserts the measured wall time is at most **1.0 s** (observed ~0.03 s at
`-O2` and ~0.15 s at `-O0` on the reference CI machine). The full
1000-row ledger is written to `/tmp/opusseam_chain_1000.csv` by the test.

## Building and testing

Standalone (no libopus/libogg needed):

```sh
bash tests/opusseam_check.sh
```

This compiles `src/opusseam.c` with `-std=c89 -pedantic -Wall -Wextra
-Werror`, builds `tests/opusseam_test` with `-std=c11 -O2 -Wall -Wextra
-Werror`, runs all 140 checks (including the four boundary cases and the
performance gate) and prints the boundary ledger as CSV.

CMake (wired into the `opusfile` target and `ctest`):

```sh
cmake -S . -B build -DOP_DISABLE_HTTP=ON \
      -DCMAKE_PREFIX_PATH=/path/to/opus-ogg-prefix
cmake --build build -j
ctest --test-dir build --output-on-failure
./build/examples/seam_concat_example
```

Autotools:

```sh
./autogen.sh
./configure --disable-http
make check
```
