/**
 ******************************************************************************
 * @file    pan_tompkins.c
 * @brief   Block-based Pan-Tompkins QRS detection using ARM CMSIS-DSP (f32).
 *
 * Each numbered stage below maps directly onto the classic Pan & Tompkins
 * (1985) algorithm, including the two features the previous revision was
 * missing: SEARCH-BACK (recover beats that failed the primary threshold) and
 * T-WAVE DISCRIMINATION (reject the T wave that follows a QRS too closely).
 *
 * Everything is single-precision float on the Cortex-M4F hardware FPU, so an
 * 8-sample block costs a few microseconds - comfortably inside the 8 ms budget
 * that a 1 kHz / 8-sample block allows.
 ******************************************************************************
 */
#include "pan_tompkins.h"
#include <string.h>

/* ---------------------------------------------------------------------------
 * Band-pass biquad coefficients: 2nd-order Butterworth, 5-15 Hz @ 1 kHz.
 * Stored as CMSIS Direct-Form-1 sets {b0, b1, b2, a1, a2}, where a1/a2 are
 * ALREADY sign-negated relative to the transfer-function denominator
 * (CMSIS computes y = b0*x + ... + a1*y[n-1] + a2*y[n-2]).
 * Regenerate with scipy.signal.butter(2,[5,15],btype='bandpass',fs=1000).
 * ------------------------------------------------------------------------- */
static const float32_t PT_BP_COEFFS[5u * PT_BP_STAGES] = {
    /* section 1 */
    0.0009446918f,  0.0018893837f,  0.0009446918f,  1.9328425837f, -0.9395859542f,
    /* section 2 */
    1.0000000000f, -2.0000000000f,  1.0000000000f,  1.9725637120f, -0.9738074848f
};

/* Threshold learning rates (Pan-Tompkins standard values). */
#define PT_ALPHA_PEAK    0.125f  /* 1/8 : weight of a new peak                 */
#define PT_ALPHA_KEEP    0.875f  /* 7/8 : memory of the running estimate       */
#define PT_ALPHA_SB_PEAK 0.25f   /* 1/4 : search-back beats learn faster       */
#define PT_ALPHA_SB_KEEP 0.75f
#define PT_THR_FRACTION  0.25f   /* THRESHOLD1 sits 25% up from the noise floor */
#define PT_THR2_FRACTION 0.5f    /* THRESHOLD2 = half of THRESHOLD1             */

/* BPM smoothing (exponential). Lowered from 0.8 -> 0.6 so the displayed rate
   tracks real transients (exercise onset, ectopy) instead of lagging ~5 beats
   behind. Raw RR is streamed unsmoothed for the HRV module to chew on. */
#define PT_BPM_SMOOTH    0.6f


/* ==========================================================================
 * Small helpers.
 * ======================================================================== */

/* Max |derivative| over the last PT_SLOPE_WIN samples. 30 compares per sample
   at 1 kHz = 30 kOPS: free. Used as the QRS "steepness" for T-wave rejection. */
static inline float32_t slope_push(PT_Handle *h, float32_t d)
{
    const float32_t a = (d < 0.0f) ? -d : d;

    h->slope_win[h->slope_idx] = a;
    if (++h->slope_idx >= PT_SLOPE_WIN) h->slope_idx = 0u;

    float32_t mx = 0.0f;
    for (uint32_t k = 0u; k < PT_SLOPE_WIN; ++k)
        if (h->slope_win[k] > mx) mx = h->slope_win[k];
    return mx;
}

/* Rolling mean over the last N RR intervals (integer, no divide by zero). */
static inline uint32_t rr_mean(const uint32_t *buf, uint8_t n)
{
    if (n == 0u) return 0u;
    uint32_t s = 0u;
    for (uint8_t k = 0u; k < n; ++k) s += buf[k];
    return s / n;
}

static void rr_update(PT_Handle *h, uint32_t rr)
{
    /* RR AVERAGE ONE: the last 8 intervals, unconditionally. */
    h->rr1[h->rr1_idx] = rr;
    if (++h->rr1_idx >= PT_RR_HIST) h->rr1_idx = 0u;
    if (h->rr1_n < PT_RR_HIST) h->rr1_n++;
    h->rr_avg1 = rr_mean(h->rr1, h->rr1_n);

    /* RR AVERAGE TWO: only intervals inside the "regular" band around the
       existing RR_AVG2. This is what makes the miss-limit robust against an
       ectopic beat suddenly halving the expected interval. */
    uint8_t regular = 1u;
    if (h->rr_avg2 != 0u)
    {
        const uint32_t lo = (uint32_t)(PT_RR_LOW_FRAC  * (float32_t)h->rr_avg2);
        const uint32_t hi = (uint32_t)(PT_RR_HIGH_FRAC * (float32_t)h->rr_avg2);
        regular = (rr >= lo && rr <= hi) ? 1u : 0u;
    }

    if (regular)
    {
        h->rr2[h->rr2_idx] = rr;
        if (++h->rr2_idx >= PT_RR_HIST) h->rr2_idx = 0u;
        if (h->rr2_n < PT_RR_HIST) h->rr2_n++;
        h->rr_avg2 = rr_mean(h->rr2, h->rr2_n);
    }
}

/* The RR beyond which we assume a beat was missed and go looking for it. */
static inline uint32_t rr_miss_limit(const PT_Handle *h)
{
    if (h->rr_avg2 == 0u) return PT_RR_MISS_CAP;   /* not seeded yet */
    uint32_t lim = (uint32_t)(PT_RR_MISS_FRAC * (float32_t)h->rr_avg2);
    return (lim > PT_RR_MISS_CAP) ? PT_RR_MISS_CAP : lim;
}

/* Commit a confirmed QRS: update SPKI, RR averages, BPM. */
static void confirm_beat(PT_Handle *h, float32_t peak, float32_t slope,
                         uint32_t rr, uint8_t via_searchback,
                         PT_SampleResult *slot)
{
    slot->r_peak     = 1u;
    slot->searchback = via_searchback;
    slot->rr_ms      = (rr > 65535u) ? 65535u : (uint16_t)rr;

    /* A beat recovered by search-back is, by construction, weaker than the
       running estimate. Let it pull SPKI down faster so the threshold tracks
       a genuine amplitude drop instead of oscillating around it. */
    if (via_searchback) {
        h->spki = PT_ALPHA_SB_PEAK * peak + PT_ALPHA_SB_KEEP * h->spki;
        h->n_searchback++;
    } else {
        h->spki = PT_ALPHA_PEAK * peak + PT_ALPHA_KEEP * h->spki;
    }

    h->last_r_slope = slope;
    h->n_beats++;

    if (rr > 0u)
    {
        rr_update(h, rr);
        h->last_rr = rr;

        const float32_t inst_bpm = 60000.0f / (float32_t)rr;   /* rr in ms */
        if (inst_bpm >= 20.0f && inst_bpm <= 250.0f)
        {
            h->bpm = (h->bpm > 1.0f)
                   ? (PT_BPM_SMOOTH * h->bpm + (1.0f - PT_BPM_SMOOTH) * inst_bpm)
                   : inst_bpm;
        }
    }

    /* Drop any held candidate: it belonged to the interval we just closed. */
    h->sb_peak = 0.0f;
}


/* ==========================================================================
 * Public API.
 * ======================================================================== */

void PT_Init(PT_Handle *h)
{
    memset(h, 0, sizeof(*h));

    /* Stage 1: init the CMSIS biquad cascade with our coefficient table. */
    arm_biquad_cascade_df1_init_f32(&h->bp, PT_BP_STAGES, PT_BP_COEFFS,
                                    h->bp_state);

    /* Start already "past" the refractory window so the first genuine peak is
       allowed through the instant the learning phase ends. */
    h->samples_since_r = PT_REFRACTORY;

    /* Learning phase: for the first PT_WARMUP samples we only observe the
       integrated signal to seed SPKI/NPKI. Without this the threshold starts
       at 0 and the detector fires on its own startup transient. */
    h->warmup = PT_WARMUP;
}


void PT_ProcessBlock(PT_Handle *h, const float32_t *in, PT_SampleResult *out)
{
    float32_t bp[PT_BLOCK_SIZE];   /* Stage 1 output */
    float32_t dv[PT_BLOCK_SIZE];   /* Stage 2 output */
    float32_t sq[PT_BLOCK_SIZE];   /* Stage 3 output */
    uint32_t  i;

    /* ============================ STAGE 1 ============================ *
     * Band-pass filter (5-15 Hz). CMSIS processes the whole block in one
     * call; the filter state carries over between blocks.               */
    arm_biquad_cascade_df1_f32(&h->bp, in, bp, PT_BLOCK_SIZE);

    /* ============================ STAGE 2 ============================ *
     * 5-point derivative:  y = (2*x[n] + x[n-1] - x[n-3] - 2*x[n-4]) / 8
     * Approximates the QRS slope. deriv_hist holds x[n-1..n-4].         */
    for (i = 0u; i < PT_BLOCK_SIZE; ++i)
    {
        const float32_t x = bp[i];

        dv[i] = (2.0f * x
               + h->deriv_hist[0]
               - h->deriv_hist[2]
               - 2.0f * h->deriv_hist[3]) * 0.125f;

        h->deriv_hist[3] = h->deriv_hist[2];
        h->deriv_hist[2] = h->deriv_hist[1];
        h->deriv_hist[1] = h->deriv_hist[0];
        h->deriv_hist[0] = x;
    }

    /* ============================ STAGE 3 ============================ *
     * Squaring: point-wise, non-linear amplification of the slope.
     * Vectorised - one CMSIS call for the whole block.                  */
    arm_mult_f32(dv, dv, sq, PT_BLOCK_SIZE);

    for (i = 0u; i < PT_BLOCK_SIZE; ++i)
    {
        out[i].bandpassed = bp[i];
        out[i].r_peak     = 0u;
        out[i].searchback = 0u;
        out[i].rr_ms      = 0u;
        out[i].peak_age   = 0u;

        /* Track QRS steepness in a 30 ms sliding window (for T-wave logic). */
        const float32_t slope_now = slope_push(h, dv[i]);

        /* ========================== STAGE 4 ========================== *
         * Moving-window integration over PT_MWI_WIN samples, as an O(1)
         * running sum on a ring buffer (no re-summation).               */
        h->mwi_sum -= h->mwi_ring[h->mwi_idx];   /* drop the oldest sample */
        h->mwi_ring[h->mwi_idx] = sq[i];         /* insert the newest      */
        h->mwi_sum += sq[i];
        if (++h->mwi_idx >= PT_MWI_WIN) h->mwi_idx = 0u;

        const float32_t mwi = h->mwi_sum * (1.0f / (float32_t)PT_MWI_WIN);
        out[i].mwi = mwi;

        /* ========================== STAGE 5 ========================== *
         * Dual adaptive threshold, peak detection, T-wave rejection and
         * search-back. A peak is an up->down slope transition on the MWI;
         * the candidate value is the PREVIOUS sample (the local maximum). */
        h->samples_since_r++;

        const uint8_t going_up = (mwi > h->prev_mwi) ? 1u : 0u;

        /* ---- Learning phase: seed the thresholds, emit no peaks ---- */
        if (h->warmup)
        {
            /* Ignore the first ~400 ms so the band-pass startup transient
               (a huge, non-physiological MWI spike) does not poison the SPKI
               seed and lock the threshold uselessly high. */
            if (h->warmup < (PT_WARMUP - 400u))
            {
                if (mwi > h->warm_max) h->warm_max = mwi;
                h->npki = 0.98f * h->npki + 0.02f * mwi;  /* noise floor */
            }

            if (--h->warmup == 0u)
            {
                h->spki = h->warm_max;
                if (h->npki < (0.001f * h->warm_max))
                    h->npki = 0.25f * h->warm_max;
            }
            h->ascending = going_up;
            h->prev_mwi  = mwi;
            continue;
        }

        /* Slow decay if the signal amplitude collapses entirely. This is the
           last-resort recovery path; search-back below handles the normal
           "one weak beat" case far sooner. */
        if (h->samples_since_r > PT_RR_MISS_CAP)
            h->spki = 0.999f * h->spki + 0.001f * h->npki;

        const float32_t thr1 = h->npki + PT_THR_FRACTION * (h->spki - h->npki);
        const float32_t thr2 = PT_THR2_FRACTION * thr1;

        /* ---- Local maximum on the integrated signal? ---- */
        if (h->ascending && !going_up)
        {
            const float32_t peak = h->prev_mwi;
            /* The maximum was one sample ago. */
            const uint32_t  age  = (h->samples_since_r > 0u)
                                 ? (h->samples_since_r - 1u) : 0u;

            if (peak > thr1 && age >= PT_REFRACTORY)
            {
                /* ---- T-WAVE DISCRIMINATION ----
                   A QRS arriving less than 360 ms after the last one is
                   physiologically suspicious. A real premature QRS is still
                   steep; a T wave is not. Compare the slopes. */
                const uint8_t too_soon =
                    (h->last_rr > 0u) && (age < PT_TWAVE_RR_MS);
                const uint8_t is_twave =
                    too_soon && (slope_now < PT_TWAVE_SLOPE * h->last_r_slope);

                if (is_twave)
                {
                    /* Not a beat. Feed the noise estimate so the threshold
                       creeps up around this recurring T-wave energy. */
                    h->npki = PT_ALPHA_PEAK * peak + PT_ALPHA_KEEP * h->npki;
                }
                else
                {
                    confirm_beat(h, peak, slope_now, age, 0u, &out[i]);
                    h->samples_since_r = 0u;
                }
            }
            else if (peak > thr2 && age >= PT_REFRACTORY)
            {
                /* Sub-threshold but above THRESHOLD2: hold the strongest such
                   candidate. If no beat shows up before the miss limit, this
                   is the one we go back for. */
                if (peak > h->sb_peak)
                {
                    h->sb_peak  = peak;
                    h->sb_age   = age;
                    h->sb_slope = slope_now;
                }
                h->npki = PT_ALPHA_PEAK * peak + PT_ALPHA_KEEP * h->npki;
            }
            else
            {
                /* Plain noise: nudge the noise-peak estimate. */
                h->npki = PT_ALPHA_PEAK * peak + PT_ALPHA_KEEP * h->npki;
            }
        }

        /* ---- SEARCH-BACK ----
           No beat for longer than 1.66 x RR_AVG2? Re-examine the interval and
           accept the best candidate that cleared THRESHOLD2. The peak really
           occurred sb_age samples after the last R, so the recovered RR is
           sb_age and the new "time since R" is whatever has elapsed since.
           The r_peak flag is raised on the current sample - a bounded lag of
           at most (rr_miss - sb_age) ms - rather than buffering output to
           rewrite history. rr_ms (the interval) is exact either way; only the
           SAMPLE POSITION of the marker is late. peak_age carries that lag in
           samples so a caller building a beat-time series (the HRV tachogram)
           can recover the true instant instead of using "now". Streaming a
           beat late beats never streaming it. */
        if (!out[i].r_peak &&
            h->sb_peak > 0.0f &&
            h->samples_since_r > rr_miss_limit(h))
        {
            const uint32_t elapsed = h->samples_since_r - h->sb_age;
            const float32_t peak   = h->sb_peak;
            const float32_t slope  = h->sb_slope;
            const uint32_t  rr     = h->sb_age;

            confirm_beat(h, peak, slope, rr, 1u, &out[i]);
            out[i].peak_age = (elapsed > 65535u) ? 65535u : (uint16_t)elapsed;
            h->samples_since_r = elapsed;
        }

        h->ascending = going_up;
        h->prev_mwi  = mwi;
    }
}
