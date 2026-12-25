/**
 ******************************************************************************
 * @file    sqi.h
 * @brief   ECG signal-quality index. Gates the displayed heart rate.
 *
 * The problem this solves
 * -----------------------
 * The lead-off pins answer exactly one question: is the electrode touching
 * skin? They say nothing about the far more common failure - electrodes ON,
 * patient moving, and the trace buried in motion artefact. Pan-Tompkins keeps
 * firing on that garbage, RR intervals scatter, and the BPM readout swings
 * between 40 and 190 while looking perfectly confident.
 *
 * A real bedside monitor does not do this. When the signal degrades it FREEZES
 * the last trustworthy number, or blanks it. Showing nothing beats showing a
 * number that is wrong. That is the entire point of this module.
 *
 * How the score is built (0 = unusable, 100 = clean)
 * --------------------------------------------------
 * Four cheap evidence sources:
 *
 *   1. SNR      = SPKI / NPKI, the detector's own signal-peak vs noise-peak
 *                 estimates on the integrated signal. A clean lead-II trace
 *                 runs 10-30x. Under 3x the threshold is sitting in the noise.
 *
 *   2. Search-back fraction. A beat recovered by search-back is a beat that
 *                 failed the primary threshold. One in twenty is normal. One
 *                 in three means the detector is guessing.
 *
 *   3. RR coefficient of variation (SD / mean) over the recent window. Sinus
 *                 rhythm sits near 0.03-0.08. Artefact drives it past 0.30.
 *
 *   4. bSQI: agreement with bqrs.h, a second, independently-implemented QRS
 *                 detector (see that header for why it must stay independent).
 *                 High agreement on WHERE the beats are is strong evidence
 *                 they are real; caller passes -1.0f while too few beats have
 *                 accumulated to measure it yet, and the previous sub-score
 *                 is held rather than punished for missing data.
 *
 * NOTE ON (3): atrial fibrillation ALSO drives CV past 0.30, and AF is exactly
 * what you least want to suppress. So CV is weighted lowest of the four, and
 * a low score never suppresses the arrhythmia flags - only the BPM digits.
 * A "bad signal" verdict must never silence a real finding.
 *
 * This is still a heuristic, not a validated clinical SQI - but with (4) it is
 * now architecturally the same idea as bSQI (Li et al. 2008): two independent
 * detectors voting on the same beats.
 ******************************************************************************
 */
#ifndef SQI_H
#define SQI_H

#include <stdint.h>
#include "arm_math.h"

/* Compile-time defaults. Runtime-tunable via SQI_SetThresholds() - see the
   UART "SET SQI" command in app.c. */
#define SQI_FREEZE_BELOW    40u
#define SQI_BLANK_BELOW     20u
#define SQI_STALE_MS        8000u

typedef struct {
    uint8_t   score;        /* 0..100, exponentially smoothed              */
    uint8_t   seeded;

    /* Sub-scores, exposed for tuning and for the CSV. */
    uint8_t   s_snr;
    uint8_t   s_searchback;
    uint8_t   s_rrcv;
    uint8_t   s_bsqi;        /* agreement with the second detector, bqrs.h */

    /* Frozen-BPM state. */
    float32_t bpm_held;
    uint32_t  bpm_held_ms;

    /* Search-back fraction is measured over a sliding beat window. */
    uint32_t  last_beats;
    uint32_t  last_sb;

    /* Runtime-adjustable gate thresholds; SQI_Init seeds them from the
       #defines above. */
    uint8_t   freeze_below;
    uint8_t   blank_below;
    uint32_t  stale_ms;
} SQI_Handle;

void SQI_Init(SQI_Handle *s);

/**
 * @brief  Recompute the score. Call once per beat, from the main loop.
 * @param  spki       detector signal-peak estimate (PT_Handle.spki)
 * @param  npki       detector noise-peak estimate  (PT_Handle.npki)
 * @param  n_beats    PT_Handle.n_beats
 * @param  n_sb       PT_Handle.n_searchback
 * @param  rr_cv      RR standard deviation / mean; pass 0 if not yet valid
 * @param  lead_off   non-zero forces the score to 0
 * @param  bsqi_pct   0..100 agreement with the second detector this window,
 *                    or a negative value if not enough beats have accumulated
 *                    yet to measure it (the previous sub-score is kept).
 * @retval the new score
 */
uint8_t SQI_Update(SQI_Handle *s, float32_t spki, float32_t npki,
                   uint32_t n_beats, uint32_t n_sb,
                   float32_t rr_cv, uint8_t lead_off, float32_t bsqi_pct);

/**
 * @brief  Override the gate thresholds at runtime (UART "SET SQI" command).
 * @param  stale_ms  pass 0 to leave the stale timeout unchanged.
 */
static inline void SQI_SetThresholds(SQI_Handle *s, uint8_t freeze_below,
                                     uint8_t blank_below, uint32_t stale_ms)
{
    s->freeze_below = freeze_below;
    s->blank_below  = blank_below;
    if (stale_ms > 0u) s->stale_ms = stale_ms;
}

/**
 * @brief  Decide what heart rate the operator is allowed to see.
 * @param  bpm_live  the detector's current smoothed BPM
 * @param  now_ms    HAL_GetTick()
 * @retval the BPM to display, or 0.0f meaning "show dashes"
 *
 * Above the freeze threshold the live value passes through and is latched.
 * Between the two thresholds the latched value is held. Below the blank
 * threshold, or once the latched value has gone stale, nothing is shown.
 */
float32_t SQI_GateBPM(SQI_Handle *s, float32_t bpm_live, uint32_t now_ms);

/** @brief Short label for the OLED, or "" when the signal is fine. */
const char *SQI_Label(const SQI_Handle *s);

#endif /* SQI_H */
