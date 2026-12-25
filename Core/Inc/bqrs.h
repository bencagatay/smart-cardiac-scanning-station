/**
 ******************************************************************************
 * @file    bqrs.h
 * @brief   A second, DELIBERATELY simple QRS detector, used only to cross-
 *          check Pan-Tompkins for the bSQI agreement sub-score in sqi.c.
 *
 * WHY A SEPARATE, WORSE DETECTOR
 * -------------------------------
 * A signal-quality estimate built from a single detector's own internal
 * state (SPKI/NPKI, search-back rate) cannot tell "clean signal, detector
 * happy" apart from "detector confidently wrong". The standard fix (bSQI,
 * Li et al. 2008) is to run a SECOND, independently-implemented detector and
 * measure how often the two agree on where the beats are. Agreement on a
 * genuine QRS is likely even between two different algorithms; agreement on
 * motion artefact is much less likely. This detector must NOT share state,
 * thresholds, or filtering with pan_tompkins.c - if it did, the two would
 * fail together and the cross-check would be worthless.
 *
 * This is a short-window derivative-energy threshold crossing: no biquad
 * band-pass, no 150 ms MWI, no adaptive dual threshold, no search-back, no
 * T-wave logic - still a fundamentally different (and much cheaper) pipeline
 * than pan_tompkins.c, just one that integrates over a few milliseconds
 * instead of firing on a single raw derivative sample.
 *
 * INPUT IS ALREADY MAINS-NOTCHED - DON'T RE-NOTCH HERE
 * ------------------------------------------------------
 * BQRS_Step is fed r.ecg_f, which is ECGF_Step()'s output (ecg_filter.h):
 * baseline-wander removal AND a 50 Hz mains notch, added there after this
 * detector's own tuning turned out to depend on how much mains hum a given
 * session happened to pick up (see TUNING HISTORY below). Notching AGAIN in
 * here would cascade four notch stages instead of the two the parameters
 * below were validated against, quietly shifting this detector's actual
 * frequency response away from what was measured. If ECGF_Step ever stops
 * notching, this detector's bSQI will silently degrade on noisy mains - that
 * dependency is worth knowing about, not hidden by a defensive second notch.
 *
 * TUNING HISTORY (measured against 4 on-device recordings in
 * host_tool/recordings: 2026-07-17 ~104 s/~76 bpm/132 PT beats, 2026-07-17
 * ~79 s/95 PT beats, 2026-07-18 ~106 s/141 PT beats, 2026-07-18 ~78 s/107 PT
 * beats with ~35 s clean + ~30 s deliberately induced motion at the end)
 * ------------------------------------------------------------------------
 * v1 was a single-sample |derivative| vs. an EMA of itself, threshold 0.65x.
 * It fired at ~5 Hz (its refractory ceiling) on the first recording, 3.9x
 * the true beat count - requiring only 65% of a *recent-average* derivative
 * is barely a threshold. Firmware bSQI (sqi.c) averaged ~23% as a result.
 *
 * v2 summed d^2 over a short window before comparing to its envelope (a real
 * QRS upstroke has sustained energy across several samples, isolated noise
 * mostly doesn't) and fixed app.c's match window to account for bqrs firing
 * ~27-30 ms before PT's own (MWI-delayed) peak. Tuned against ONLY the first
 * recording, it scored ~91.5% bSQI there - but ~32% on the third recording
 * (2026-07-18, same subject, same setup, far less mains hum). That gap
 * traced to the first/second/fourth recordings carrying a 50 Hz mains tone
 * at 2.5x-4.1x the power of the QRS band (5-15 Hz) itself - laptop on
 * charger, almost certainly a USB ground loop into the AD8232 front end.
 * v2's short energy window was, without meaning to, tuned to a signal where
 * a huge, fairly stable 50 Hz carrier dominated the derivative-energy
 * envelope; it fell apart on a recording without that carrier. A single
 * good-looking number from one recording was not evidence of a working
 * detector - it needed a second, differently-noisy recording to catch this,
 * which is the whole reason this exists as a witness in the first place.
 *
 * v3 moved mains rejection to ECGF_Step (ecg_filter.h) - shared with the
 * OLED/CSV display path, which had the same problem and no fix at all - and
 * re-swept (window, threshold, envelope rate) jointly across all four
 * recordings against that notched input, optimising for the WORST
 * recording's bSQI (not the average of one) to avoid repeating v2's
 * mistake. window=15 samples (15 ms), threshold=2.5, envelope alpha=0.05
 * gave the best worst-case figure: 70.0% on the hardest recording,
 * 73.7/85.4/85.7% on the other three (78.7% mean) - a real, if less
 * flattering, number that held up across recordings with very different
 * noise profiles instead of one that only looked good on the recording it
 * was picked from. On the fourth recording's labelled clean-vs-artefact
 * segments specifically: 92.5% on the clean first ~35 s, 82.0% on the
 * deliberately-shaken last ~30 s (one window dropped to 40%) - the detector
 * does track real signal-quality changes, just not as dramatically as a
 * single flattering number suggested.
 ******************************************************************************
 */
#ifndef BQRS_H
#define BQRS_H

#include <stdint.h>
#include "arm_math.h"

#define BQRS_REFRACTORY_MS  200u    /* same physiological floor as PT_REFRACTORY */
#define BQRS_ENV_ALPHA      0.05f   /* envelope smoothing rate                   */
#define BQRS_ENERGY_WIN     15u     /* short energy-integration window, samples  */

/* Fire when the windowed derivative energy exceeds this * env. See the
   TUNING HISTORY note above the file header for how 2.5 was measured. */
#define BQRS_THR_FRACTION   2.5f

typedef struct {
    float32_t prev;                          /* x[n-1], for the one-sample derivative */
    float32_t energy_ring[BQRS_ENERGY_WIN];   /* ring of d^2 over the last window      */
    uint32_t  energy_idx;
    float32_t energy_sum;                     /* running sum, O(1) update per sample   */
    float32_t env;                            /* running envelope of the windowed energy */
    uint32_t  since_last;                     /* samples since the last accepted beat  */
} BQRS_Handle;

/** @brief Reset the detector. Call once at start-up. */
static inline void BQRS_Init(BQRS_Handle *h)
{
    h->prev = 0.0f;
    for (uint32_t i = 0u; i < BQRS_ENERGY_WIN; ++i) h->energy_ring[i] = 0.0f;
    h->energy_idx = 0u;
    h->energy_sum = 0.0f;
    h->env        = 0.0f;
    h->since_last = BQRS_REFRACTORY_MS;
}

/**
 * @brief  Feed one sample (r.ecg_f - see the "INPUT IS ALREADY MAINS-NOTCHED"
 *         note above for why that matters here).
 * @retval 1 if this sample is judged a beat, else 0.
 * @note   MAIN LOOP ONLY - it runs once per drained ring sample, not in the
 *         ADC ISR. One subtract, one multiply, one ring update: negligible
 *         cost even at BQRS_ENERGY_WIN samples of history.
 */
static inline uint8_t BQRS_Step(BQRS_Handle *h, float32_t x)
{
    const float32_t d = x - h->prev;
    const float32_t e = d * d;
    h->prev = x;

    /* O(1) moving-window sum of the derivative energy, same running-sum
       ring trick pan_tompkins.c uses for its own (much longer) MWI. */
    h->energy_sum -= h->energy_ring[h->energy_idx];
    h->energy_ring[h->energy_idx] = e;
    h->energy_sum += e;
    if (++h->energy_idx >= BQRS_ENERGY_WIN) h->energy_idx = 0u;

    const float32_t energy = h->energy_sum * (1.0f / (float32_t)BQRS_ENERGY_WIN);

    h->env = (1.0f - BQRS_ENV_ALPHA) * h->env + BQRS_ENV_ALPHA * energy;
    h->since_last++;

    uint8_t fired = 0u;
    /* h->env > 1.0f: refuse to fire on pure flatline, where env is ~0 and any
       tiny ADC jitter would otherwise cross a near-zero threshold. */
    if (energy > (BQRS_THR_FRACTION * h->env) &&
        h->env > 1.0f &&
        h->since_last >= BQRS_REFRACTORY_MS)
    {
        fired = 1u;
        h->since_last = 0u;
    }
    return fired;
}

#endif /* BQRS_H */
