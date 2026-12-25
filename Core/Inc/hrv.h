/**
 ******************************************************************************
 * @file    hrv.h
 * @brief   Heart-rate variability: time-domain metrics, frequency-domain
 *          LF/HF power, and simple arrhythmia flags.
 *
 * TIME DOMAIN (Task Force of the ESC/NASPE, 1996) - updated once per beat:
 *
 *   SDNN   - standard deviation of all NN intervals in the window.
 *   RMSSD  - root mean square of successive differences.
 *   pNN50  - percentage of successive differences greater than 50 ms.
 *
 * FREQUENCY DOMAIN - updated once per HRVF_PERIOD_MS, needs a long window:
 *
 *   LF   0.04-0.15 Hz   mixed sympathetic and parasympathetic, plus baroreflex
 *   HF   0.15-0.40 Hz   parasympathetic, locked to respiration
 *   LF/HF               often called "sympathovagal balance"
 *
 * READ THIS BEFORE TRUSTING LF/HF
 * -------------------------------
 * Resolving a 0.04 Hz band edge needs a window of at least 1/0.04 = 25 s just
 * to fit one cycle, and the Task Force recommends 5 minutes for short-term
 * recordings. We use 128 s (512 points at 4 Hz): enough to place the LF band,
 * NOT enough for the numbers to be comparable with published norms. Below
 * HRVF_MIN_SPAN_MS the result is refused outright, because a spectrum computed
 * over 30 s of tachogram is noise with units attached.
 *
 * The "sympathovagal balance" reading of LF/HF is also contested - LF is not a
 * clean sympathetic marker. Report the number; do not build a conclusion on it.
 *
 * COST
 * ----
 * Time domain: one pass over 64 entries, once per beat (~1 Hz). Nothing.
 * Frequency:   linear interpolation onto a 512-point grid, Hann window, one
 *              arm_rfft_fast_f32(512). A few hundred microseconds on the M4F,
 *              once every 30 seconds. Also nothing - but it runs in the MAIN
 *              LOOP, never in the ADC ISR, and it wants ~4 kB of scratch.
 *
 * CLINICAL CAVEAT
 * ---------------
 * The arrhythmia flags are crude heuristics on RR statistics, not a diagnosis.
 * Real detection needs morphology analysis and a validated classifier. Treat
 * every flag as "look at the trace", never as a finding.
 ******************************************************************************
 */
#ifndef HRV_H
#define HRV_H

#include <stdint.h>
#include "arm_math.h"

#define HRV_WIN         64u    /* RR intervals held for the statistics       */
#define HRV_MIN_N       8u     /* below this the statistics are meaningless  */
#define HRV_NN50_MS     50u    /* pNN50 threshold                            */

/* Physiological gates: reject obviously corrupt intervals before they poison
   the variance. 300 ms = 200 bpm, 2000 ms = 30 bpm. */
#define HRV_RR_MIN_MS   300u
#define HRV_RR_MAX_MS   2000u

/* ---- Frequency-domain configuration ---- */
#define HRVF_FFT_N        512u     /* power of two, required by arm_rfft_fast */
#define HRVF_FS_HZ        4.0f     /* tachogram resampling rate               */
#define HRVF_SPAN_MS      128000u  /* 512 / 4 Hz = 128 s of history           */
#define HRVF_MIN_SPAN_MS  100000u  /* refuse a spectrum on less than ~100 s   */
#define HRVF_BEATS        320u     /* beat history: 128 s at up to 150 bpm    */
#define HRVF_MIN_BEATS    60u
#define HRVF_PERIOD_MS    30000u   /* recompute every 30 s                    */

#define HRVF_LF_LO        0.04f
#define HRVF_LF_HI        0.15f
#define HRVF_HF_LO        0.15f
#define HRVF_HF_HI        0.40f

/* ---- Arrhythmia / signal-quality flags (bitmask) ---- */
#define HRV_FLAG_NONE        0x00u
#define HRV_FLAG_BRADY       0x01u  /* sustained rate < 50 bpm                */
#define HRV_FLAG_TACHY       0x02u  /* sustained rate > 120 bpm               */
#define HRV_FLAG_MISSED      0x04u  /* an RR longer than 1.66x the local mean */
#define HRV_FLAG_ECTOPIC     0x08u  /* a premature beat (RR < 80% of mean)    */
#define HRV_FLAG_IRREGULAR   0x10u  /* pNN50 sustained high: irregularly irreg.*/
#define HRV_FLAG_LEAD_OFF    0x20u  /* set externally from the AD8232 LO pins */

#define HRV_BRADY_BPM   50.0f
#define HRV_TACHY_BPM   120.0f

/* IRREGULAR hysteresis (Schmitt trigger: ON only above the high threshold,
   OFF only below the low one). 30% (the original single threshold) turned
   out to sit BELOW the median pNN50 across 1631 real "# HRV" telemetry
   samples logged from host_tool/recordings/ (min=4.8 p25=31.7
   median=38.1 p75=46.0 p90=57.1 max=85.7) - ordinary resting sinus
   arrhythmia on this hardware routinely exceeds it, so the flag measured
   ON for 40-100% of the ROWS in every one of those 15 recordings (one
   file: 100% of ~320k rows) instead of behaving like the occasional
   "hint" the header comment above describes. 50%/35% instead: >50% covers
   only the top ~16% of that real distribution (still catches genuinely
   elevated pNN50, including anything AF-like), and every other borderline
   metric in this codebase already debounces this way - PT_BPM_SMOOTH,
   SQI_SMOOTH, rail_stuck's RAIL_STUCK_MS/RAIL_CLEAR_MS - IRREGULAR was the
   one flag still recomputed raw from a single window with no hysteresis
   at all, which is also why it almost never flickered once triggered (see
   HRV_PushRR): once above 30% it very rarely dropped back under it. */
#define HRV_IRREG_PNN50_ON   50.0f
#define HRV_IRREG_PNN50_OFF  35.0f

#define HRV_ECTOPIC_FRAC 0.80f
#define HRV_MISSED_FRAC  1.66f

typedef struct {
    /* --- Time domain --- */
    uint16_t  rr[HRV_WIN];    /* ring of accepted RR intervals, ms          */
    uint8_t   idx;
    uint8_t   n;              /* entries currently valid (saturates at WIN) */
    uint16_t  last_rr;        /* previous accepted RR (for the diffs)       */

    float32_t sdnn_ms;
    float32_t rmssd_ms;
    float32_t pnn50_pct;
    float32_t mean_rr_ms;
    uint8_t   valid;

    /* --- Beat history for the spectrum: (timestamp, interval) pairs ---
       Kept separately from the 64-entry statistics ring because the FFT needs
       128 s of history, not 64 beats. ~1.9 kB. */
    uint32_t  bt[HRVF_BEATS]; /* beat time, ms since boot                   */
    uint16_t  br[HRVF_BEATS]; /* RR at that beat, ms                        */
    uint16_t  b_idx;
    uint16_t  b_n;

    /* --- Frequency domain --- */
    float32_t lf_ms2;         /* absolute power, ms^2                       */
    float32_t hf_ms2;
    float32_t lf_hf;          /* ratio                                      */
    float32_t lf_nu, hf_nu;   /* normalised units: LF/(LF+HF) * 100         */
    uint8_t   f_valid;        /* 1 once a spectrum has been computed        */
    uint32_t  f_last_ms;

    /* --- Flags --- */
    uint8_t   flags;
} HRV_Handle;

/** @brief Reset the analyser. Call once at start-up. */
void HRV_Init(HRV_Handle *h);

/**
 * @brief  Feed one RR interval from a confirmed beat.
 * @param  rr_ms  interval; out-of-range values are dropped, not clamped
 * @param  bpm    current smoothed heart rate, for the brady/tachy flags
 * @param  t_ms   timestamp of the beat (the 1 kHz sample counter works)
 * @retval 1 if the interval was accepted and the metrics were refreshed
 * @note   Call from the MAIN LOOP, not the ISR.
 */
uint8_t HRV_PushRR(HRV_Handle *h, uint16_t rr_ms, float32_t bpm, uint32_t t_ms);

/**
 * @brief  Recompute the LF/HF spectrum if enough time and beats have passed.
 * @param  now_ms  HAL_GetTick()
 * @retval 1 if a new spectrum was produced this call, 0 otherwise
 * @note   Rate-limited internally to HRVF_PERIOD_MS, so it is cheap to call on
 *         every pass. MAIN LOOP ONLY.
 */
uint8_t HRV_UpdateSpectral(HRV_Handle *h, uint32_t now_ms);

/**
 * @brief  Clear the rolling SDNN/RMSSD/pNN50 window and the long beat
 *         history used for LF/HF - everything HRV_PushRR() accumulates -
 *         without touching the LEAD_OFF flag or the spectral rate-limit
 *         timer (see hrv.c for why those two are left alone).
 * @note   Call once when a lead-off condition CLEARS (electrodes just
 *         reconnected), not on every pass. A recording on 2026-07-18 showed
 *         why: after a gap between sessions the 64-beat window still held
 *         pre-gap beats, and SDNN opened at ~400 ms (steady state was
 *         40-70 ms) with HRV_FLAG_IRREGULAR staying latched for ~20 s while
 *         it flushed out on its own. This makes that flush immediate instead
 *         of waiting out a window's worth of fresh beats. MAIN LOOP ONLY.
 */
void HRV_ResetWindow(HRV_Handle *h);

/**
 * @brief  RR coefficient of variation (SDNN / mean), the SQI's third input.
 * @retval 0.0f when the statistics are not yet valid.
 */
static inline float32_t HRV_RRCoeffVar(const HRV_Handle *h)
{
    if (!h->valid || h->mean_rr_ms < 1.0f) return 0.0f;
    return h->sdnn_ms / h->mean_rr_ms;
}

/** @brief Force the lead-off bit (from the AD8232 LO+/LO- GPIOs).
    @note  Does NOT reset the rolling windows - call HRV_ResetWindow() once
    on the falling edge (off: 1 -> 0) if you want a clean start after a
    reconnect; see that function's comment for why. */
static inline void HRV_SetLeadOff(HRV_Handle *h, uint8_t off)
{
    if (off) h->flags |=  HRV_FLAG_LEAD_OFF;
    else     h->flags &= (uint8_t)~HRV_FLAG_LEAD_OFF;
}

/**
 * @brief  Highest-priority flag as a short label for the OLED header.
 * @return e.g. "LEAD OFF", "TACHY", "" when nothing is asserted.
 */
const char *HRV_FlagLabel(const HRV_Handle *h);

#endif /* HRV_H */
