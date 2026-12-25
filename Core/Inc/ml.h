/**
 ******************************************************************************
 * @file    ml.h
 * @brief   Segment-level ECG anomaly score via an on-device CNN (X-CUBE-AI),
 *          the same "independent witness" role bqrs.h plays for QRS timing.
 *
 * WHY A THIRD, SEPARATE SIGNAL
 * ------------------------------
 * HRV's flags (hrv.h) are RR-interval statistics; SQI (sqi.h) is signal
 * trust. Neither looks at beat MORPHOLOGY - that's what this model does,
 * trained offline on MIT-BIH and adapted to this hardware's own noise
 * profile (see host_tool/ml/). Like bSQI, this is a hint that gets combined
 * with the others only at the display/alarm layer, never something that
 * overrides Pan-Tompkins' beat detection.
 *
 * v1 IS TELEMETRY ONLY - see ML_Handle.flag's comment. It is not wired into
 * alarm_label() yet: real-world false-positive/negative behaviour needs to
 * be characterised from recordings first, the same way bSQI itself started
 * as an internal sqi.c sub-score before being trusted to gate BPM display.
 *
 * INPUT IS THE SAME r.ecg_f BQRS_Step SEES, JUST DECIMATED
 * -----------------------------------------------------------
 * ML_Step is fed r.ecg_f (ECGF_Step()'s HP+notch output, see ecg_filter.h) -
 * already mains-notched, exactly like bqrs.h expects, so no separate
 * filtering assumption to keep in sync with the two QRS detectors. It is
 * decimated 10:1 by a boxcar average (same running-sum-ring trick as
 * pan_tompkins.c's MWI / bqrs.c's energy window) down to the 100 Hz, 5 s
 * window the model was trained on - see host_tool/ml/common.py's
 * own_recording_decimate(), which this MUST match sample-for-sample, or the
 * Stage 6 offline dry-run validates the wrong preprocessing.
 ******************************************************************************
 */
#ifndef ML_H
#define ML_H

#include <stdint.h>
#include "arm_math.h"

#define ML_DECIMATE      10u    /* 1 kHz -> 100 Hz, matches the training pipeline */
#define ML_WIN_LEN       500u   /* 5 s @ 100 Hz, matches host_tool/ml/common.py   */
#define ML_PERIOD_MS_DEFAULT  3000u  /* inference cadence; re-check against X-CUBE-AI's
                                        measured cycle count (Stage 4 "Validate on
                                        target") before trusting this default        */
#define ML_MIN_SQI_DEFAULT   40u     /* don't run/trust inference below this SQI score,
                                        same philosophy as SQI_FREEZE_BELOW           */

typedef struct {
    int16_t   ring[ML_WIN_LEN];  /* decimated 100 Hz samples, oldest-first       */
    uint32_t  ring_head;
    uint8_t   filled;            /* 1 once ML_WIN_LEN samples have been written  */

    int32_t   accum;             /* boxcar accumulator over ML_DECIMATE samples  */
    uint8_t   accum_n;

    uint32_t  last_run_ms;
    uint8_t   have_result;
    float32_t p_abnormal;        /* 0..1, last inference's sigmoid output        */
    uint8_t   flag;              /* Schmitt-triggered on p_abnormal, see ml.c    */
    uint32_t  infer_us;          /* last measured inference wall time, telemetry */

    /* Runtime-tunable via the UART "SET ML" command (cmd_apply() in app.c) -
       ML_Init seeds these from the _DEFAULT macros above, same pattern as
       SQI_Handle's freeze_below/blank_below. */
    uint32_t  period_ms;
    uint8_t   min_sqi;
} ML_Handle;

void ML_Init(ML_Handle *m);

/** @brief Override cadence/trust gate at runtime (UART "SET ML" command). */
static inline void ML_SetConfig(ML_Handle *m, uint32_t period_ms, uint8_t min_sqi)
{
    if (period_ms > 0u) m->period_ms = period_ms;
    m->min_sqi = min_sqi;
}

/**
 * @brief  Feed one sample (r.ecg_f). O(1): one add/subtract into the boxcar
 *         accumulator, and - once per ML_DECIMATE samples - one write into
 *         the ring. MAIN LOOP ONLY, never the ADC ISR.
 */
void ML_Step(ML_Handle *m, int16_t ecg_f);

/**
 * @brief  Should ML_Infer() run this pass? Gates on: a full window buffered,
 *         period_ms has elapsed since the last run, and sqi_score good enough
 *         to trust - mirrors SQI_GateBPM's "don't trust a bad signal" rule.
 */
uint8_t ML_ShouldRun(const ML_Handle *m, uint32_t now_ms, uint8_t sqi_score);

/**
 * @brief  Run one inference over the current window. Call only when
 *         ML_ShouldRun() said yes. Updates p_abnormal/flag/infer_us AND
 *         last_run_ms (stamped here, not by the caller, specifically so
 *         forgetting it can't silently turn this into a run-every-pass call -
 *         ML_ShouldRun()'s gate depends on it).
 * @note   Costs single-digit milliseconds (X-CUBE-AI "Validate on target"
 *         gives the real number) - fine once per period_ms, NOT once per
 *         pass. See ml.c for the X-CUBE-AI network call this wraps.
 */
void ML_Infer(ML_Handle *m, uint32_t now_ms);

#endif /* ML_H */
