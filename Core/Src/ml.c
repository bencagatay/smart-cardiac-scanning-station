/**
 ******************************************************************************
 * @file    ml.c
 * @brief   ML.h's implementation - ring/decimation/gating only. The actual
 *          X-CUBE-AI network call lives behind ml_network.h so this file
 *          never depends on generated symbol names.
 ******************************************************************************
 */
#include <string.h>
#include <math.h>
#include "ml.h"
#include "ml_network.h"
#include "stm32f4xx_hal.h"   /* SystemCoreClock, DWT/CoreDebug via core_cm4.h */

void ML_Init(ML_Handle *m)
{
    memset(m, 0, sizeof(*m));
    m->period_ms = ML_PERIOD_MS_DEFAULT;
    m->min_sqi   = ML_MIN_SQI_DEFAULT;

    /* One-time DWT cycle-counter enable, for a real microsecond measurement
       of ML_Infer() below - HAL_GetTick()'s 1 ms resolution can't resolve a
       single-digit-millisecond inference, and that number is exactly what
       Stage 6 needs to confirm against X-CUBE-AI's "Validate on target". */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    (void)ML_NetworkInit();
}

void ML_Step(ML_Handle *m, int16_t ecg_f)
{
    m->accum += (int32_t)ecg_f;
    if (++m->accum_n >= ML_DECIMATE)
    {
        /* Round-half-away-from-zero, not truncation, so this stays close to
           host_tool/ml/common.py's own_recording_decimate() (a float mean) -
           plain integer division would bias every sample toward zero. */
        const int32_t half = (int32_t)ML_DECIMATE / 2;
        const int16_t decimated = (int16_t)((m->accum >= 0)
            ?  (m->accum + half) / (int32_t)ML_DECIMATE
            : -((-m->accum + half) / (int32_t)ML_DECIMATE));
        m->accum   = 0;
        m->accum_n = 0u;

        m->ring[m->ring_head] = decimated;
        if (++m->ring_head >= ML_WIN_LEN)
        {
            m->ring_head = 0u;
            m->filled    = 1u;
        }
    }
}

uint8_t ML_ShouldRun(const ML_Handle *m, uint32_t now_ms, uint8_t sqi_score)
{
    return (uint8_t)(m->filled
        && (now_ms - m->last_run_ms) >= m->period_ms
        && sqi_score >= m->min_sqi);
}

void ML_Infer(ML_Handle *m, uint32_t now_ms)
{
    m->last_run_ms = now_ms;   /* stamped unconditionally: a failed/stubbed
                                   network call must still respect the
                                   cadence gate, not retry every pass */

    /* Unwrap the ring into chronological order and z-score it - MUST match
       host_tool/ml/common.py's zscore_window() exactly. The model was
       trained on per-window-normalized input specifically so this
       hardware's gain/baseline offset from MIT-BIH's clinical leads is
       invisible to it. */
    float32_t w[ML_WIN_LEN];
    float32_t mean = 0.0f;
    for (uint32_t i = 0u; i < ML_WIN_LEN; ++i)
    {
        const uint32_t idx = (m->ring_head + i) % ML_WIN_LEN;
        w[i] = (float32_t)m->ring[idx];
        mean += w[i];
    }
    mean *= (1.0f / (float32_t)ML_WIN_LEN);

    float32_t var = 0.0f;
    for (uint32_t i = 0u; i < ML_WIN_LEN; ++i)
    {
        w[i] -= mean;
        var  += w[i] * w[i];
    }
    var *= (1.0f / (float32_t)ML_WIN_LEN);
    const float32_t inv_sd = (var > 1e-6f) ? (1.0f / sqrtf(var)) : 1.0f;
    for (uint32_t i = 0u; i < ML_WIN_LEN; ++i) w[i] *= inv_sd;

    const uint32_t t0 = DWT->CYCCNT;
    float32_t p = 0.0f;
    const uint8_t rc = ML_NetworkInfer(w, &p);
    const uint32_t cycles = DWT->CYCCNT - t0;   /* wraps safely (unsigned) at ~4.3G cycles */

    if (rc != 0u) return;   /* network not wired up yet / errored: keep the previous result */

    m->infer_us    = cycles / (SystemCoreClock / 1000000u);
    m->p_abnormal  = p;
    m->have_result = 1u;

    /* Schmitt trigger so a score sitting right at one threshold doesn't
       chatter - same pattern as HRV_FLAG_IRREGULAR's hysteresis (hrv.c). */
    if (m->flag) { if (p < 0.35f) m->flag = 0u; }
    else         { if (p >= 0.60f) m->flag = 1u; }
}
