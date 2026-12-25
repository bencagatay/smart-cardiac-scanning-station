/**
 ******************************************************************************
 * @file    ecg_filter.h
 * @brief   Baseline-wander and mains-hum removal for the DISPLAY and STREAM
 *          path (the OLED trace and the CSV `ecg_filt` column).
 *
 * Why this exists
 * ---------------
 * Pan-Tompkins already band-passes 5-15 Hz internally, so QRS DETECTION never
 * saw baseline wander or mains hum. But the trace we plot on the OLED and
 * stream over UART is the RAW ADC signal, which on an AD8232 drifts by
 * hundreds of LSB with respiration and electrode-skin impedance, and - on
 * this hardware, with a laptop on charger - can carry a 50 Hz mains tone
 * large enough to matter (see the NOTCH section below for the measurement
 * that justified adding it). On a 48-pixel plot band, baseline drift walks
 * the trace off-screen within seconds; mains hum draws a visible 20 ms-period
 * ripple on top of every beat.
 *
 * STAGE 1 - baseline wander: a first-order DC blocker (a one-pole/one-zero
 * high-pass):
 *
 *     y[n] = x[n] - x[n-1] + a * y[n-1]
 *
 * with cutoff  fc ~= (1 - a) * fs / (2*pi).  At a = 0.997 and fs = 1 kHz that
 * is ~0.48 Hz: below the slowest respiration component, well under the ~0.7 Hz
 * fundamental of a 40 bpm heart, and comfortably inside the 0.05-0.5 Hz range
 * that AHA diagnostic-ECG guidance allows for a high-pass corner.
 *
 * STAGE 2 - 50 Hz mains hum: added after diagnosing bqrs.h's detector on
 * real recordings (host_tool/recordings) - three of four on-device sessions
 * with this exact hardware carried a 50 Hz tone at 2.5x-4.1x the power of
 * the QRS band (5-15 Hz) itself, almost certainly a USB ground loop through
 * the laptop charger. bqrs.h now notches its OWN internal copy of this
 * signal before detecting on it (it must - see that file's TUNING HISTORY
 * for what happened when it didn't), but that only cleaned up bqrs's
 * decision, not what a person actually looks at on the OLED or in the CSV.
 * Same notch design (2nd-order IIR, cascaded twice), reimplemented here
 * rather than shared with bqrs.h - this file and bqrs.h serve different
 * purposes (display cleanup vs. an independent detection witness) and
 * bqrs.h's independence rule is about not sharing QRS-detection logic with
 * pan_tompkins.c, not about never applying the same well-known fix for a
 * known non-cardiac artefact in two places.
 *
 * Runs in the ADC ISR (process_half() in app.c), same as stage 1: two more
 * small biquad stages is a few hundred nanoseconds added to a pipeline whose
 * documented budget is "well under 30 us for an 8-sample block" - see the
 * timing-budget note at the bottom of app.c.
 ******************************************************************************
 */
#ifndef ECG_FILTER_H
#define ECG_FILTER_H

#include <stdint.h>
#include "arm_math.h"

/* Pole position. 0.997 @ 1 kHz -> ~0.48 Hz corner. Raise toward 1.0 for a
   gentler (lower) corner; lower it for more aggressive drift rejection. */
#define ECGF_HPF_POLE   0.997f

/* --- 50 Hz mains notch, cascaded twice - see bqrs.h for the identical
   design and the measurement that picked Q=20 / two stages. Regenerate with
   scipy.signal.iirnotch(50.0, Q=20.0, fs=1000.0). --- */
#define ECGF_NOTCH50_B0   0.9922071f
#define ECGF_NOTCH50_B1  -1.8872900f
#define ECGF_NOTCH50_B2   0.9922071f
#define ECGF_NOTCH50_A1  -1.8872900f
#define ECGF_NOTCH50_A2   0.9844141f
#define ECGF_NOTCH50_STAGES  2u

typedef struct {
    float32_t x1, x2;   /* x[n-1], x[n-2] */
    float32_t y1, y2;   /* y[n-1], y[n-2] */
} ECGF_NotchStage;

static inline float32_t ecgf_notch50_step(ECGF_NotchStage *s, float32_t x)
{
    const float32_t y = ECGF_NOTCH50_B0 * x  + ECGF_NOTCH50_B1 * s->x1 + ECGF_NOTCH50_B2 * s->x2
                       - ECGF_NOTCH50_A1 * s->y1 - ECGF_NOTCH50_A2 * s->y2;
    s->x2 = s->x1; s->x1 = x;
    s->y2 = s->y1; s->y1 = y;
    return y;
}

typedef struct {
    float32_t x1;      /* x[n-1], stage-1 DC blocker */
    float32_t y1;      /* y[n-1], stage-1 DC blocker */
    uint8_t   seeded;  /* 1 once the first sample has primed x1             */
    ECGF_NotchStage notch[ECGF_NOTCH50_STAGES]; /* stage-2 mains notch, cascaded */
} ECGF_Handle;

/** @brief Reset the filter state. Call once at start-up. */
static inline void ECGF_Init(ECGF_Handle *h)
{
    h->x1 = 0.0f;
    h->y1 = 0.0f;
    h->seeded = 0u;
    for (uint32_t i = 0u; i < ECGF_NOTCH50_STAGES; ++i)
    {
        h->notch[i].x1 = h->notch[i].x2 = 0.0f;
        h->notch[i].y1 = h->notch[i].y2 = 0.0f;
    }
}

/**
 * @brief  Remove the DC / baseline-wander component AND 50 Hz mains hum from
 *         one sample.
 * @param  x  raw ADC counts as float
 * @return zero-mean, drift-free, notch-filtered ECG in the same units
 * @note   The first sample primes x1 so the DC blocker does not emit a huge
 *         step transient equal to the electrode offset.
 */
static inline float32_t ECGF_Step(ECGF_Handle *h, float32_t x)
{
    if (!h->seeded) { h->x1 = x; h->seeded = 1u; }

    const float32_t y = x - h->x1 + ECGF_HPF_POLE * h->y1;
    h->x1 = x;
    h->y1 = y;

    float32_t yn = y;
    for (uint32_t i = 0u; i < ECGF_NOTCH50_STAGES; ++i)
        yn = ecgf_notch50_step(&h->notch[i], yn);

    return yn;
}

/**
 * @brief  Map a zero-mean filtered sample onto the 0..4095 range the OLED
 *         plotter expects, with soft clamping.
 * @param  y     filtered sample (zero-mean, ADC counts)
 * @param  gain  vertical zoom; 1.0f keeps the original amplitude
 */
static inline uint16_t ECGF_ToPlot(float32_t y, float32_t gain)
{
    float32_t v = 2048.0f + gain * y;
    if (v < 0.0f)    v = 0.0f;
    if (v > 4095.0f) v = 4095.0f;
    return (uint16_t)v;
}

#endif /* ECG_FILTER_H */
