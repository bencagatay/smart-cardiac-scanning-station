/**
 ******************************************************************************
 * @file    sqi.c
 * @brief   ECG signal-quality index. See sqi.h for the rationale.
 ******************************************************************************
 */
#include "sqi.h"
#include <string.h>

/* Smoothing on the composite score. Slow enough that a single ectopic beat
   does not blank the display, fast enough that pulling an electrode is
   reflected within a couple of seconds. */
#define SQI_SMOOTH      0.75f

/* Sub-score weights. SNR and bSQI agreement are the most trustworthy
   evidence; RR-CV is the least, because atrial fibrillation raises CV
   exactly as artefact does. Sums to 1.0. */
#define W_SNR           0.40f
#define W_SB            0.25f
#define W_CV            0.15f
#define W_BSQI          0.20f

/* Map a value onto 0..100 with a linear ramp between lo and hi. */
static uint8_t ramp(float32_t v, float32_t lo, float32_t hi)
{
    if (v <= lo) return 0u;
    if (v >= hi) return 100u;
    return (uint8_t)(100.0f * (v - lo) / (hi - lo));
}

/* Same, but inverted: small is good. */
static uint8_t ramp_inv(float32_t v, float32_t good, float32_t bad)
{
    if (v <= good) return 100u;
    if (v >= bad)  return 0u;
    return (uint8_t)(100.0f * (bad - v) / (bad - good));
}

void SQI_Init(SQI_Handle *s)
{
    memset(s, 0, sizeof(*s));
    s->freeze_below = SQI_FREEZE_BELOW;
    s->blank_below  = SQI_BLANK_BELOW;
    s->stale_ms     = SQI_STALE_MS;
}

uint8_t SQI_Update(SQI_Handle *s, float32_t spki, float32_t npki,
                   uint32_t n_beats, uint32_t n_sb,
                   float32_t rr_cv, uint8_t lead_off, float32_t bsqi_pct)
{
    if (lead_off)
    {
        s->score = 0u;
        s->s_snr = s->s_searchback = s->s_rrcv = s->s_bsqi = 0u;
        return 0u;
    }

    /* --- 1) SNR from the detector's own peak estimates. ------------------
       npki can legitimately approach zero on a pristine signal, which would
       make the ratio explode. Floor it rather than special-casing: a huge
       ratio saturates the ramp at 100 anyway. */
    const float32_t denom = (npki > 1e-6f) ? npki : 1e-6f;
    const float32_t snr   = spki / denom;
    s->s_snr = ramp(snr, 3.0f, 15.0f);

    /* --- 2) Search-back fraction over the beats since the last call. ------
       Measuring the DELTA, not the lifetime totals: a clean ten-minute
       recording would otherwise mask a bad ten seconds. */
    const uint32_t d_beats = n_beats - s->last_beats;
    const uint32_t d_sb    = n_sb    - s->last_sb;
    s->last_beats = n_beats;
    s->last_sb    = n_sb;

    if (d_beats > 0u)
    {
        const float32_t frac = (float32_t)d_sb / (float32_t)d_beats;
        s->s_searchback = ramp_inv(frac, 0.05f, 0.35f);
    }
    /* d_beats == 0: no new evidence, keep the previous sub-score. */

    /* --- 3) RR coefficient of variation. ---------------------------------
       Deliberately the weakest vote. See the AF caveat in sqi.h. */
    if (rr_cv > 0.0f) s->s_rrcv = ramp_inv(rr_cv, 0.08f, 0.35f);
    else              s->s_rrcv = 50u;      /* unknown: stay neutral */

    /* --- 4) bSQI: agreement with the second, independent detector. --------
       Caller passes a negative value while too few beats have accumulated
       to measure agreement this window; keep the previous sub-score rather
       than penalising a signal that simply hasn't produced enough beats
       yet (e.g. right after a lead reconnects). */
    if (bsqi_pct >= 0.0f)
    {
        float32_t v = bsqi_pct;
        if (v > 100.0f) v = 100.0f;
        if (v <   0.0f) v =   0.0f;
        s->s_bsqi = (uint8_t)v;
    }

    const float32_t composite = W_SNR  * (float32_t)s->s_snr
                              + W_SB   * (float32_t)s->s_searchback
                              + W_CV   * (float32_t)s->s_rrcv
                              + W_BSQI * (float32_t)s->s_bsqi;

    if (!s->seeded) { s->score = (uint8_t)composite; s->seeded = 1u; }
    else            { s->score = (uint8_t)(SQI_SMOOTH * (float32_t)s->score
                                         + (1.0f - SQI_SMOOTH) * composite); }

    return s->score;
}

float32_t SQI_GateBPM(SQI_Handle *s, float32_t bpm_live, uint32_t now_ms)
{
    if (s->score >= s->freeze_below && bpm_live > 1.0f)
    {
        s->bpm_held    = bpm_live;
        s->bpm_held_ms = now_ms;
        return bpm_live;
    }

    if (s->score < s->blank_below) return 0.0f;
    if (s->bpm_held < 1.0f)        return 0.0f;

    /* Held values expire. A number frozen eight seconds ago is not a
       measurement of anything the patient is currently doing. */
    if ((now_ms - s->bpm_held_ms) > s->stale_ms) return 0.0f;

    return s->bpm_held;
}

const char *SQI_Label(const SQI_Handle *s)
{
    if (s->score < s->blank_below)  return "NO SIG";
    if (s->score < s->freeze_below) return "NOISY";
    return "";
}
