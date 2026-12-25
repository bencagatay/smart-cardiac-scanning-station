/**
 ******************************************************************************
 * @file    hrv.c
 * @brief   Time-domain HRV, frequency-domain LF/HF, RR-based arrhythmia flags.
 *
 * Everything here runs in the main loop. Never in the ISR, never blocking.
 ******************************************************************************
 */
#include "hrv.h"
#include <string.h>

/* ==========================================================================
 * Time domain.
 * ======================================================================== */

void HRV_Init(HRV_Handle *h)
{
    memset(h, 0, sizeof(*h));
}

/* See hrv.h for when to call this (lead-off clearing) and why. Clears the
   rolling ring + long beat history, i.e. everything HRV_PushRR() accumulates,
   but leaves two things alone:
     - flags: never accumulated, recomputed fresh every HRV_PushRR() call (or
       set directly by HRV_SetLeadOff() for the LEAD_OFF bit), so there is
       nothing stale in it to clear.
     - f_last_ms: the 30 s spectral rate limiter. Leaving it means the first
       post-reconnect spectrum waits out whatever remains of the current
       window instead of racing to recompute on a handful of beats it
       hasn't even seen yet - HRVF_MIN_BEATS/HRVF_MIN_SPAN_MS already refuse
       to answer on too little data, this is just not fighting that gate. */
void HRV_ResetWindow(HRV_Handle *h)
{
    h->idx = 0u;
    h->n = 0u;
    h->last_rr = 0u;
    h->sdnn_ms = 0.0f;
    h->rmssd_ms = 0.0f;
    h->pnn50_pct = 0.0f;
    h->mean_rr_ms = 0.0f;
    h->valid = 0u;

    h->b_idx = 0u;
    h->b_n = 0u;

    h->lf_ms2 = 0.0f;
    h->hf_ms2 = 0.0f;
    h->lf_hf = 0.0f;
    h->lf_nu = 0.0f;
    h->hf_nu = 0.0f;
    h->f_valid = 0u;
}

/* Recompute SDNN / RMSSD / pNN50 over the whole window. One pass for the mean,
   one for the deviations and successive differences. HRV_WIN is 64, so this is
   ~130 float ops - executed at most once per beat (~1 Hz). */
static void hrv_recompute(HRV_Handle *h)
{
    if (h->n < HRV_MIN_N) { h->valid = 0u; return; }

    /* Walk the ring in chronological order: the oldest entry sits at idx when
       the window is full, at 0 while it is still filling. */
    const uint8_t start = (h->n == HRV_WIN) ? h->idx : 0u;

    float32_t sum = 0.0f;
    for (uint8_t k = 0u; k < h->n; ++k)
        sum += (float32_t)h->rr[(uint8_t)((start + k) % HRV_WIN)];

    const float32_t mean = sum / (float32_t)h->n;

    float32_t var_acc  = 0.0f;   /* sum of (rr - mean)^2       */
    float32_t diff_acc = 0.0f;   /* sum of (rr[i] - rr[i-1])^2 */
    uint32_t  nn50     = 0u;

    float32_t prev = 0.0f;
    for (uint8_t k = 0u; k < h->n; ++k)
    {
        const float32_t v = (float32_t)h->rr[(uint8_t)((start + k) % HRV_WIN)];

        const float32_t dev = v - mean;
        var_acc += dev * dev;

        if (k > 0u)
        {
            const float32_t d  = v - prev;
            const float32_t ad = (d < 0.0f) ? -d : d;
            diff_acc += d * d;
            if (ad > (float32_t)HRV_NN50_MS) nn50++;
        }
        prev = v;
    }

    float32_t sdnn, rmssd;
    arm_sqrt_f32(var_acc  / (float32_t)h->n,        &sdnn);
    arm_sqrt_f32(diff_acc / (float32_t)(h->n - 1u), &rmssd);

    h->mean_rr_ms = mean;
    h->sdnn_ms    = sdnn;
    h->rmssd_ms   = rmssd;
    h->pnn50_pct  = 100.0f * (float32_t)nn50 / (float32_t)(h->n - 1u);
    h->valid      = 1u;
}

uint8_t HRV_PushRR(HRV_Handle *h, uint16_t rr_ms, float32_t bpm, uint32_t t_ms)
{
    /* Preserve the lead-off bit; everything else is recomputed per beat. */
    const uint8_t lead_off = (uint8_t)(h->flags & HRV_FLAG_LEAD_OFF);

    /* Snapshot IRREGULAR's previous state too, for the hysteresis check
       below - same "read the old flags before this call rebuilds them"
       trick lead_off already uses one line up. */
    const uint8_t was_irregular = (uint8_t)(h->flags & HRV_FLAG_IRREGULAR);

    /* A "beat" confirmed while the electrodes are off (or the rail-pinned
       detector caught a saturated input, see app.c) is Pan-Tompkins finding
       structure in noise, not a real R-peak. Accepting it here would poison
       rr[]/bt[]/br[] for the entire duration of the disconnect - not just
       until the next reconnect, when HRV_ResetWindow() cleans up after the
       fact. Refuse it at the door instead of relying on that cleanup alone. */
    if (lead_off) return 0u;

    uint8_t flags = lead_off;

    if (rr_ms < HRV_RR_MIN_MS || rr_ms > HRV_RR_MAX_MS)
    {
        /* An impossible interval usually means a missed or double-counted
           beat. Flag it, but keep it out of the statistics AND out of the
           tachogram - one bad interval smears the whole spectrum. */
        h->flags = (uint8_t)(flags | HRV_FLAG_MISSED);
        return 0u;
    }

    /* --- Beat-shape heuristics, relative to the current local mean --------
       Evaluated BEFORE the new interval enters the window, so a single wild
       beat cannot move the very mean it is being compared against. */
    if (h->valid && h->mean_rr_ms > 1.0f)
    {
        const float32_t r = (float32_t)rr_ms / h->mean_rr_ms;
        if (r < HRV_ECTOPIC_FRAC) flags |= HRV_FLAG_ECTOPIC;
        if (r > HRV_MISSED_FRAC)  flags |= HRV_FLAG_MISSED;
    }

    /* --- Insert into the statistics ring --- */
    h->rr[h->idx] = rr_ms;
    if (++h->idx >= HRV_WIN) h->idx = 0u;
    if (h->n < HRV_WIN) h->n++;
    h->last_rr = rr_ms;

    /* --- Insert into the long beat history used by the spectrum --- */
    h->bt[h->b_idx] = t_ms;
    h->br[h->b_idx] = rr_ms;
    if (++h->b_idx >= HRVF_BEATS) h->b_idx = 0u;
    if (h->b_n < HRVF_BEATS) h->b_n++;

    hrv_recompute(h);

    /* --- Rate flags. Use the smoothed BPM: a single ectopic beat should not
           announce "TACHY" and then vanish on the next screen refresh. --- */
    if (bpm > 1.0f)
    {
        if (bpm < HRV_BRADY_BPM) flags |= HRV_FLAG_BRADY;
        if (bpm > HRV_TACHY_BPM) flags |= HRV_FLAG_TACHY;
    }

    /* --- Irregularly irregular rhythm. A very high pNN50 over a full window
           is the classic RR signature people reach for when screening for AF.
           It is a HINT ONLY: ectopy, artefact and sinus arrhythmia all fire
           this too, and no morphology is examined here.

           Hysteresis (see HRV_IRREG_PNN50_ON/_OFF in hrv.h for the real-data
           rationale): only ASSERT above the high threshold; once asserted,
           only CLEAR below the low one. Without this a pNN50 hovering near
           one fixed threshold would flap the flag on/off every beat. --- */
    if (h->valid && h->n >= (HRV_WIN / 2u))
    {
        const float32_t on_thr = was_irregular ? HRV_IRREG_PNN50_OFF : HRV_IRREG_PNN50_ON;
        if (h->pnn50_pct > on_thr) flags |= HRV_FLAG_IRREGULAR;
    }

    h->flags = flags;
    return 1u;
}

const char *HRV_FlagLabel(const HRV_Handle *h)
{
    /* Ordered by how much the operator needs to know about it right now. */
    if (h->flags & HRV_FLAG_LEAD_OFF)  return "LEAD OFF";
    if (h->flags & HRV_FLAG_TACHY)     return "TACHY";
    if (h->flags & HRV_FLAG_BRADY)     return "BRADY";
    if (h->flags & HRV_FLAG_IRREGULAR) return "IRREG";
    if (h->flags & HRV_FLAG_MISSED)    return "MISS";
    if (h->flags & HRV_FLAG_ECTOPIC)   return "PVC?";
    return "";
}

/* ==========================================================================
 * Frequency domain.
 *
 * The tachogram - RR plotted against beat time - is unevenly sampled by
 * construction: each sample IS an interval, so the sampling instants move with
 * the heart rate. An FFT needs an even grid, so the standard treatment is to
 * interpolate onto one (Task Force 1996 recommends 2-4 Hz; we use 4 Hz).
 *
 * Scratch buffers are file-static, not stack: 4 kB of automatic storage inside
 * a main-loop function is a good way to discover where your stack really ends.
 * There is exactly one HRV_Handle in the system, so sharing them is safe.
 * ======================================================================== */

static float32_t f_grid[HRVF_FFT_N];   /* interpolated + windowed tachogram */
static float32_t f_out[HRVF_FFT_N];    /* packed rfft output                */

static arm_rfft_fast_instance_f32 f_rfft;
static uint8_t f_rfft_ready = 0u;

/**
 * Resample the beat history onto an even 4 Hz grid ending at the last beat.
 *
 * Both arrays are walked forward exactly once, so this is O(N) rather than a
 * binary search per grid point. Returns 0 if the history is too short or does
 * not span enough wall-clock time.
 */
static uint8_t tachogram_resample(const HRV_Handle *h)
{
    if (h->b_n < HRVF_MIN_BEATS) return 0u;

    const uint16_t start = (h->b_n == HRVF_BEATS) ? h->b_idx : 0u;
    const uint16_t last  = (uint16_t)((start + h->b_n - 1u) % HRVF_BEATS);

    const uint32_t t_end = h->bt[last];
    const uint32_t t_beg = h->bt[start];

    /* Not enough wall-clock coverage: a 0.04 Hz band edge cannot be resolved
       from a window that does not contain a few of its cycles. Refusing to
       answer is the correct behaviour; returning a number would be worse. */
    if ((t_end - t_beg) < HRVF_MIN_SPAN_MS) return 0u;

    /* Grid covers the most recent HRVF_SPAN_MS, ending at the last beat.
       t_end can be as low as HRVF_MIN_SPAN_MS (100 s) the first time this
       succeeds, which is LESS than HRVF_SPAN_MS (128 s) - a plain subtraction
       would underflow (uint32_t wraps to ~4.29e9) and hand the resample loop
       a grid start far outside the beat history, silently flattening the
       whole tachogram to the last beat's RR. Clamp to 0 instead: the "before
       the first beat" branch below already fills that region with the first
       beat's RR, which is the correct fallback for a not-yet-full window. */
    const uint32_t  g0    = (t_end >= HRVF_SPAN_MS) ? (t_end - HRVF_SPAN_MS) : 0u;
    const float32_t dt_ms = 1000.0f / HRVF_FS_HZ;   /* 250 ms per grid point */

    uint16_t j = 0u;    /* index into the beat history, walked forward once */

    for (uint32_t i = 0u; i < HRVF_FFT_N; ++i)
    {
        const float32_t tg = (float32_t)g0 + (float32_t)i * dt_ms;

        /* Advance j while the NEXT beat is still at or before tg. */
        while (j + 1u < h->b_n)
        {
            const uint16_t k1 = (uint16_t)((start + j + 1u) % HRVF_BEATS);
            if ((float32_t)h->bt[k1] > tg) break;
            j++;
        }

        const uint16_t ka = (uint16_t)((start + j) % HRVF_BEATS);
        const float32_t ta = (float32_t)h->bt[ka];
        const float32_t ra = (float32_t)h->br[ka];

        if (j + 1u >= h->b_n) { f_grid[i] = ra; continue; }   /* past the end */

        const uint16_t kb = (uint16_t)((start + j + 1u) % HRVF_BEATS);
        const float32_t tb = (float32_t)h->bt[kb];
        const float32_t rb = (float32_t)h->br[kb];

        if (tg <= ta)      { f_grid[i] = ra; }   /* before the first beat */
        else if (tb <= ta) { f_grid[i] = ra; }   /* degenerate, no divide */
        else
        {
            const float32_t frac = (tg - ta) / (tb - ta);
            f_grid[i] = ra + frac * (rb - ra);   /* linear interpolation */
        }
    }

    return 1u;
}

uint8_t HRV_UpdateSpectral(HRV_Handle *h, uint32_t now_ms)
{
    /* Rate-limit. Cheap to call from every main-loop pass. */
    if (h->f_valid && (now_ms - h->f_last_ms) < HRVF_PERIOD_MS) return 0u;
    if (!h->f_valid && h->b_n < HRVF_MIN_BEATS) return 0u;

    if (!tachogram_resample(h)) return 0u;

    if (!f_rfft_ready)
    {
        if (arm_rfft_fast_init_f32(&f_rfft, HRVF_FFT_N) != ARM_MATH_SUCCESS)
            return 0u;   /* CMSIS-DSP built without the 512-point FFT tables */
        f_rfft_ready = 1u;
    }

    /* --- Detrend. Removing the mean kills the DC bin and, more importantly,
       stops spectral leakage from a huge DC term swamping the 0.04 Hz edge.
       A linear detrend would be better still if the subject's rate is drifting;
       mean removal is the Task Force minimum. --- */
    float32_t mean = 0.0f;
    arm_mean_f32(f_grid, HRVF_FFT_N, &mean);
    for (uint32_t i = 0u; i < HRVF_FFT_N; ++i) f_grid[i] -= mean;

    /* --- Hann window. Rectangular windowing smears the strong HF respiratory
       peak straight across the LF band, which would make LF/HF meaningless.
       Accumulate S2 = sum(w^2) for the PSD normalisation while we are here. */
    float32_t s2 = 0.0f;
    for (uint32_t i = 0u; i < HRVF_FFT_N; ++i)
    {
        const float32_t w = 0.5f * (1.0f - arm_cos_f32(
            2.0f * PI * (float32_t)i / (float32_t)(HRVF_FFT_N - 1u)));
        f_grid[i] *= w;
        s2 += w * w;
    }

    arm_rfft_fast_f32(&f_rfft, f_grid, f_out, 0);

    /* --- Integrate the bands.
       arm_rfft_fast_f32 packs its output as:
         f_out[0]      = Re X[0]        (DC)
         f_out[1]      = Re X[N/2]      (Nyquist)
         f_out[2k], f_out[2k+1] = Re/Im X[k], for k = 1 .. N/2-1

       Both our bands start above DC (0.04 Hz is bin 5.12 at df = 4/512), so
       the packed bins 0 and 1 are never touched.

       One-sided PSD:  P[k] = 2 * |X[k]|^2 / (fs * S2)   [ms^2 / Hz]
       Band power   :  sum(P[k]) * df,  df = fs / N. */
    const float32_t df    = HRVF_FS_HZ / (float32_t)HRVF_FFT_N;
    const float32_t scale = 2.0f / (HRVF_FS_HZ * s2);

    float32_t lf = 0.0f, hf = 0.0f;

    for (uint32_t k = 1u; k < (HRVF_FFT_N / 2u); ++k)
    {
        const float32_t f  = (float32_t)k * df;
        if (f >= HRVF_HF_HI) break;                 /* nothing above 0.40 Hz */
        if (f <  HRVF_LF_LO) continue;              /* VLF: not reported     */

        const float32_t re = f_out[2u * k];
        const float32_t im = f_out[2u * k + 1u];
        const float32_t p  = (re * re + im * im) * scale * df;

        if (f < HRVF_LF_HI) lf += p;
        else                hf += p;
    }

    h->lf_ms2 = lf;
    h->hf_ms2 = hf;

    /* Guard the ratio: a perfectly paced heart has essentially zero HF. */
    h->lf_hf = (hf > 1e-6f) ? (lf / hf) : 0.0f;

    const float32_t tot = lf + hf;
    if (tot > 1e-6f)
    {
        h->lf_nu = 100.0f * lf / tot;
        h->hf_nu = 100.0f * hf / tot;
    }
    else
    {
        h->lf_nu = h->hf_nu = 0.0f;
    }

    h->f_valid  = 1u;
    h->f_last_ms = now_ms;
    return 1u;
}
