/**
 ******************************************************************************
 * @file    pan_tompkins.h
 * @brief   Real-time, block-based Pan-Tompkins QRS detector for STM32F411RE.
 *
 * Pipeline (all f32, ARM CMSIS-DSP where it is provably correct):
 *
 *   raw ECG -> Band-pass (5-15 Hz, biquad cascade)  [arm_biquad_cascade_df1_f32]
 *           -> 5-point Derivative                   [scalar, see note below]
 *           -> Squaring                             [arm_mult_f32]
 *           -> Moving-Window Integration (150 ms)   [O(1) running sum]
 *           -> Dual adaptive threshold + search-back + T-wave discrimination
 *
 * Why the derivative is NOT an arm_fir_f32 call
 * ---------------------------------------------
 * CMSIS-DSP stores FIR coefficients in TIME-REVERSED order. The Pan-Tompkins
 * derivative kernel {2, 1, 0, -1, -2}/8 is anti-symmetric, so getting that
 * order wrong silently inverts the slope and quietly wrecks T-wave
 * discrimination. Five multiply-accumulates per sample is 5 kFLOP/s at 1 kHz,
 * far below anything this MCU notices. Correctness wins over vanity SIMD.
 * Squaring IS vectorised: arm_mult_f32 handles the whole block in one call.
 *
 * Design goals:
 *   - No dynamic allocation, no blocking calls. Safe from an ISR/DMA callback.
 *   - Fixed cost per block: no data-dependent loops, no search over history.
 *   - All filter/integrator/threshold state is preserved across blocks.
 ******************************************************************************
 */
#ifndef PAN_TOMPKINS_H
#define PAN_TOMPKINS_H

#include <stdint.h>
#include "arm_math.h"   /* CMSIS-DSP */

/* ---- Fixed configuration (tied to the 1 kHz TIM2 trigger) ---- */
#define PT_FS_HZ          1000.0f   /* ADC sampling frequency (Hz)            */
#define PT_BLOCK_SIZE     8u        /* Samples processed per call (8 ms)      */
#define PT_MWI_WIN        150u      /* Integration window = 150 ms @ 1 kHz    */
#define PT_REFRACTORY     200u      /* 200 ms physiological blanking (samp)   */
#define PT_BP_STAGES      2u        /* Butterworth band-pass biquad stages    */
#define PT_WARMUP         1500u     /* 1.5 s learning phase (no detection)    */

/* ---- Search-back / T-wave parameters (Pan & Tompkins 1985, sec. III) ---- */
#define PT_SLOPE_WIN      30u       /* 30 ms window for the QRS slope measure */
#define PT_RR_HIST        8u        /* RR averaging depth (both averages)     */
#define PT_TWAVE_RR_MS    360u      /* RR below this -> possible T-wave        */
#define PT_TWAVE_SLOPE    0.5f      /* T-wave if slope < 50% of last QRS slope */
#define PT_RR_LOW_FRAC    0.92f     /* "regular" RR lower bound                */
#define PT_RR_HIGH_FRAC   1.16f     /* "regular" RR upper bound                */
#define PT_RR_MISS_FRAC   1.66f     /* beyond this -> run search-back           */
#define PT_RR_MISS_CAP    1800u     /* hard search-back ceiling (samples)       */

/**
 * @brief  Per-sample result produced by the detector.
 */
typedef struct {
    float32_t bandpassed;   /* Band-pass filtered ECG (for the GUI overlay)  */
    float32_t mwi;          /* Integrated energy (invaluable when tuning)    */
    uint16_t  rr_ms;        /* RR interval in ms, valid only when r_peak = 1 */
    uint8_t   r_peak;       /* 1 = R-peak detected on THIS sample, else 0    */
    uint8_t   searchback;   /* 1 = this beat was recovered by search-back    */
    uint16_t  peak_age;     /* search-back only: the true peak was this many
                                samples BEFORE this one (0 for a normal beat).
                                r_peak is still raised on the current sample -
                                streaming a beat late beats never streaming it
                                - but a caller building a beat-TIME series
                                (the HRV tachogram) should subtract this from
                                the sample's own timestamp, not use it as-is. */
} PT_SampleResult;

/**
 * @brief  Full detector state. Allocate once, statically.
 */
typedef struct {
    /* --- Stage 1: band-pass (Direct-Form 1 biquad cascade) --- */
    arm_biquad_casd_df1_inst_f32 bp;
    float32_t bp_state[4u * PT_BP_STAGES];  /* CMSIS df1 needs 4 words/stage */

    /* --- Stage 2: 5-point derivative history (x[n-1..n-4]) --- */
    float32_t deriv_hist[4];

    /* --- Slope tracker: max |d| over the last PT_SLOPE_WIN samples --- */
    float32_t slope_win[PT_SLOPE_WIN];
    uint32_t  slope_idx;

    /* --- Stage 4: moving-window integration (running sum ring) --- */
    float32_t mwi_ring[PT_MWI_WIN];
    uint32_t  mwi_idx;
    float32_t mwi_sum;

    /* --- Stage 5: adaptive threshold + peak logic --- */
    float32_t spki;             /* running estimate of signal peak           */
    float32_t npki;             /* running estimate of noise peak            */
    float32_t prev_mwi;         /* last MWI value (slope tracking)           */
    uint8_t   ascending;        /* 1 while the MWI slope is positive         */
    uint32_t  samples_since_r;  /* refractory / RR-interval counter          */

    /* --- Search-back: best sub-threshold candidate since the last R --- */
    float32_t sb_peak;          /* its MWI amplitude (0 = none held)         */
    uint32_t  sb_age;           /* samples_since_r when it occurred          */
    float32_t sb_slope;         /* QRS slope measured at that instant        */

    /* --- T-wave discrimination --- */
    float32_t last_r_slope;     /* slope of the most recent confirmed QRS    */

    /* --- RR averages (Pan-Tompkins RR AVERAGE ONE / TWO) --- */
    uint32_t  rr1[PT_RR_HIST];  /* last 8 RRs, whatever they were            */
    uint32_t  rr2[PT_RR_HIST];  /* last 8 RRs that fell inside the reg. band */
    uint8_t   rr1_idx, rr1_n;
    uint8_t   rr2_idx, rr2_n;
    uint32_t  rr_avg1;          /* samples; 0 until seeded                   */
    uint32_t  rr_avg2;          /* samples; 0 until seeded                   */

    /* --- Learning phase: seed the thresholds before detecting --- */
    uint32_t  warmup;           /* samples left in the no-detect phase       */
    float32_t warm_max;         /* peak MWI seen during warm-up              */

    /* --- Output --- */
    float32_t bpm;              /* smoothed heart rate                       */
    uint32_t  last_rr;          /* most recent accepted RR (samples == ms)   */
    uint32_t  n_beats;          /* total confirmed beats                     */
    uint32_t  n_searchback;     /* beats recovered by search-back            */
} PT_Handle;

/** @brief Initialise the detector. Call once at start-up. */
void PT_Init(PT_Handle *h);

/**
 * @brief  Process one block of raw ECG samples.
 * @param  h    detector handle
 * @param  in   pointer to PT_BLOCK_SIZE raw ECG samples (f32, ADC counts)
 * @param  out  pointer to PT_BLOCK_SIZE result structs (filled in)
 * @note   Constant time. Safe from an ISR. Not re-entrant on one handle.
 */
void PT_ProcessBlock(PT_Handle *h, const float32_t *in, PT_SampleResult *out);

/** @brief Latest smoothed BPM. Cheap accessor, safe to read anytime. */
static inline float32_t PT_GetBPM(const PT_Handle *h) { return h->bpm; }

/** @brief Most recent RR interval in ms (0 = none yet). */
static inline uint32_t PT_GetRR(const PT_Handle *h) { return h->last_rr; }

#endif /* PAN_TOMPKINS_H */
