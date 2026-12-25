/**
 ******************************************************************************
 * @file    app.c
 * @brief   Intelligent Cardiac Scanning Station - acquisition & streaming.
 *          Target: STM32F411RE (Nucleo-F411RE), Cortex-M4F.
 *
 * Real-time architecture (deterministic 1 kHz, NOTHING blocking the hot path):
 *
 *   TIM2 (1 kHz TRGO) -> ADC1 (1 ch) -> circular DMA -> adc_dma_buf
 *        -> [ADC-DMA ISR, prio 0] baseline HPF, Pan-Tompkins, push a record
 *           into a lock-free SPSC ring.
 *           NO printf, NO UART, NO I2C, NO division here.
 *   [main loop] stuck-I2C watchdog
 *   [main loop] drain the ring -> format CSV -> UART TX ring -> DMA -> host
 *   [main loop] feed each confirmed RR into the HRV / arrhythmia analyser
 *   [main loop] score the signal quality; gate the displayed BPM behind it
 *   [main loop] recompute the LF/HF spectrum every 30 s
 *   [main loop] segment-level ML anomaly score every period_ms (ml.h) -
 *               a third independent witness alongside HRV flags/SQI, telemetry
 *               only for now (not wired into alarm_label() yet - see ml.h)
 *   [main loop] poll the MAX30102 PPG over I2C at ~100 Hz (tick-paced)
 *   [main loop] sample the AD8232 LO+/LO- lead-off pins
 *   [main loop] paint the monitor screen and start a DMA frame (~33 FPS)
 *
 * THE MICROPHONE IS GONE
 * ----------------------
 * ADC1 used to scan two ranks: ECG on PA0, MAX4466 microphone on PA1. The mic
 * samples were de-interleaved, pushed through the ring, written to CSV, and
 * then never read by anything. Sampling a channel nobody consumes costs a
 * conversion slot, a ring slot, and a CSV column, so the channel is removed:
 * NbrOfConversion is 1, adc_dma_buf is half the size, and process_half() no
 * longer strides. If you re-add phonocardiography later, this is where the
 * second rank goes back.
 *
 * I2C SHARING RULE
 * ----------------
 * The OLED (0x78) and the MAX30102 (0xAE) share I2C1 on PB8/PB9. The OLED owns
 * the bus asynchronously, so the blocking PPG read MUST NOT be issued while a
 * frame is in flight. Guarded by OLED_IsBusy(); the sensor's 32-deep FIFO
 * absorbs the slip. OLED_Service() exists because a wedged transfer would
 * otherwise latch that guard forever and starve BOTH consumers.
 ******************************************************************************
 */
#include "main.h"
#include "pan_tompkins.h"
#include "oled_plotter.h"
#include "ecg_filter.h"
#include "hrv.h"
#include "sqi.h"
#include "bqrs.h"
#include "ml.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

/* CubeMX-generated handles */
extern ADC_HandleTypeDef  hadc1;
extern TIM_HandleTypeDef  htim2;
extern UART_HandleTypeDef huart2;
extern I2C_HandleTypeDef  hi2c1;

/* ===========================================================================
 *  MAX30102 PPG sensor - 8-bit I2C address, register map.
 * ========================================================================= */
#define MAX_ADDR              0xAEu   /* 7-bit 0x57 << 1 */

#define MAX_REG_FIFO_WR_PTR   0x04u
#define MAX_REG_OVF_COUNTER   0x05u
#define MAX_REG_FIFO_RD_PTR   0x06u
#define MAX_REG_FIFO_DATA     0x07u
#define MAX_REG_FIFO_CONFIG   0x08u
#define MAX_REG_MODE_CONFIG   0x09u
#define MAX_REG_SPO2_CONFIG   0x0Au
#define MAX_REG_LED1_PA       0x0Cu
#define MAX_REG_LED2_PA       0x0Du
#define MAX_REG_PART_ID       0xFFu

#define MAX_PART_ID_EXPECTED  0x15u
#define MAX_I2C_TIMEOUT       5u      /* ms - short: a hung bus must not stall */

/* ===========================================================================
 *  ADC acquisition. ONE channel now: ECG (AD8232) on PA0, rank 1.
 *  Circular DMA holds TWO blocks (ping-pong): half-complete gives us the
 *  first block, complete gives us the second. No de-interleaving needed.
 * ========================================================================= */
#define DMA_SAMPLES  (PT_BLOCK_SIZE * 2u)

static volatile uint16_t adc_dma_buf[DMA_SAMPLES];

static PT_Handle   g_pt;                /* Pan-Tompkins detector             */
static ECGF_Handle g_hpf;               /* baseline-wander remover           */
static HRV_Handle  g_hrv;               /* HRV + arrhythmia                  */
static SQI_Handle  g_sqi;               /* signal quality                    */
static ML_Handle   g_ml;                /* segment-level anomaly score (ml.h) */

static volatile float    g_bpm      = 0.0f;  /* latched in ISR, read in main */
static volatile uint32_t g_sample_n = 0u;    /* monotonic sample counter     */

/* Vertical zoom for the OLED trace. The AD8232 output swings roughly +/-300
   LSB around mid-rail on a clean lead-II placement; x4 fills the 48 px band
   without clipping on a normal QRS. Drop it if your trace saturates. Kept as
   the default seed for RuntimeCfg.ecg_gain below, adjustable via UART. */
#define ECG_PLOT_GAIN   4.0f

/* Default LED drive (~6 mA), safe for USB ST-LINK power. Seeds RuntimeCfg. */
#define MAX_LED_PA_DEFAULT  0x1Fu

/* Default SpO2 linear approximation: pct = SPO2_CAL_A - SPO2_CAL_B * ratio.
   See the accuracy caveat above spo2_update(). Seeds RuntimeCfg. */
#define SPO2_CAL_A_DEFAULT  110.0f
#define SPO2_CAL_B_DEFAULT  25.0f

/* ===========================================================================
 *  Runtime-tunable configuration. Compile-time values above are only the
 *  defaults; the UART command interface below ("SET ...") can override every
 *  field here without a reflash. Read from the main loop and (for led1_pa /
 *  led2_pa) written once at init - never touched from the ISR.
 * ========================================================================= */
typedef struct {
    uint8_t   led1_pa;    /* MAX30102 RED LED drive register value   */
    uint8_t   led2_pa;    /* MAX30102 IR  LED drive register value   */
    float32_t ecg_gain;   /* OLED trace vertical zoom                */
    float32_t spo2_a;     /* SpO2 %% = spo2_a - spo2_b * ratio        */
    float32_t spo2_b;
} RuntimeCfg;

static RuntimeCfg g_cfg = {
    .led1_pa  = MAX_LED_PA_DEFAULT,
    .led2_pa  = MAX_LED_PA_DEFAULT,
    .ecg_gain = ECG_PLOT_GAIN,
    .spo2_a   = SPO2_CAL_A_DEFAULT,
    .spo2_b   = SPO2_CAL_B_DEFAULT,
};

/* PPG values: produced and consumed entirely in the main loop. */
static uint32_t g_ppg_red = 0u;
static uint32_t g_ppg_ir  = 0u;
static uint8_t  g_spo2    = 0u;         /* 0 = not valid yet / no finger     */
static uint32_t g_spo2_ms = 0u;         /* HAL_GetTick() of the last valid update */

/* spo2_update() returns 0 both while a window is still accumulating AND once
   it completes and rules the reading invalid (no finger / motion) - the two
   cases are indistinguishable from the return value alone. Expire the held
   reading instead of latching it forever.
   SPO2_WIN assumes 100 Hz polling, but the PPG poll is deferred whenever an
   OLED frame is in flight (~24 ms busy out of every OLED_FRAME_MS=30 ms), and
   max30102_read_fifo() drains one FIFO entry per call - so under normal
   operation a window can legitimately take close to 3 s to fill, not 1 s.
   8 s (matching SQI_STALE_MS, the analogous BPM-hold timeout) leaves enough
   margin that a slow-but-healthy window doesn't get mistaken for a pulled
   finger. */
#define SPO2_STALE_MS   8000u

/* Health flags: a dead peripheral must never stall the acquisition chain. */
static uint8_t g_oled_ok = 0u;
static uint8_t g_max_ok  = 0u;

/* ===========================================================================
 *  bSQI: second, independent QRS detector (bqrs.h) run on the same drained
 *  ecg_f samples Pan-Tompkins already saw, purely to cross-check it. See
 *  bqrs.h and the sqi.h header comment for why this must stay independent.
 * ========================================================================= */
static BQRS_Handle g_bqrs;

/* Match window is asymmetric, not +/- a single constant: measured against
   on-device recordings (host_tool/recordings, see bqrs.h's TUNING HISTORY
   note), bqrs fires ~27-30 ms BEFORE the PT beat it corresponds to on
   average - PT's own 150 ms MWI and band-pass delay its peak, bqrs's short
   window doesn't. A symmetric +/-50 ms window spends half its budget on a
   lead that's almost never positive, which is why BQRS_HIST=4 alone
   couldn't fix a low bSQI: the real fix was widening the "bqrs fired
   earlier" side and narrowing the "bqrs fired later" side, at the SAME
   total width as before (110 ms vs the old 100 ms), not loosening the match
   criterion. lead=100 ms / lag=10 ms held up as the best choice both in the
   single-recording sweep that first found it AND in the later 4-recording
   cross-validation that reworked bqrs.h's detector itself (see that file's
   TUNING HISTORY for why a single recording wasn't enough evidence on its
   own) - the ~91.5% bSQI measured on that first recording did NOT hold up
   on a second, less mains-noisy one (~32%); after adding a 50 Hz notch and
   re-tuning across 4 recordings, the honest worst-case figure is ~70%,
   ~78.7% mean, versus ~23% before any of this. */
#define BQRS_MATCH_LEAD_MS  100u  /* bqrs may fire up to this much BEFORE the PT beat */
#define BQRS_MATCH_LAG_MS   10u   /* bqrs may fire up to this much AFTER the PT beat  */
#define BQRS_HIST           4u    /* recent bqrs beat timestamps, circular             */
#define BQRS_MIN_BEATS      5u    /* PT beats needed before reporting an agreement pct  */

static uint32_t bqrs_beat_t[BQRS_HIST];
static uint8_t  bqrs_beat_i  = 0u;
static uint32_t bqrs_match_n = 0u;
static uint32_t bqrs_total_n = 0u;

/* ===========================================================================
 *  SPSC sample ring (producer = ADC ISR, consumer = main loop).
 * ========================================================================= */
typedef struct {
    uint32_t  t_ms;      /* sample index == milliseconds at 1 kHz */
    uint16_t  ecg;       /* raw ADC counts                        */
    int16_t   ecg_f;     /* baseline-removed, zero-mean           */
    uint16_t  rr_ms;     /* valid only when r_peak = 1            */
    float32_t bp;        /* band-passed ECG for the GUI overlay   */
    uint8_t   r_peak;
    uint8_t   searchback;
    uint16_t  peak_age;  /* search-back only: true peak was this many samples
                             before t_ms - see PT_SampleResult's comment      */
} SampleRec;

#define S_RING       512u                 /* power of two; 512 ms of slack   */
static SampleRec         s_ring[S_RING];
static volatile uint32_t s_head = 0u;     /* producer (ISR)                  */
static volatile uint32_t s_tail = 0u;     /* consumer (main)                 */
static volatile uint32_t s_drops = 0u;    /* diagnostics                     */

static inline void sample_push(const SampleRec *r)
{
    uint32_t next = (s_head + 1u) & (S_RING - 1u);
    if (next == s_tail) { s_drops++; return; }   /* full -> drop, never block */
    s_ring[s_head] = *r;
    __DMB();                                      /* publish data before index */
    s_head = next;
}

static inline int sample_pop(SampleRec *r)
{
    if (s_tail == s_head) return 0;               /* empty */
    __DMB();
    *r = s_ring[s_tail];
    s_tail = (s_tail + 1u) & (S_RING - 1u);
    return 1;
}

/* ===========================================================================
 *  UART TX ring + DMA.
 * ========================================================================= */
#define TX_RING_SIZE  8192u
static uint8_t           tx_ring[TX_RING_SIZE];
static volatile uint32_t tx_head = 0u;
static volatile uint32_t tx_tail = 0u;
static volatile uint8_t  tx_dma_busy = 0u;
static volatile uint32_t tx_dma_len  = 0u;

static void tx_push(const char *s, uint32_t n)
{
    for (uint32_t i = 0u; i < n; ++i)
    {
        uint32_t next = (tx_head + 1u) & (TX_RING_SIZE - 1u);
        if (next == tx_tail) return;              /* full -> drop remainder */
        tx_ring[tx_head] = (uint8_t)s[i];
        tx_head = next;
    }
}

static void tx_kick(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();                              /* --- critical section --- */
    if (tx_dma_busy || (tx_head == tx_tail)) {
        __set_PRIMASK(primask);
        return;
    }
    uint32_t tail = tx_tail;
    uint32_t head = tx_head;
    uint32_t len  = (head > tail) ? (head - tail) : (TX_RING_SIZE - tail);
    tx_dma_busy = 1u;
    tx_dma_len  = len;
    __set_PRIMASK(primask);                       /* --- end critical ------- */

    HAL_UART_Transmit_DMA(&huart2, &tx_ring[tail], (uint16_t)len);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart2) return;
    tx_tail = (tx_tail + tx_dma_len) & (TX_RING_SIZE - 1u);
    tx_dma_busy = 0u;
    tx_kick();
}

/* ===========================================================================
 *  UART RX -> runtime configuration commands.
 *  One byte at a time via HAL_UART_Receive_IT (USART2 IRQ, PRIO_UART - below
 *  the ADC DMA stream, so a burst of host traffic cannot delay a sample).
 *  The ISR only pushes into a ring; parsing happens in cmd_poll(), main loop.
 *
 *  Grammar (newline-terminated, case-sensitive):
 *    SET LED <hex1> <hex2>       MAX30102 RED/IR drive registers, e.g. 1F 1F
 *    SET GAIN <float>            OLED trace vertical zoom
 *    SET SQI <freeze> <blank>    SQI_GateBPM thresholds, 0..100
 *    SET ML <period_ms> <min_sqi>  ML inference cadence + trust gate (ml.h)
 *    SET SPO2CAL <a> <b>         SpO2%% = a - b * ratio
 *    GET                         dump the current config as one '#' line
 * ========================================================================= */
#define RX_RING_SIZE  256u
static volatile uint8_t  rx_ring[RX_RING_SIZE];
static volatile uint32_t rx_head = 0u;
static volatile uint32_t rx_tail = 0u;
static uint8_t           rx_byte;

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart2) return;
    uint32_t next = (rx_head + 1u) & (RX_RING_SIZE - 1u);
    if (next != rx_tail) { rx_ring[rx_head] = rx_byte; rx_head = next; }
    (void)HAL_UART_Receive_IT(&huart2, &rx_byte, 1u);   /* re-arm for the next byte */
}

static uint8_t max_write_reg(uint8_t reg, uint8_t val);   /* defined below, MAX30102 driver section */

/* NOTE: parsed with strtoul/strtof, NOT sscanf("%x"/"%f", ...). This project
   links with --specs=nano.specs and only "-u _printf_float" (see the linker
   flags in Debug/makefile) - float scanf conversions need "-u _scanf_float"
   as well, which is NOT enabled, so sscanf("%f", ...) would silently fail to
   parse. strtoul/strtof are ordinary libc calls, unaffected by that nano.specs
   stub selection, and work today without a project-settings change. */
static void cmd_apply(const char *line)
{
    char reply[160];
    int  n = 0;
    char *end;

    if (strncmp(line, "SET LED ", 8) == 0)
    {
        g_cfg.led1_pa = (uint8_t)strtoul(line + 8, &end, 16);
        g_cfg.led2_pa = (uint8_t)strtoul(end, NULL, 16);
        if (g_max_ok)
        {
            /* Live re-write. If the sensor is not currently OK, the new
               values still take effect the next time max30102_init() runs. */
            (void)max_write_reg(MAX_REG_LED1_PA, g_cfg.led1_pa);
            (void)max_write_reg(MAX_REG_LED2_PA, g_cfg.led2_pa);
        }
        n = snprintf(reply, sizeof(reply), "# OK LED %02X %02X\n",
                     (unsigned)g_cfg.led1_pa, (unsigned)g_cfg.led2_pa);
    }
    else if (strncmp(line, "SET GAIN ", 9) == 0)
    {
        g_cfg.ecg_gain = strtof(line + 9, NULL);
        n = snprintf(reply, sizeof(reply), "# OK GAIN %.2f\n",
                     (double)g_cfg.ecg_gain);
    }
    else if (strncmp(line, "SET SQI ", 8) == 0)
    {
        const float32_t f1 = strtof(line + 8, &end);
        const float32_t f2 = strtof(end, NULL);
        SQI_SetThresholds(&g_sqi, (uint8_t)f1, (uint8_t)f2, 0u);
        n = snprintf(reply, sizeof(reply), "# OK SQI %u %u\n",
                     (unsigned)f1, (unsigned)f2);
    }
    else if (strncmp(line, "SET ML ", 7) == 0)
    {
        const float32_t f1 = strtof(line + 7, &end);
        const float32_t f2 = strtof(end, NULL);
        ML_SetConfig(&g_ml, (uint32_t)f1, (uint8_t)f2);
        n = snprintf(reply, sizeof(reply), "# OK ML %lu %u\n",
                     (unsigned long)g_ml.period_ms, (unsigned)g_ml.min_sqi);
    }
    else if (strncmp(line, "SET SPO2CAL ", 12) == 0)
    {
        g_cfg.spo2_a = strtof(line + 12, &end);
        g_cfg.spo2_b = strtof(end, NULL);
        n = snprintf(reply, sizeof(reply), "# OK SPO2CAL %.2f %.2f\n",
                     (double)g_cfg.spo2_a, (double)g_cfg.spo2_b);
    }
    else if (strcmp(line, "GET") == 0)
    {
        n = snprintf(reply, sizeof(reply),
            "# CFG led1=%02X led2=%02X gain=%.2f sqi_freeze=%u sqi_blank=%u "
            "ml_period=%lu ml_minsqi=%u spo2_a=%.2f spo2_b=%.2f\n",
            (unsigned)g_cfg.led1_pa, (unsigned)g_cfg.led2_pa,
            (double)g_cfg.ecg_gain,
            (unsigned)g_sqi.freeze_below, (unsigned)g_sqi.blank_below,
            (unsigned long)g_ml.period_ms, (unsigned)g_ml.min_sqi,
            (double)g_cfg.spo2_a, (double)g_cfg.spo2_b);
    }
    else
    {
        n = snprintf(reply, sizeof(reply), "# ERR %s\n", line);
    }

    if (n > 0) tx_push(reply, (uint32_t)n);
    tx_kick();
}

/* Drain the RX ring into newline-terminated commands. Cheap: called once per
   main-loop pass, does nothing when the host has not sent anything. */
static void cmd_poll(void)
{
    static char     line[64];
    static uint32_t len = 0u;

    while (rx_tail != rx_head)
    {
        const uint8_t c = rx_ring[rx_tail];
        rx_tail = (rx_tail + 1u) & (RX_RING_SIZE - 1u);

        if (c == '\n' || c == '\r')
        {
            if (len > 0u)
            {
                line[len] = '\0';
                cmd_apply(line);
                len = 0u;
            }
        }
        else if (len < (sizeof(line) - 1u))
        {
            line[len++] = (char)c;
        }
        /* else: line too long - silently drop the overflow, keep parsing */
    }
}

/* ===========================================================================
 *  I2C DMA completion -> hand the OLED its framebuffer back.
 *  Fires on I2C1_EV_IRQn, which sits BELOW the ADC DMA stream in priority.
 * ========================================================================= */
void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == &hi2c1) OLED_NotifyTxCplt();
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == &hi2c1) OLED_NotifyError();
}

/* ===========================================================================
 *  ADC DMA callbacks - the ONLY heavy work here is fixed-cost DSP.
 *  Budget at 84 MHz: biquad + derivative + arm_mult + MWI + threshold logic
 *  is well under 30 us for an 8-sample block. The block period is 8 ms.
 * ========================================================================= */
static void process_half(const volatile uint16_t *src)
{
    float32_t       ecg_f[PT_BLOCK_SIZE];
    uint16_t        ecg_raw[PT_BLOCK_SIZE];
    float32_t       ecg_hp[PT_BLOCK_SIZE];
    PT_SampleResult res[PT_BLOCK_SIZE];

    for (uint32_t i = 0u; i < PT_BLOCK_SIZE; ++i)
    {
        ecg_raw[i] = src[i];               /* single channel: no stride */
        ecg_f[i]   = (float32_t)ecg_raw[i];

        /* Baseline-wander removal for the DISPLAY/STREAM copy only. The
           detector keeps eating raw counts: its own 5-15 Hz band-pass already
           rejects drift, and stacking two high-passes would shave the QRS. */
        ecg_hp[i]  = ECGF_Step(&g_hpf, ecg_f[i]);
    }

    PT_ProcessBlock(&g_pt, ecg_f, res);
    g_bpm = PT_GetBPM(&g_pt);

    for (uint32_t i = 0u; i < PT_BLOCK_SIZE; ++i)
    {
        SampleRec r;
        r.t_ms       = g_sample_n++;
        r.ecg        = ecg_raw[i];
        r.ecg_f      = (int16_t)ecg_hp[i];
        r.rr_ms      = res[i].rr_ms;
        r.bp         = res[i].bandpassed;
        r.r_peak     = res[i].r_peak;
        r.searchback = res[i].searchback;
        r.peak_age   = res[i].peak_age;
        sample_push(&r);
    }
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &hadc1) process_half(&adc_dma_buf[0]);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &hadc1) process_half(&adc_dma_buf[PT_BLOCK_SIZE]);
}

/* ===========================================================================
 *  AD8232 lead-off detection.
 *  In DC lead-off mode the AD8232 drives LO+ / LO- HIGH when the corresponding
 *  electrode loses skin contact. Both pins are pulled down so a disconnected
 *  or unpopulated header reads "leads on" rather than crying wolf.
 * ========================================================================= */
static inline uint8_t lead_off_now(void)
{
    const GPIO_PinState lp = HAL_GPIO_ReadPin(ECG_LO_P_GPIO_Port, ECG_LO_P_Pin);
    const GPIO_PinState lm = HAL_GPIO_ReadPin(ECG_LO_N_GPIO_Port, ECG_LO_N_Pin);
    return (lp == GPIO_PIN_SET || lm == GPIO_PIN_SET) ? 1u : 0u;
}

/* Debounce: electrodes chatter at the moment of contact. Require the state to
   hold for LEAD_DEBOUNCE consecutive polls before believing it. */
#define LEAD_DEBOUNCE 5u

static uint8_t lead_off_debounced(void)
{
    static uint8_t state = 0u;
    static uint8_t count = 0u;

    const uint8_t raw = lead_off_now();
    if (raw == state) { count = 0u; return state; }

    if (++count >= LEAD_DEBOUNCE) { state = raw; count = 0u; }
    return state;
}

/* ===========================================================================
 *  Rail-pinned signal detection - a second, independent way to notice a
 *  disconnected lead that LO+/LO- cannot see.
 *
 *  Confirmed on real hardware 2026-07-18: LO+/LO- only wire to the AD8232's
 *  RA/LA lead-off comparators, not the reference (RL, red-tipped) lead on
 *  this board's 3-wire cable. Pulling the reference lead starves the analog
 *  front-end of its bias without tripping either comparator - the ADC input
 *  just saturates. A recording of exactly that showed ecg_raw pinned at the
 *  0/4095 rails for ~20 s while flags never once carried HRV_FLAG_LEAD_OFF,
 *  and Pan-Tompkins kept confidently reporting beats off pure rail noise the
 *  whole time.
 *
 *  THRESHOLD, ROUND TWO: <=5 / >=4090 looked right on paper but failed on
 *  three separate real disconnect recordings - a floating ADC input does not
 *  sit still at the exact rail, it wanders noisily across roughly the bottom
 *  (or top) 2-3% of the range. Measured longest CONSECUTIVE run at <=5 during
 *  a ~25 s disconnect: 27 samples, nowhere near the 200 needed. Widened to
 *  <=150 / >=3950 and cross-checked against all 10 recordings collected by
 *  this point: zero clean recordings ever produce a 200-sample run at these
 *  wider bounds (longest seen: 50), while all three dedicated disconnect
 *  tests clear it within the first second (2092-28818 consecutive samples).
 *  A fourth recording with deliberately induced motion/clipping also trips
 *  it (505 consecutive samples high, 587 low, in separate stretches) -
 *  correctly, since amp-saturating motion artefact is exactly as
 *  untrustworthy as a real disconnect.
 *
 *  This cannot distinguish "reference lead off" from "patient genuinely
 *  railed the amp some other way" and does not need to - either way the data
 *  is not usable, so it is folded into the exact same HRV_FLAG_LEAD_OFF path
 *  as the GPIO check (OLED "LEAD OFF" label, SQI score forced to 0, and the
 *  HRV_ResetWindow() flush on recovery all come for free from that reuse).
 * ========================================================================= */
#define RAIL_LO_COUNT    150u    /* raw ADC counts, <= this counts as pinned low  */
#define RAIL_HI_COUNT    3950u   /* raw ADC counts, >= this counts as pinned high */
#define RAIL_STUCK_MS    200u    /* consecutive pinned samples before declaring   */
#define RAIL_CLEAR_MS    200u    /* consecutive clean samples before releasing    */

static uint32_t rail_bad_run  = 0u;
static uint32_t rail_good_run = 0u;
static uint8_t  rail_stuck    = 0u;

/* Call once per drained sample (main loop only - this is a ring consumer,
   not the ISR). Cheap: two compares and a counter increment. */
static inline void rail_update(uint16_t ecg_raw)
{
    if (ecg_raw <= RAIL_LO_COUNT || ecg_raw >= RAIL_HI_COUNT)
    {
        rail_bad_run++;
        rail_good_run = 0u;
        if (rail_bad_run >= RAIL_STUCK_MS) rail_stuck = 1u;
    }
    else
    {
        rail_good_run++;
        rail_bad_run = 0u;
        if (rail_good_run >= RAIL_CLEAR_MS) rail_stuck = 0u;
    }
}

/* ===========================================================================
 *  MAX30102 driver (blocking, but short and bounded).
 * ========================================================================= */
static uint8_t max_write_reg(uint8_t reg, uint8_t val)
{
    return (HAL_I2C_Mem_Write(&hi2c1, MAX_ADDR, reg, 1, &val, 1,
                              MAX_I2C_TIMEOUT) == HAL_OK) ? 0u : 1u;
}

/**
 * @brief  Bring the sensor up in SpO2 mode at 100 Hz.
 * @retval 0 = OK, 1 = no I2C response, 2 = wrong part ID, 3 = config write failed
 * @note   Runs from APP_Init(), BEFORE the ADC/TIM2 chain starts, so its
 *         HAL_Delay() calls cannot disturb the 1 kHz acquisition.
 */
static uint8_t max30102_init(void)
{
    uint8_t id = 0u;

    if (HAL_I2C_Mem_Read(&hi2c1, MAX_ADDR, MAX_REG_PART_ID, 1, &id, 1,
                         100) != HAL_OK) return 1u;
    if (id != MAX_PART_ID_EXPECTED) return 2u;

    if (max_write_reg(MAX_REG_MODE_CONFIG, 0x40u)) return 3u;  /* soft reset */
    HAL_Delay(100);

    if (max_write_reg(MAX_REG_FIFO_WR_PTR, 0x00u)) return 3u;
    if (max_write_reg(MAX_REG_OVF_COUNTER, 0x00u)) return 3u;
    if (max_write_reg(MAX_REG_FIFO_RD_PTR, 0x00u)) return 3u;

    if (max_write_reg(MAX_REG_FIFO_CONFIG, 0x50u)) return 3u;  /* rollover, avg 4 */
    if (max_write_reg(MAX_REG_SPO2_CONFIG, 0x27u)) return 3u;  /* 100 Hz, 411 us */

    /* LED drive: g_cfg defaults to ~6 mA (safe on ST-LINK USB power) but is
       adjustable at runtime via the UART "SET LED" command. */
    if (max_write_reg(MAX_REG_LED1_PA, g_cfg.led1_pa)) return 3u;
    if (max_write_reg(MAX_REG_LED2_PA, g_cfg.led2_pa)) return 3u;

    if (max_write_reg(MAX_REG_MODE_CONFIG, 0x03u)) return 3u;  /* SpO2 mode */
    HAL_Delay(10);

    if (max_write_reg(MAX_REG_FIFO_WR_PTR, 0x00u)) return 3u;
    if (max_write_reg(MAX_REG_OVF_COUNTER, 0x00u)) return 3u;
    if (max_write_reg(MAX_REG_FIFO_RD_PTR, 0x00u)) return 3u;

    return 0u;
}

/**
 * @brief  Read the newest RED/IR pair in ONE 10-byte burst (regs 0x04..0x0D).
 * @retval 0 = new sample, 1 = I2C error, 2 = FIFO empty (values untouched)
 */
static uint8_t max30102_read_fifo(uint32_t *red, uint32_t *ir)
{
    uint8_t blk[10];

    if (HAL_I2C_Mem_Read(&hi2c1, MAX_ADDR, MAX_REG_FIFO_WR_PTR, 1,
                         blk, sizeof(blk), MAX_I2C_TIMEOUT) != HAL_OK)
        return 1u;

    if (blk[0] == blk[2]) return 2u;   /* wr_ptr == rd_ptr -> nothing new */

    /* blk[0..2] = WR_PTR/OVF/RD_PTR, blk[3..5] = RED, blk[6..8] = IR.
       This was previously reading blk[4..6]/blk[7..9]: shifted one byte into
       the FIFO burst, so every sample mixed a RED byte into IR and pulled a
       stray byte from the NEXT FIFO entry into IR's LSB. */
    *red = (((uint32_t)blk[3] << 16) | ((uint32_t)blk[4] << 8) | blk[5]) & 0x3FFFFu;
    *ir  = (((uint32_t)blk[6] << 16) | ((uint32_t)blk[7] << 8) | blk[8]) & 0x3FFFFu;

    return 0u;
}

/* ===========================================================================
 *  SpO2 estimator - ratio-of-ratios, the standard first-order approximation.
 *
 *      R = (AC_red / DC_red) / (AC_ir / DC_ir)
 *      SpO2 ~= 110 - 25 * R
 *
 *  IMPORTANT ACCURACY CAVEAT
 *  -------------------------
 *  The 110 - 25R line is a textbook approximation, NOT a calibration. Real
 *  pulse oximeters use a lookup curve fitted per sensor and per LED pair
 *  against arterial blood-gas measurements. The number this produces is fine
 *  for a demo or a trend, and it is NOT a medical measurement. Do not use it
 *  to make any decision about a person.
 * ========================================================================= */
#define SPO2_WIN        100u        /* 1 s of PPG @ 100 Hz                  */
#define SPO2_DC_ALPHA   0.02f       /* EMA rate for the DC baseline         */
#define SPO2_IR_MIN_DC  8000.0f     /* below this, no finger is present     */
#define SPO2_MIN_PCT    70u
#define SPO2_MAX_PCT    100u

typedef struct {
    float    dc_red, dc_ir;         /* slow baselines                       */
    uint32_t min_red, max_red;      /* running extremes inside this window  */
    uint32_t min_ir,  max_ir;
    uint16_t n;                     /* samples accumulated in this window   */
    uint8_t  seeded;                /* 1 once the DC EMAs are meaningful    */
} SpO2State;

static SpO2State g_spo2_st;

static void spo2_reset_window(SpO2State *s)
{
    s->min_red = 0x3FFFFu; s->max_red = 0u;
    s->min_ir  = 0x3FFFFu; s->max_ir  = 0u;
    s->n = 0u;
}

static void spo2_init(SpO2State *s)
{
    memset(s, 0, sizeof(*s));
    spo2_reset_window(s);
}

/**
 * @brief  Feed one RED/IR pair. Returns a new percentage once per window,
 *         or 0 while still accumulating / when no finger is detected.
 */
static uint8_t spo2_update(SpO2State *s, uint32_t red, uint32_t ir)
{
    /* --- DC: slow EMA of each channel --- */
    if (!s->seeded) {
        s->dc_red = (float)red;
        s->dc_ir  = (float)ir;
        s->seeded = 1u;
    } else {
        s->dc_red += SPO2_DC_ALPHA * ((float)red - s->dc_red);
        s->dc_ir  += SPO2_DC_ALPHA * ((float)ir  - s->dc_ir);
    }

    /* --- AC: peak-to-peak over the window --- */
    if (red < s->min_red) s->min_red = red;
    if (red > s->max_red) s->max_red = red;
    if (ir  < s->min_ir)  s->min_ir  = ir;
    if (ir  > s->max_ir)  s->max_ir  = ir;

    if (++s->n < SPO2_WIN) return 0u;    /* window not full yet */

    const float ac_red = (float)(s->max_red - s->min_red);
    const float ac_ir  = (float)(s->max_ir  - s->min_ir);
    const float dc_red = s->dc_red;
    const float dc_ir  = s->dc_ir;

    spo2_reset_window(s);                /* start the next window */

    /* Finger-present and sanity gates. Without these, a dark sensor produces
       a meaningless ratio that would render as a confident-looking number. */
    if (dc_ir < SPO2_IR_MIN_DC) return 0u;      /* nothing on the sensor */
    if (dc_red < 1.0f || ac_ir < 1.0f) return 0u;
    if (ac_ir  > dc_ir || ac_red > dc_red) return 0u;  /* motion artefact */

    const float ratio = (ac_red / dc_red) / (ac_ir / dc_ir);
    float pct = g_cfg.spo2_a - g_cfg.spo2_b * ratio;   /* UART "SET SPO2CAL" */

    if (pct < (float)SPO2_MIN_PCT || pct > (float)SPO2_MAX_PCT) return 0u;

    return (uint8_t)(pct + 0.5f);
}

/* ===========================================================================
 *  Boot-time diagnostics (blocking UART - runs before the DMA ring is live).
 * ========================================================================= */
static void boot_print(const char *s)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

static void i2c_scan(void)
{
    char msg[64];
    uint8_t found = 0u;

    boot_print("\r\n--- I2C BUS SCAN (PB8=SCL/D15, PB9=SDA/D14) ---\r\n");

    for (uint16_t a = 1u; a < 128u; ++a)
    {
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 3, 50) == HAL_OK)
        {
            snprintf(msg, sizeof(msg),
                     "[+] Device @ 8-bit 0x%02X (7-bit 0x%02X)\r\n",
                     (unsigned)(a << 1), (unsigned)a);
            boot_print(msg);
            found++;
        }
    }

    if (found == 0u)
        boot_print("[-] No devices. Check wiring and 4.7k pull-ups to 3V3.\r\n");

    boot_print("--- SCAN DONE ---\r\n\r\n");
}

/* ===========================================================================
 *  Public entry points.
 * ========================================================================= */
void APP_Init(void)
{
    PT_Init(&g_pt);
    ECGF_Init(&g_hpf);
    HRV_Init(&g_hrv);
    SQI_Init(&g_sqi);
    spo2_init(&g_spo2_st);
    BQRS_Init(&g_bqrs);
    ML_Init(&g_ml);
    /* Seed the history far in the past so a PT beat in the first few
       milliseconds of boot cannot spuriously "match" an uninitialised (zero)
       bqrs timestamp. */
    for (uint32_t k = 0u; k < BQRS_HIST; ++k) bqrs_beat_t[k] = 0xFFFFFFFFu;

    HAL_Delay(2000);   /* let the USB CDC host enumerate before we talk */

    i2c_scan();

    uint8_t oled_status = OLED_Init();
    g_oled_ok = (oled_status == 0u) ? 1u : 0u;

    uint8_t max_status = max30102_init();
    g_max_ok = (max_status == 0u) ? 1u : 0u;

    /* Paint the header once so the screen is not blank while we wait for the
       first R-peak. Blocking flush is fine here: the 1 kHz chain is not live. */
    if (g_oled_ok) {
        OLED_Clear(0u);
        OLED_SetHeader(0.0f, 0u, 0u, "INIT");
        (void)OLED_FlushAsync();
    }

    /* CSV column header, so the host GUI does not have to hard-code the order.
       The 'mic' column is gone: that channel is no longer sampled. */
    static const char csv_hdr[] =
        "t_ms,ecg_raw,ecg_filt,red,ir,bp,bpm,spo2,rr_ms,flags,sqi,r_peak,sb\n";
    tx_push(csv_hdr, sizeof(csv_hdr) - 1u);

    char boot_msg[112];
    snprintf(boot_msg, sizeof(boot_msg),
             "# ICSS_BOOT_OK OLED:%s[%u] MAX30102:%s[%u] I2C:400k ADC:1ch\n",
             g_oled_ok ? "OK" : "ERR", (unsigned)oled_status,
             g_max_ok  ? "OK" : "ERR", (unsigned)max_status);
    tx_push(boot_msg, strlen(boot_msg));
    tx_kick();

    /* Arm the RX interrupt so "SET .../GET" commands work once streaming
       starts. One byte at a time, re-armed from HAL_UART_RxCpltCallback. */
    (void)HAL_UART_Receive_IT(&huart2, &rx_byte, 1u);

    /* Start acquisition LAST. Nothing above may run while the 1 kHz ring is
       live: init uses HAL_Delay() and long I2C timeouts. */
    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_dma_buf, DMA_SAMPLES);
    HAL_TIM_Base_Start(&htim2);
}

/* --- Consumer pacing ------------------------------------------------------
 * PPG : the sensor samples at 100 Hz, so polling faster than 10 ms only
 *       returns "FIFO empty". Tick-paced, never HAL_Delay.
 * OLED: one DMA frame per OLED_FRAME_MS -> ~33 FPS. A frame is ~24 ms of BUS
 *       time at 400 kHz and ~0.2 ms of CPU time.
 * PLOT: we plot 1 of every PLOT_DECIMATE samples so 128 columns span ~1.3 s
 *       of ECG - roughly the sweep speed of a real bedside monitor.
 * ------------------------------------------------------------------------ */
#define PPG_PERIOD_MS   10u
#define PLOT_DECIMATE   10u    /* 1 kHz / 10 = 100 columns per second */
#define OLED_FRAME_MS   30u    /* ~33 FPS                             */
#define HRV_LINE_MS     1000u  /* one '# HRV' summary per second      */

/* R-R for the header: prefer the detector's real interval. */
static inline uint16_t rr_display(void)
{
    const uint32_t rr = PT_GetRR(&g_pt);
    if (rr >= 300u && rr <= 2000u) return (uint16_t)rr;
    return 0u;
}

/* The alarm banner. A real arrhythmia flag outranks a signal-quality
   complaint: "TACHY" tells the operator something about the patient, "NOISY"
   only tells them something about the electrodes. LEAD OFF wins outright and
   is already first inside HRV_FlagLabel(). */
static inline const char *alarm_label(void)
{
    const char *f = HRV_FlagLabel(&g_hrv);
    if (f[0] != '\0') return f;
    return SQI_Label(&g_sqi);
}

void APP_Loop(void)
{
    SampleRec r;
    char line[112];
    const float32_t bpm_live = g_bpm;
    const uint32_t  now      = HAL_GetTick();

    /* Snapshot the PPG once per pass so every CSV row in this batch carries a
       consistent RED/IR pair instead of values that shift mid-drain. */
    const uint32_t red = g_ppg_red;
    const uint32_t ir  = g_ppg_ir;

    static uint32_t plot_ctr     = 0u;
    static uint32_t last_frame   = 0u;
    static uint32_t last_ppg     = 0u;
    static uint32_t last_hrv     = 0u;
    static uint32_t last_ml_line = 0xFFFFFFFFu;   /* sentinel: never printed yet */
    static uint8_t  lead_off_prev = 0u;

    /* --- -1) Drain any "SET .../GET" commands the host sent. Cheap no-op
       when nothing arrived; must not block. --------------------------- */
    cmd_poll();

    /* --- 0) Stuck-bus watchdog. MUST run before anything gated on
       OLED_IsBusy(), which is the screen AND the PPG poll. A frame that never
       completes latches that flag, and both consumers starve behind it. ----- */
    if (g_oled_ok && OLED_Service(now))
    {
        static uint8_t oled_resets = 0u;

        /* Re-arm the panel. If it will not answer, or if we have been resetting
           the bus repeatedly, stop touching the display entirely: thrashing
           I2C once per pass would also starve the MAX30102 that shares it. */
        if (++oled_resets > 3u || OLED_Init() != 0u)
            g_oled_ok = 0u;

        static const char m[] = "# OLED_BUS_RESET\n";
        tx_push(m, sizeof(m) - 1u);
        tx_kick();
    }

    /* --- 1) Drain the sample ring: CSV out, HRV in, sweep the trace. -------
       The expensive float snprintf lives here in the low-priority main
       context, never in the ISR. No I2C happens inside this loop. */
    while (sample_pop(&r))
    {
        /* Independent rail-pinned check - see its comment above for why this
           exists alongside the GPIO lead-off pins. */
        rail_update(r.ecg);

        /* bSQI witness: feed the SAME sample Pan-Tompkins just saw into the
           independent second detector, and remember when it thinks a beat
           happened. This runs on every sample, not just confirmed PT beats,
           because bqrs.h has no idea what PT decided. */
        if (BQRS_Step(&g_bqrs, (float32_t)r.ecg_f))
        {
            bqrs_beat_t[bqrs_beat_i] = r.t_ms;
            bqrs_beat_i = (uint8_t)((bqrs_beat_i + 1u) % BQRS_HIST);
        }

        /* ML witness: same r.ecg_f the bSQI witness above just saw, boxcar-
           decimated into ml.h's 100 Hz window ring. O(1) per sample - see
           ml.c's ML_Step(). */
        ML_Step(&g_ml, r.ecg_f);

        /* HRV / arrhythmia / SQI: one update per confirmed beat, ~1 Hz. */
        if (r.r_peak && r.rr_ms > 0u)
        {
            /* r.t_ms is "now" - correct for the CSV row and for the bSQI
               match below, which compares against bqrs.h's own real-time
               beat times. A search-back recovery is flagged on the current
               sample but the peak actually happened r.peak_age samples
               earlier; feed HRV its true instant so the LF/HF tachogram
               isn't built from a beat-time series with late outliers. */
            const uint32_t beat_t_ms = r.t_ms - (uint32_t)r.peak_age;
            (void)HRV_PushRR(&g_hrv, r.rr_ms, bpm_live, beat_t_ms);

            /* Does any recent bqrs beat fall inside [-LEAD, +LAG] of this PT
               beat (bqrs earlier is expected and allowed further; bqrs later
               is not - see the constants' comment above)? Tally matches over
               a rolling window of PT beats and report a percentage only once
               enough beats have accumulated - a 1-in-1 "agreement" off a
               single beat is not evidence. int64_t sidesteps any wraparound
               subtlety from the 0xFFFFFFFFu "far in the past" sentinel the
               history is seeded with at boot. */
            uint8_t matched = 0u;
            for (uint32_t k = 0u; k < BQRS_HIST; ++k)
            {
                const int64_t dt = (int64_t)r.t_ms - (int64_t)bqrs_beat_t[k];
                if (dt >= -(int64_t)BQRS_MATCH_LAG_MS &&
                    dt <=  (int64_t)BQRS_MATCH_LEAD_MS) { matched = 1u; break; }
            }
            bqrs_total_n++;
            if (matched) bqrs_match_n++;

            float32_t bsqi_pct = -1.0f;
            if (bqrs_total_n >= BQRS_MIN_BEATS)
            {
                bsqi_pct = 100.0f * (float32_t)bqrs_match_n
                                  / (float32_t)bqrs_total_n;
                bqrs_match_n = 0u;
                bqrs_total_n = 0u;
            }

            SQI_Update(&g_sqi, g_pt.spki, g_pt.npki,
                       g_pt.n_beats, g_pt.n_searchback,
                       HRV_RRCoeffVar(&g_hrv),
                       (uint8_t)(g_hrv.flags & HRV_FLAG_LEAD_OFF),
                       bsqi_pct);
        }

        int n = snprintf(line, sizeof(line),
                         "%lu,%u,%d,%lu,%lu,%.2f,%.1f,%u,%u,%u,%u,%u,%u\n",
                         (unsigned long)r.t_ms,
                         (unsigned)r.ecg,
                         (int)r.ecg_f,
                         (unsigned long)red,      /* MAX30102 RED */
                         (unsigned long)ir,       /* MAX30102 IR  */
                         (double)r.bp,
                         (double)bpm_live,        /* UNGATED: the host gets
                                                     the raw detector output */
                         (unsigned)g_spo2,        /* 0 = not valid / no finger */
                         (unsigned)r.rr_ms,
                         (unsigned)g_hrv.flags,
                         (unsigned)g_sqi.score,
                         (unsigned)r.r_peak,
                         (unsigned)r.searchback);
        if (n > 0) tx_push(line, (uint32_t)n);

        /* Sweep the framebuffer, but ONLY while the DMA engine is not reading
           it. Skipping a column during a transfer costs one pixel of trace and
           is far cheaper than a torn frame or a spinning wait. */
        if (g_oled_ok && !OLED_IsBusy() && (++plot_ctr >= PLOT_DECIMATE))
        {
            plot_ctr = 0u;
            OLED_PushSample(ECGF_ToPlot((float32_t)r.ecg_f, g_cfg.ecg_gain));
        }
    }
    tx_kick();

    /* --- 2) Lead-off, every pass. Two GPIO reads, no bus traffic. OR'd with
       rail_stuck (updated above, once per drained sample) since a reference-
       lead loss saturates the ADC without ever asserting LO+/LO- - see that
       flag's comment for the hardware finding that motivated it.
       On the falling edge (was off, just reconnected) reset the HRV rolling
       windows before the flag itself clears: left alone, the 64-beat SDNN/
       pNN50 ring and the 320-beat spectral history still hold whatever
       beats (real or lead-off noise) sat in them before/during the
       disconnect, and both windows spend their next fill-up mixing that
       stale data with fresh beats. A 2026-07-18 recording showed the
       visible cost of not doing this: SDNN opened at ~400 ms (steady state
       40-70 ms) and HRV_FLAG_IRREGULAR stayed latched for ~20 s after a gap
       between sessions, purely because the ring hadn't flushed yet - see
       HRV_ResetWindow()'s comment in hrv.h. */
    const uint8_t cur_lead_off = lead_off_debounced() || rail_stuck;
    if (lead_off_prev && !cur_lead_off) HRV_ResetWindow(&g_hrv);
    lead_off_prev = cur_lead_off;
    HRV_SetLeadOff(&g_hrv, cur_lead_off);

    /* --- 3) LF/HF spectrum. Rate-limited to once per 30 s internally, and it
       refuses to answer until it holds ~100 s of tachogram. The 512-point
       rfft costs a few hundred microseconds; it happens twice a minute. ---- */
    (void)HRV_UpdateSpectral(&g_hrv, now);

    /* --- 4) Segment-level ML anomaly score (ml.h) - a third independent
       witness alongside HRV flags (RR timing) and SQI (signal trust), scoring
       beat MORPHOLOGY instead. Gated the same way: a full window buffered,
       g_ml.period_ms elapsed, and SQI good enough to trust the input. Costs
       single-digit milliseconds (see ML_Handle.infer_us) once per
       period_ms, never once per pass - see ml.h for why that's safe here.
       TELEMETRY ONLY for now: g_ml.flag is NOT consulted by alarm_label()
       yet, same as bSQI before it was trusted enough to gate BPM display. */
    if (ML_ShouldRun(&g_ml, now, g_sqi.score)) ML_Infer(&g_ml, now);

    /* --- 5) Poll the MAX30102 at ~100 Hz, tick-paced (NOT HAL_Delay). ------
       10 bytes at 400 kHz is ~0.25 ms of bus time. Deferred while an OLED
       frame is in flight: the sensor's 32-deep FIFO covers the slip. */
    if (g_max_ok && !OLED_IsBusy())
    {
        if ((now - last_ppg) >= PPG_PERIOD_MS)
        {
            last_ppg = now;

            uint32_t red_new, ir_new;
            const uint8_t rc = max30102_read_fifo(&red_new, &ir_new);

            if (rc == 0u)
            {
                g_ppg_red = red_new;
                g_ppg_ir  = ir_new;

                const uint8_t pct = spo2_update(&g_spo2_st, red_new, ir_new);
                if (pct != 0u)
                {
                    g_spo2    = pct;                 /* window produced a value */
                    g_spo2_ms = now;
                }
                else if ((now - g_spo2_ms) > SPO2_STALE_MS)
                {
                    g_spo2 = 0u;                      /* held value has expired */
                }
            }
            else if (rc == 1u)
            {
                g_max_ok = 0u;                       /* bus fault: stop polling */
            }
            /* rc == 2u: FIFO empty this tick; keep the previous values. */
        }
    }

    /* --- 6) Kick at most one DMA screen frame per OLED_FRAME_MS. -----------
       The BPM shown here is GATED by the signal-quality score: below the
       freeze threshold the last trustworthy value is held, and below the blank
       threshold the digits disappear entirely. A monitor that displays a
       confident 190 bpm because the patient scratched their chest is worse
       than one that displays nothing. */
    if (g_oled_ok && !OLED_IsBusy())
    {
        if ((now - last_frame) >= OLED_FRAME_MS)
        {
            last_frame = now;

            const float32_t bpm_shown = SQI_GateBPM(&g_sqi, bpm_live, now);
            OLED_SetHeader(bpm_shown, g_spo2, rr_display(), alarm_label());
            (void)OLED_FlushAsync();   /* a failed kick just skips one frame */
        }
    }

    /* --- 7) Periodic summary line for the host. Prefixed with '#' so a naive
       CSV parser skips it. LF/HF appear only once the spectrum is valid.
       snr=/sbq=/rrcv= are SQI_Update()'s other three sub-scores (sqi.h's
       s_snr/s_searchback/s_rrcv - "bsqi" was already here for s_bsqi). Added
       because none of the four had ever been individually recorded before:
       the composite score alone can't tell you WHICH piece of evidence
       tanked it, and s_snr (the highest-weighted, W_SNR=0.40 in sqi.c) had
       no telemetry at all - impossible to validate from a recording. Named
       "sbq"/"rrcv" instead of "sb"/"cv" to not collide with the n_searchback
       (sb=) and n_beats (beats=) counters already on this line. */
    if (g_hrv.valid && (now - last_hrv) >= HRV_LINE_MS)
    {
        last_hrv = now;
        char h[200];
        int n;

        if (g_hrv.f_valid)
        {
            n = snprintf(h, sizeof(h),
                "# HRV sdnn=%.1f rmssd=%.1f pnn50=%.1f meanRR=%.0f "
                "lf=%.1f hf=%.1f lf_hf=%.2f lfnu=%.0f "
                "sqi=%u snr=%u sbq=%u rrcv=%u bsqi=%u beats=%lu sb=%lu drops=%lu\n",
                (double)g_hrv.sdnn_ms, (double)g_hrv.rmssd_ms,
                (double)g_hrv.pnn50_pct, (double)g_hrv.mean_rr_ms,
                (double)g_hrv.lf_ms2, (double)g_hrv.hf_ms2,
                (double)g_hrv.lf_hf, (double)g_hrv.lf_nu,
                (unsigned)g_sqi.score, (unsigned)g_sqi.s_snr,
                (unsigned)g_sqi.s_searchback, (unsigned)g_sqi.s_rrcv,
                (unsigned)g_sqi.s_bsqi,
                (unsigned long)g_pt.n_beats,
                (unsigned long)g_pt.n_searchback,
                (unsigned long)s_drops);
        }
        else
        {
            n = snprintf(h, sizeof(h),
                "# HRV sdnn=%.1f rmssd=%.1f pnn50=%.1f meanRR=%.0f "
                "lf=- hf=- "
                "sqi=%u snr=%u sbq=%u rrcv=%u bsqi=%u beats=%lu sb=%lu drops=%lu\n",
                (double)g_hrv.sdnn_ms, (double)g_hrv.rmssd_ms,
                (double)g_hrv.pnn50_pct, (double)g_hrv.mean_rr_ms,
                (unsigned)g_sqi.score, (unsigned)g_sqi.s_snr,
                (unsigned)g_sqi.s_searchback, (unsigned)g_sqi.s_rrcv,
                (unsigned)g_sqi.s_bsqi,
                (unsigned long)g_pt.n_beats,
                (unsigned long)g_pt.n_searchback,
                (unsigned long)s_drops);
        }
        if (n > 0) tx_push(h, (uint32_t)n);
    }

    /* ML summary line, printed once per NEW inference (period_ms apart,
       not once per pass) - last_ml_line tracks g_ml.last_run_ms so this
       fires exactly once per result, same "once per event, not once per
       pass" shape as the HRV line above. */
    if (g_ml.have_result && g_ml.last_run_ms != last_ml_line)
    {
        last_ml_line = g_ml.last_run_ms;
        char ml_line[80];
        const int nm = snprintf(ml_line, sizeof(ml_line),
            "# ML p=%.3f flag=%u sqi=%u infer_us=%lu\n",
            (double)g_ml.p_abnormal, (unsigned)g_ml.flag,
            (unsigned)g_sqi.score, (unsigned long)g_ml.infer_us);
        if (nm > 0) tx_push(ml_line, (uint32_t)nm);
    }
}

/* ===========================================================================
 *  TIMING BUDGET  (why the 512-sample ring does not overflow)
 *  -------------------------------------------------------------------------
 *  Ring capacity   : 512 samples @ 1 kHz = 512 ms of slack.
 *
 *  Worst-case CPU per pass:
 *    - drain up to ~40 samples : ~40 x 6 us of snprintf            = 240 us
 *    - one PPG read (blocking) :                                   = 250 us
 *    - header render + flush kick:                                 = 250 us
 *  Under 1 ms. The 24 ms OLED frame occupies the I2C BUS, not the CPU.
 *
 *  Twice a minute, HRV_UpdateSpectral() adds a 512-point interpolation, a Hann
 *  window and one arm_rfft_fast_f32: a few hundred microseconds. It cannot
 *  cause a ring overflow even if it were ten times slower.
 *
 *  I2C bus duty   : OLED 24 ms / 30 ms = 80%, PPG 0.25 ms / 10 ms = 2.5%.
 *                   The PPG poll is deferred while a frame is in flight, so
 *                   the two never contend for the peripheral.
 *
 *  ISR budget     : Pan-Tompkins on an 8-sample block is < 30 us at 84 MHz.
 *                   Block period is 8 ms -> ~0.4% CPU. The ADC DMA stream sits
 *                   at NVIC priority 0 and preempts everything, so the 1 kHz
 *                   cadence is immune to whatever the main loop is doing.
 *                   ECGF_Step() (baseline HPF + 2-stage 50 Hz notch, added
 *                   after diagnosing bqrs.h against real recordings - see its
 *                   TUNING HISTORY) also runs here, once per sample: two more
 *                   small biquad stages, a few hundred ns each on the M4F
 *                   FPU. Negligible against the 8 ms block period; it does
 *                   not change the < 30 us figure in any way that matters.
 *
 *  If s_drops ever increments: raise OLED_FRAME_MS first, then PLOT_DECIMATE.
 * ========================================================================= */
