/**
 ******************************************************************************
 * @file    oled_plotter.c
 * @brief   Patient-monitor display for a 128x64 SSD1306 OLED.
 *          Frame payload goes out over I2C DMA - see oled_plotter.h.
 ******************************************************************************
 */
#include "main.h"          /* pulls in stm32f4xx_hal.h + I2C_HandleTypeDef */
#include "oled_plotter.h"
#include <stdio.h>
#include <string.h>

/* Shared I2C bus (same handle app.c / CubeMX uses). */
extern I2C_HandleTypeDef hi2c1;

/* SSD1306 co-transmission control bytes (Mem_Write "memaddress" field). */
#define OLED_CTRL_CMD     0x00u   /* next bytes are commands       */
#define OLED_CTRL_DATA    0x40u   /* next bytes are GDDRAM data    */

/* First framebuffer page belonging to the plot region (header owns 0..1). */
#define PLOT_PAGE_FIRST   (OLED_HEADER_PAGES)   /* = 2 */

/* ===========================================================================
 *  5x7 font, ASCII 0x20 (space) .. 0x7E (tilde).
 *  Column-major: each byte is one pixel column, bit0 = top row, bit6 = row 6.
 *  95 glyphs x 5 bytes = 475 bytes of flash. const, so it never lands in RAM.
 * ========================================================================= */
static const uint8_t FONT5X7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /* ' '  */  {0x00,0x00,0x5F,0x00,0x00}, /* '!' */
    {0x00,0x07,0x00,0x07,0x00}, /* '"'  */  {0x14,0x7F,0x14,0x7F,0x14}, /* '#' */
    {0x24,0x2A,0x7F,0x2A,0x12}, /* '$'  */  {0x23,0x13,0x08,0x64,0x62}, /* '%' */
    {0x36,0x49,0x55,0x22,0x50}, /* '&'  */  {0x00,0x05,0x03,0x00,0x00}, /* '\''*/
    {0x00,0x1C,0x22,0x41,0x00}, /* '('  */  {0x00,0x41,0x22,0x1C,0x00}, /* ')' */
    {0x14,0x08,0x3E,0x08,0x14}, /* '*'  */  {0x08,0x08,0x3E,0x08,0x08}, /* '+' */
    {0x00,0x50,0x30,0x00,0x00}, /* ','  */  {0x08,0x08,0x08,0x08,0x08}, /* '-' */
    {0x00,0x60,0x60,0x00,0x00}, /* '.'  */  {0x20,0x10,0x08,0x04,0x02}, /* '/' */
    {0x3E,0x51,0x49,0x45,0x3E}, /* '0'  */  {0x00,0x42,0x7F,0x40,0x00}, /* '1' */
    {0x42,0x61,0x51,0x49,0x46}, /* '2'  */  {0x21,0x41,0x45,0x4B,0x31}, /* '3' */
    {0x18,0x14,0x12,0x7F,0x10}, /* '4'  */  {0x27,0x45,0x45,0x45,0x39}, /* '5' */
    {0x3C,0x4A,0x49,0x49,0x30}, /* '6'  */  {0x01,0x71,0x09,0x05,0x03}, /* '7' */
    {0x36,0x49,0x49,0x49,0x36}, /* '8'  */  {0x06,0x49,0x49,0x29,0x1E}, /* '9' */
    {0x00,0x36,0x36,0x00,0x00}, /* ':'  */  {0x00,0x56,0x36,0x00,0x00}, /* ';' */
    {0x08,0x14,0x22,0x41,0x00}, /* '<'  */  {0x14,0x14,0x14,0x14,0x14}, /* '=' */
    {0x00,0x41,0x22,0x14,0x08}, /* '>'  */  {0x02,0x01,0x51,0x09,0x06}, /* '?' */
    {0x32,0x49,0x79,0x41,0x3E}, /* '@'  */  {0x7E,0x11,0x11,0x11,0x7E}, /* 'A' */
    {0x7F,0x49,0x49,0x49,0x36}, /* 'B'  */  {0x3E,0x41,0x41,0x41,0x22}, /* 'C' */
    {0x7F,0x41,0x41,0x22,0x1C}, /* 'D'  */  {0x7F,0x49,0x49,0x49,0x41}, /* 'E' */
    {0x7F,0x09,0x09,0x09,0x01}, /* 'F'  */  {0x3E,0x41,0x49,0x49,0x7A}, /* 'G' */
    {0x7F,0x08,0x08,0x08,0x7F}, /* 'H'  */  {0x00,0x41,0x7F,0x41,0x00}, /* 'I' */
    {0x20,0x40,0x41,0x3F,0x01}, /* 'J'  */  {0x7F,0x08,0x14,0x22,0x41}, /* 'K' */
    {0x7F,0x40,0x40,0x40,0x40}, /* 'L'  */  {0x7F,0x02,0x0C,0x02,0x7F}, /* 'M' */
    {0x7F,0x04,0x08,0x10,0x7F}, /* 'N'  */  {0x3E,0x41,0x41,0x41,0x3E}, /* 'O' */
    {0x7F,0x09,0x09,0x09,0x06}, /* 'P'  */  {0x3E,0x41,0x51,0x21,0x5E}, /* 'Q' */
    {0x7F,0x09,0x19,0x29,0x46}, /* 'R'  */  {0x46,0x49,0x49,0x49,0x31}, /* 'S' */
    {0x01,0x01,0x7F,0x01,0x01}, /* 'T'  */  {0x3F,0x40,0x40,0x40,0x3F}, /* 'U' */
    {0x1F,0x20,0x40,0x20,0x1F}, /* 'V'  */  {0x3F,0x40,0x38,0x40,0x3F}, /* 'W' */
    {0x63,0x14,0x08,0x14,0x63}, /* 'X'  */  {0x07,0x08,0x70,0x08,0x07}, /* 'Y' */
    {0x61,0x51,0x49,0x45,0x43}, /* 'Z'  */  {0x00,0x7F,0x41,0x41,0x00}, /* '[' */
    {0x02,0x04,0x08,0x10,0x20}, /* '\\' */  {0x00,0x41,0x41,0x7F,0x00}, /* ']' */
    {0x04,0x02,0x01,0x02,0x04}, /* '^'  */  {0x40,0x40,0x40,0x40,0x40}, /* '_' */
    {0x00,0x01,0x02,0x04,0x00}, /* '`'  */  {0x20,0x54,0x54,0x54,0x78}, /* 'a' */
    {0x7F,0x48,0x44,0x44,0x38}, /* 'b'  */  {0x38,0x44,0x44,0x44,0x20}, /* 'c' */
    {0x38,0x44,0x44,0x48,0x7F}, /* 'd'  */  {0x38,0x54,0x54,0x54,0x18}, /* 'e' */
    {0x08,0x7E,0x09,0x01,0x02}, /* 'f'  */  {0x0C,0x52,0x52,0x52,0x3E}, /* 'g' */
    {0x7F,0x08,0x04,0x04,0x78}, /* 'h'  */  {0x00,0x44,0x7D,0x40,0x00}, /* 'i' */
    {0x20,0x40,0x44,0x3D,0x00}, /* 'j'  */  {0x7F,0x10,0x28,0x44,0x00}, /* 'k' */
    {0x00,0x41,0x7F,0x40,0x00}, /* 'l'  */  {0x7C,0x04,0x18,0x04,0x78}, /* 'm' */
    {0x7C,0x08,0x04,0x04,0x78}, /* 'n'  */  {0x38,0x44,0x44,0x44,0x38}, /* 'o' */
    {0x7C,0x14,0x14,0x14,0x08}, /* 'p'  */  {0x08,0x14,0x14,0x18,0x7C}, /* 'q' */
    {0x7C,0x08,0x04,0x04,0x08}, /* 'r'  */  {0x48,0x54,0x54,0x54,0x20}, /* 's' */
    {0x04,0x3F,0x44,0x40,0x20}, /* 't'  */  {0x3C,0x40,0x40,0x20,0x7C}, /* 'u' */
    {0x1C,0x20,0x40,0x20,0x1C}, /* 'v'  */  {0x3C,0x40,0x30,0x40,0x3C}, /* 'w' */
    {0x44,0x28,0x10,0x28,0x44}, /* 'x'  */  {0x0C,0x50,0x50,0x50,0x3C}, /* 'y' */
    {0x44,0x64,0x54,0x4C,0x44}, /* 'z'  */  {0x00,0x08,0x36,0x41,0x00}, /* '{' */
    {0x00,0x00,0x7F,0x00,0x00}, /* '|'  */  {0x00,0x41,0x36,0x08,0x00}, /* '}' */
    {0x08,0x04,0x08,0x10,0x08}  /* '~'  */
};

/* ---- Local state ---------------------------------------------------------
 * oled_buffer : the 1024-byte framebuffer streamed to GDDRAM.
 * ecg_history : last plotted y for every column (kept for future redraws).
 * sweep_x     : current write column (advances left->right, wraps at 128).
 * prev_y      : y of the previous plotted column (for the connecting line).
 * dma_busy    : 1 while DMA1_Stream7 is reading oled_buffer.
 * ------------------------------------------------------------------------ */
static uint8_t          oled_buffer[OLED_FB_SIZE];
static uint8_t          ecg_history[OLED_WIDTH];
static uint8_t          sweep_x = 0u;
static uint8_t          prev_y  = OLED_PLOT_TOP + (OLED_PLOT_H / 2u);
static volatile uint8_t dma_busy = 0u;

/* Tick at which the in-flight frame was armed, for the stuck-bus watchdog. */
static volatile uint32_t dma_start_ms = 0u;

/* 5x the nominal 24 ms frame time. Long enough that a merely slow frame is
   never aborted, short enough that a wedged bus is caught within one blink. */
#define OLED_TX_TIMEOUT_MS  120u

/* ==========================================================================
 * Low-level I2C helpers.
 * ======================================================================== */

/* Send a single command byte (blocking, 1 byte, ~30 us at 400 kHz). */
static uint8_t oled_cmd(uint8_t c)
{
    return (HAL_I2C_Mem_Write(&hi2c1, OLED_I2C_ADDR, OLED_CTRL_CMD, 1,
                              &c, 1, 20) == HAL_OK) ? 0u : 1u;
}

/* Point the controller at the full window (col 0..127, page 0..7) so the
   horizontal-addressing auto-increment wraps the whole panel in one payload. */
static uint8_t oled_set_window(void)
{
    if (oled_cmd(0x21)) return 1u;   /* set column address */
    if (oled_cmd(0x00)) return 1u;   /*   start = 0        */
    if (oled_cmd(0x7F)) return 1u;   /*   end   = 127      */
    if (oled_cmd(0x22)) return 1u;   /* set page address   */
    if (oled_cmd(0x00)) return 1u;   /*   start = 0        */
    if (oled_cmd(0x07)) return 1u;   /*   end   = 7        */
    return 0u;
}

/* Blocking full-frame write. Only used during OLED_Init(), where the 1 kHz
   acquisition chain has not been started yet. */
static uint8_t oled_flush_blocking(void)
{
    if (oled_set_window()) return 1u;
    return (HAL_I2C_Mem_Write(&hi2c1, OLED_I2C_ADDR, OLED_CTRL_DATA, 1,
                              oled_buffer, OLED_FB_SIZE, 100) == HAL_OK)
           ? 0u : 1u;
}

/* ==========================================================================
 * Framebuffer primitives.
 * ======================================================================== */

/* Set/clear a single pixel. y = 0 is the top row. */
static inline void fb_set_pixel(uint8_t x, uint8_t y, uint8_t on)
{
    if (x >= OLED_WIDTH || y >= OLED_HEIGHT) return;
    const uint16_t idx  = x + (uint16_t)(y >> 3) * OLED_WIDTH; /* page = y/8 */
    const uint8_t  mask = (uint8_t)(1u << (y & 7u));           /* bit  = y%8 */
    if (on) oled_buffer[idx] |=  mask;
    else    oled_buffer[idx] &= (uint8_t)~mask;
}

/* Erase one column of the PLOT region only. Pages 0..1 (the header text) are
   left untouched, so the sweep cursor can never chew through the labels. */
static inline void fb_clear_plot_col(uint8_t x)
{
    if (x >= OLED_WIDTH) return;
    for (uint8_t p = PLOT_PAGE_FIRST; p < OLED_PAGES; ++p)
        oled_buffer[x + (uint16_t)p * OLED_WIDTH] = 0x00u;
}

/* Erase the whole header band (pages 0..1). */
static inline void fb_clear_header(void)
{
    memset(oled_buffer, 0x00, (size_t)OLED_HEADER_PAGES * OLED_WIDTH);
}

/* Vertical line fill between y0 and y1 at column x - the segment that joins
   this sample to the previous one. Degenerate (dx = 0) Bresenham case. */
static void fb_vline(uint8_t x, uint8_t y0, uint8_t y1)
{
    uint8_t lo = (y0 < y1) ? y0 : y1;
    uint8_t hi = (y0 < y1) ? y1 : y0;
    for (uint8_t y = lo; y <= hi; ++y)
        fb_set_pixel(x, y, 1u);
}

/**
 * Map a 12-bit ECG count (0..4095) into the PLOT band only.
 *
 * (val * 3) >> 8  ==  (val * 48) / 4096, exact in integer arithmetic and with
 * no division. For val = 4095 this yields 47, so y = 16 = OLED_PLOT_TOP; for
 * val = 0 it yields 0, so y = 63 = OLED_PLOT_BOT. The y axis stays inverted:
 * a larger ECG value sits higher on screen.
 */
static inline uint8_t ecg_to_y(uint16_t ecg_plot)
{
    if (ecg_plot > 4095u) ecg_plot = 4095u;      /* clamp to 12-bit range */
    const uint8_t off = (uint8_t)(((uint32_t)ecg_plot * 3u) >> 8);  /* 0..47 */
    return (uint8_t)(OLED_PLOT_BOT - off);       /* 63..16 */
}

/* ==========================================================================
 * Text rendering.
 * ======================================================================== */

/* Draw one 5x7 glyph with its top-left corner at (x, y). */
static void fb_draw_char(uint8_t x, uint8_t y, char c)
{
    if ((uint8_t)c < 0x20u || (uint8_t)c > 0x7Eu) c = ' ';
    const uint8_t *glyph = FONT5X7[(uint8_t)c - 0x20u];

    for (uint8_t col = 0u; col < OLED_FONT_W; ++col)
    {
        const uint8_t bits = glyph[col];
        for (uint8_t row = 0u; row < OLED_FONT_H; ++row)
            if (bits & (1u << row))
                fb_set_pixel((uint8_t)(x + col), (uint8_t)(y + row), 1u);
    }
}

void OLED_DrawString(uint8_t x, uint8_t y, const char *s)
{
    while (*s != '\0')
    {
        if (x + OLED_FONT_W > OLED_WIDTH) break;   /* clip at the right edge */
        fb_draw_char(x, y, *s++);
        x = (uint8_t)(x + OLED_CHAR_PITCH);
    }
}

void OLED_SetHeader(float bpm, uint8_t spo2_pct, uint16_t rr_ms,
                    const char *alarm)
{
    char l0[OLED_COLS + 1u];
    char l1[OLED_COLS + 1u];

    fb_clear_header();   /* only pages 0..1; the ECG trace below survives */

    /* Line 0: heart rate and saturation. "--" until each metric is valid.
       21 chars max at 6 px pitch = 126 px, so this always fits in 128. */
    if (bpm > 0.0f && spo2_pct > 0u)
        snprintf(l0, sizeof(l0), "BPM:%-3u SpO2:%u%%",
                 (unsigned)(bpm + 0.5f), (unsigned)spo2_pct);
    else if (bpm > 0.0f)
        snprintf(l0, sizeof(l0), "BPM:%-3u SpO2:--", (unsigned)(bpm + 0.5f));
    else if (spo2_pct > 0u)
        snprintf(l0, sizeof(l0), "BPM:--  SpO2:%u%%", (unsigned)spo2_pct);
    else
        snprintf(l0, sizeof(l0), "BPM:--  SpO2:--");

    /* Line 1: R-R interval on the left, alarm label right-aligned. Building
       it with a computed pad width keeps it to one snprintf and one pass. */
    char rr_txt[12];
    if (rr_ms > 0u) snprintf(rr_txt, sizeof(rr_txt), "RR:%ums", (unsigned)rr_ms);
    else            snprintf(rr_txt, sizeof(rr_txt), "RR:--");

    if (alarm != NULL && alarm[0] != '\0')
    {
        const int rr_len = (int)strlen(rr_txt);
        const int al_len = (int)strlen(alarm);
        int pad = (int)OLED_COLS - rr_len - al_len;
        if (pad < 1) pad = 1;                       /* always one space */
        snprintf(l1, sizeof(l1), "%s%*s%s", rr_txt, pad, "", alarm);
    }
    else
    {
        snprintf(l1, sizeof(l1), "%s", rr_txt);
    }

    OLED_DrawString(0u, 0u, l0);   /* rows 0..6  */
    OLED_DrawString(0u, 8u, l1);   /* rows 8..14 */
}

/* ==========================================================================
 * Public API.
 * ======================================================================== */

uint8_t OLED_Init(void)
{
    /* Panel needs a moment after power-up before it accepts commands.
       This is the ONLY HAL_Delay in the display path, and it runs before the
       ADC/TIM2 chain is started. */
    HAL_Delay(100);

    static const uint8_t init_seq[] = {
        0xAE,             /* display OFF                             */
        0xD5, 0x80,       /* clock divide / osc freq                 */
        0xA8, 0x3F,       /* multiplex ratio = 63 (64 rows)          */
        0xD3, 0x00,       /* display offset = 0                      */
        0x40,             /* start line = 0                          */
        0x8D, 0x14,       /* charge pump ON (internal Vcc)           */
        0x20, 0x00,       /* memory addressing mode = horizontal     */
        0xA1,             /* segment remap (col 127 -> SEG0)         */
        0xC8,             /* COM scan direction remapped (flip vert) */
        0xDA, 0x12,       /* COM pins hardware config                */
        0x81, 0xCF,       /* contrast                                */
        0xD9, 0xF1,       /* pre-charge period                       */
        0xDB, 0x40,       /* VCOMH deselect level                    */
        0xA4,             /* resume to RAM content (normal)          */
        0xA6,             /* non-inverted display                    */
        0xAF              /* display ON                              */
    };

    for (uint32_t i = 0u; i < sizeof(init_seq); ++i)
        if (oled_cmd(init_seq[i])) return 1u;

    dma_busy = 0u;
    OLED_Clear(1u);
    return 0u;
}

void OLED_Clear(uint8_t flush)
{
    const uint8_t mid = OLED_PLOT_TOP + (OLED_PLOT_H / 2u);

    memset(oled_buffer, 0x00, sizeof(oled_buffer));
    for (uint8_t x = 0u; x < OLED_WIDTH; ++x)
        ecg_history[x] = mid;
    sweep_x = 0u;
    prev_y  = mid;

    if (flush) (void)oled_flush_blocking();
}

void OLED_PushSample(uint16_t ecg_plot)
{
    const uint8_t y = ecg_to_y(ecg_plot);

    /* 1) Wipe the plot portion of the column we are about to (re)draw. */
    fb_clear_plot_col(sweep_x);

    /* 2) Blanking gap ahead of the cursor (bedside-monitor look). */
    for (uint8_t g = 1u; g <= 3u; ++g)
        fb_clear_plot_col((uint8_t)((sweep_x + g) % OLED_WIDTH));

    /* 3) Join to the previous column. No stray line at the wrap point. */
    if (sweep_x == 0u) fb_set_pixel(sweep_x, y, 1u);
    else               fb_vline(sweep_x, prev_y, y);

    /* 4) Advance. Pure RAM work - no I2C. */
    ecg_history[sweep_x] = y;
    prev_y  = y;
    sweep_x = (uint8_t)((sweep_x + 1u) % OLED_WIDTH);
}

uint8_t OLED_IsBusy(void)
{
    return dma_busy;
}

uint8_t OLED_FlushAsync(void)
{
    if (dma_busy) return 1u;                 /* frame still going out */

    /* Six 1-byte commands, still synchronous. At 400 kHz each costs ~30 us
       including addressing and ACKs: ~0.2 ms total, versus the ~24 ms the
       payload used to block for. Keeping them blocking avoids a fiddly
       command/data state machine for no measurable gain. */
    if (oled_set_window()) return 1u;

    dma_busy     = 1u;
    dma_start_ms = HAL_GetTick();

    if (HAL_I2C_Mem_Write_DMA(&hi2c1, OLED_I2C_ADDR, OLED_CTRL_DATA, 1,
                              oled_buffer, OLED_FB_SIZE) != HAL_OK)
    {
        dma_busy = 0u;
        return 1u;
    }
    return 0u;
}

void OLED_NotifyTxCplt(void)
{
    dma_busy = 0u;
}

void OLED_NotifyError(void)
{
    dma_busy = 0u;
}

uint8_t OLED_Service(uint32_t now)
{
    if (!dma_busy) return 0u;
    if ((now - dma_start_ms) < OLED_TX_TIMEOUT_MS) return 0u;

    /* Wedged. Tear the peripheral down and rebuild it: HAL_I2C_DeInit() calls
       HAL_I2C_MspDeInit(), which releases DMA1_Stream7 and the NVIC lines;
       HAL_I2C_Init() re-runs MspInit and re-arms them. Costs ~1 ms and only
       ever runs on a fault, so the price is irrelevant.

       This does NOT clock out a stuck slave. If SDA is being held low by the
       OLED itself, the caller must re-run OLED_Init() (which issues a fresh
       START) or, in the pathological case, toggle SCL nine times manually. */
    (void)HAL_I2C_DeInit(&hi2c1);
    (void)HAL_I2C_Init(&hi2c1);

    dma_busy = 0u;
    return 1u;
}
