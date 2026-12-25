/**
 ******************************************************************************
 * @file    oled_plotter.h
 * @brief   Patient-monitor style display for a 128x64 SSD1306 OLED.
 *
 * Screen layout (split):
 *
 *   y =  0 .. 15   HEADER  (pages 0-1) : two lines of 5x7 text
 *                            line 0 -> "BPM:72  SpO2:98%"
 *                            line 1 -> "RR:833ms   TACHY"
 *   y = 16 .. 63   PLOT    (pages 2-7) : sweeping ECG trace, 48 px tall
 *
 * Design:
 *   - 1024-byte framebuffer (128 cols x 8 pages, 1 byte = 8 vertical pixels).
 *   - A 128-entry y-history so each column "remembers" its last plotted point;
 *     consecutive columns are joined with a vertical line fill so the trace is
 *     never a cloud of disconnected dots.
 *   - A left-to-right sweep cursor (like a real bedside monitor): the newest
 *     sample overwrites the oldest column, leaving a small blanking gap in
 *     front of the cursor so the "now" position is visible.
 *   - Column erase is confined to the PLOT pages, so the sweep can never wipe
 *     the header text.
 *
 * NON-BLOCKING FLUSH (this is the important change)
 * -------------------------------------------------
 * The old OLED_PlotECG() burst-wrote 1024 bytes with HAL_I2C_Mem_Write, a
 * BLOCKING call: ~24 ms at 400 kHz, ~90 ms at 100 kHz. That parked the main
 * loop for most of a frame period while ADC samples piled up in the SPSC ring.
 *
 * OLED_FlushAsync() hands the 1024-byte payload to DMA1_Stream7 and returns
 * immediately. The main loop keeps draining the ring and streaming CSV while
 * the panel updates in the background. Completion arrives on the I2C1_EV
 * interrupt, which must sit at a LOWER priority than the ADC DMA stream.
 *
 * Ownership contract for the framebuffer:
 *   While OLED_IsBusy() returns non-zero, the DMA engine is reading
 *   oled_buffer. Do NOT call OLED_PushSample / OLED_SetHeader / OLED_Clear in
 *   that window - you would be racing the transfer. Check OLED_IsBusy() first.
 *
 * All I2C traffic uses the shared hi2c1 handle (PB8 = SCL, PB9 = SDA).
 ******************************************************************************
 */
#ifndef OLED_PLOTTER_H
#define OLED_PLOTTER_H

#include <stdint.h>

/* ---- SSD1306 geometry ---- */
#define OLED_WIDTH        128u
#define OLED_HEIGHT       64u
#define OLED_PAGES        (OLED_HEIGHT / 8u)          /* 8 pages             */
#define OLED_FB_SIZE      (OLED_WIDTH * OLED_PAGES)   /* 1024 bytes          */

/* ---- Split-screen regions ---- */
#define OLED_HEADER_H     16u                         /* text band height    */
#define OLED_PLOT_TOP     OLED_HEADER_H               /* first plot row = 16 */
#define OLED_PLOT_BOT     (OLED_HEIGHT - 1u)          /* last  plot row = 63 */
#define OLED_PLOT_H       (OLED_HEIGHT - OLED_HEADER_H)  /* 48 px            */
#define OLED_HEADER_PAGES (OLED_HEADER_H / 8u)        /* pages 0..1          */

/* ---- Font metrics (5x7 glyph + 1 px advance = 6 px pitch) ---- */
#define OLED_FONT_W       5u
#define OLED_FONT_H       7u
#define OLED_CHAR_PITCH   (OLED_FONT_W + 1u)          /* 6 px                */
#define OLED_COLS         (OLED_WIDTH / OLED_CHAR_PITCH)  /* 21 chars/line   */

/* 8-bit I2C address (7-bit 0x3C << 1). */
#define OLED_I2C_ADDR     0x78u

/**
 * @brief  Initialise the SSD1306 panel and clear the local framebuffer.
 * @retval 0 on success, non-zero on I2C failure.
 * @note   Blocking. Call from APP_Init(), before the 1 kHz chain starts.
 */
uint8_t OLED_Init(void);

/**
 * @brief  Draw a NUL-terminated string into the framebuffer at (x, y).
 *         Renders ASCII 0x20..0x7E; unknown codepoints become blanks.
 *         Does NOT flush - the caller batches drawing, then flushes once.
 */
void OLED_DrawString(uint8_t x, uint8_t y, const char *s);

/**
 * @brief  Rewrite the two-line header band from live vitals. Clears pages 0-1
 *         first, so it is safe to call every frame. Does NOT flush.
 * @param  bpm       heart rate; pass <= 0 to display "--"
 * @param  spo2_pct  oxygen saturation in percent; pass 0 to display "--"
 * @param  rr_ms     R-R interval in ms; pass 0 to display "--"
 * @param  alarm     short right-aligned label ("TACHY", "LEAD OFF"); NULL/"" hides it
 */
void OLED_SetHeader(float bpm, uint8_t spo2_pct, uint16_t rr_ms,
                    const char *alarm);

/**
 * @brief  Advance the sweep by one column WITHOUT touching I2C.
 * @param  ecg_plot  0..4095 scaled ECG value (see ECGF_ToPlot)
 */
void OLED_PushSample(uint16_t ecg_plot);

/**
 * @brief  Start a non-blocking, DMA-backed burst of the whole framebuffer.
 * @retval 0 = transfer started, 1 = busy or I2C error (frame skipped)
 * @note   Returns in ~0.3 ms (the six window-setup command bytes are still
 *         sent synchronously; they are 1 byte each). The 1024-byte payload
 *         goes out on DMA. Poll OLED_IsBusy() before touching the buffer.
 */
uint8_t OLED_FlushAsync(void);

/** @brief Non-zero while a DMA frame is in flight. */
uint8_t OLED_IsBusy(void);

/** @brief Call from HAL_I2C_MemTxCpltCallback for hi2c1. */
void OLED_NotifyTxCplt(void);

/** @brief Call from HAL_I2C_ErrorCallback for hi2c1. */
void OLED_NotifyError(void);

/**
 * @brief  Recover a DMA frame that never completed.
 * @param  now  HAL_GetTick()
 * @retval 1 if a wedged transfer was torn down and the bus rebuilt, else 0.
 *
 * A healthy 1024-byte frame at 400 kHz finishes in ~24 ms. Past the timeout,
 * NEITHER the completion interrupt NOR the error interrupt is ever going to
 * arrive: a slave holding SDA low mid-byte (classic after an MCU reset that
 * interrupted a read) simply makes the peripheral wait forever. Nothing clears
 * dma_busy, OLED_IsBusy() latches true, and because app.c gates BOTH the
 * screen and the PPG poll behind that flag, the whole display path dies quietly.
 *
 * Call once per main-loop pass.
 */
uint8_t OLED_Service(uint32_t now);

/**
 * @brief  Clear the whole framebuffer and reset the sweep cursor.
 * @param  flush  if non-zero, also push the cleared buffer (BLOCKING).
 * @note   Only use flush=1 during init.
 */
void OLED_Clear(uint8_t flush);

#endif /* OLED_PLOTTER_H */
