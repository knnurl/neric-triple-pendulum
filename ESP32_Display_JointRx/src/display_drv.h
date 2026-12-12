/**
 * display_drv.h — Waveshare ESP32-S3-Touch-LCD-4.3 driver glue for LVGL.
 *
 *  Uses Espressif's esp_lcd_panel_rgb (Arduino-ESP32 v3 / ESP-IDF 5) for the
 *  panel and esp_lcd_touch_gt911 (vendored in lib/) for touch.
 *
 *  Pin map from the board schematic's pin table (ESP32-S3-LCD-4.3), panel
 *  timings from Waveshare's ESP-IDF demo 08_lvgl_Porting. Backlight, LCD
 *  reset and touch reset are NOT GPIOs: they are outputs of the CH422G I/O
 *  expander on the touch I2C bus.
 */
#pragma once

#include <stdint.h>
#include <lvgl.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Display resolution */
#define DISPLAY_H_RES  800
#define DISPLAY_V_RES  480

/* ===== RGB LCD pins ===== */
#define LCD_PIN_PCLK   7
#define LCD_PIN_HSYNC  46
#define LCD_PIN_VSYNC  3
#define LCD_PIN_DE     5

/* RGB565 data lines, low to high bit of each colour: B0..B4, G0..G5, R0..R4.
 * They carry the panel's top bits (B3-B7, G2-G7, R3-R7 on the schematic). */
#define LCD_PIN_B0     14
#define LCD_PIN_B1     38
#define LCD_PIN_B2     18
#define LCD_PIN_B3     17
#define LCD_PIN_B4     10

#define LCD_PIN_G0     39
#define LCD_PIN_G1     0
#define LCD_PIN_G2     45
#define LCD_PIN_G3     48
#define LCD_PIN_G4     47
#define LCD_PIN_G5     21

#define LCD_PIN_R0     1
#define LCD_PIN_R1     2
#define LCD_PIN_R2     42
#define LCD_PIN_R3     41
#define LCD_PIN_R4     40

/* ===== I2C0: GT911 touch and the CH422G expander share it ===== */
#define TOUCH_I2C_SDA  8
#define TOUCH_I2C_SCL  9
#define TOUCH_INT_PIN  4      /* held low through reset to pick address 0x5D */
#define TOUCH_I2C_ADDR 0x5D

/* ===== CH422G: its I2C "addresses" are commands ===== */
#define CH422G_CMD_MODE  0x24  /* bit 0 = 1: IO0..IO7 are outputs */
#define CH422G_CMD_OUT   0x38  /* IO0..IO7 output levels */
#define EXIO_TP_RST      (1u << 1)  /* touch reset, active low */
#define EXIO_LCD_BL      (1u << 2)  /* DISP: backlight enable */
#define EXIO_LCD_RST     (1u << 3)  /* LCD reset, active low */
#define EXIO_SD_CS       (1u << 4)  /* TF card select, active low: keep high */
#define EXIO_USB_SEL     (1u << 5)  /* low: GPIO19/20 to the USB port (logs);
                                       high: to the CAN transceiver */

/* Init the CH422G, the LCD panel and the LVGL display driver. Allocates the
 * draw buffers in PSRAM. Returns 0 on success, non-zero on failure. */
int Display_Init(void);

/* Reset the GT911 and register the LVGL input device. Call after
 * Display_Init (which brings up I2C and the CH422G). */
int Touch_Init(void);

#ifdef __cplusplus
}
#endif
