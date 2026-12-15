/**
 * main.cpp — Waveshare ESP32-S3-Touch-LCD-4.3 firmware entry.
 *
 *  Subsystems:
 *      1. UART link to STM32 (uart_link.cpp)
 *      2. LVGL UI (ui.cpp)
 *      3. Waveshare RGB panel + GT911 touch (display_drv.cpp)
 *      4. ESP-NOW receiver for joints 2 and 3 from the link 2 node
 *         (joint_rx.cpp); radio on core 0, this loop and LVGL on core 1
 *
 *  Wiring to STM32 (README.md, "Wiring to STM32"). This board has no free
 *  UART header, so:
 *      ESP32 TX = GPIO43 (UART0 TX pin, through R97 499R to the CH343)
 *          -> wire soldered on R97, the CH343 side -> STM32 PD6 (USART2_RX)
 *      ESP32 RX = GPIO6 (Sensor AD header J6 pin 3)
 *          <- 1k series resistor <- STM32 PD5 (USART2_TX)
 *      GND: J6 pin 2 <-> STM32 GND
 *  The soldered wire only listens, so flashing through the "UART" USB-C
 *  port still works with the STM32 attached.
 *
 *  IMPORTANT: GPIO 17 and GPIO 18 on this board are LCD blue-data pins.
 *  Do NOT change UART pins back to "default" 17/18 — the display will
 *  glitch.
 */

#include <Arduino.h>
#include <lvgl.h>

#include "uart_link.h"
#include "ui.h"
#include "display_drv.h"
#include "joint_rx.h"

/* ============================================================
 *  UART pin assignments to STM32
 * ============================================================ */
static constexpr int8_t UART_RX_PIN = 6;    /* J6 pin 3 <- STM32 PD5 (USART2_TX) */
static constexpr int8_t UART_TX_PIN = 43;   /* R97 tap  -> STM32 PD6 (USART2_RX) */

static uint32_t s_last_lv_tick   = 0;
static uint32_t s_last_ui_update = 0;
static uint32_t s_last_ack_seq   = 0xFFFFFFFFu;
static uint32_t s_next_jr_log_ms = 0;

/* ============================================================
 *  setup / loop
 * ============================================================ */
void setup(void)
{
    Serial.begin(115200);
    delay(200);
    Serial.println("\n--- ESP32 Pendulum Display boot ---");

    /* 1. UART to STM32 first — so we don't lose telemetry frames during
     *    the (slow) display init. The HardwareSerial RX is buffered. */
    UartLink_Begin(UART_RX_PIN, UART_TX_PIN);
    Serial.println("UART link up (TX GPIO43 via R97, RX GPIO6 on J6, 921600).");

    /* 2. Joints 2 + 3 radio BEFORE the display: Wi-Fi start-up writes to flash
     *    (radio calibration, settings), and while flash is written the PSRAM
     *    frame buffer is unreachable. With the RGB panel already running, its
     *    bounce-buffer interrupt then panics ("Cache disabled but cached memory
     *    region accessed"); seen on the board 2026-12-15. */
    JointRx_Begin();

    /* 3. LVGL core */
    lv_init();

    /* 4. Display + touch via esp_lcd panel driver */
    if (Display_Init() != 0) {
        Serial.println("FATAL: Display_Init failed — check LCD pin map");
        while (true) { delay(1000); }
    }
    if (Touch_Init() != 0) {
        Serial.println("WARN: Touch_Init failed — continuing without touch");
        /* not fatal — UI still renders, just no input */
    }

    /* 5. Build the UI */
    Ui_Init();
    Serial.println("UI initialised. Awaiting telemetry...");

    s_next_jr_log_ms = millis() + 1000;
}

void loop(void)
{
    /* Drain UART, dispatch frames into uart_link state */
    UartLink_Poll();

    /* LVGL tick + handler */
    uint32_t now = millis();
    if (now - s_last_lv_tick > 5) {
        lv_tick_inc(now - s_last_lv_tick);
        s_last_lv_tick = now;
    }
    lv_timer_handler();

    /* Refresh telemetry-bound widgets at ~30 Hz */
    if (now - s_last_ui_update > 33) {
        s_last_ui_update = now;
        Ui_UpdateTelemetry(UartLink_LastTelemetry(), now);

        uint32_t aseq = UartLink_LastAckSeq();
        if (aseq != s_last_ack_seq) {
            s_last_ack_seq = aseq;
            Ui_SetAckStatus(UartLink_LastAckStatus(), aseq);
        }

        JointRxView jv;
        JointRx_GetView(&jv);
        Ui_UpdateJoints(&jv);
    }

    /* Joint radio statistics: one log line a second. */
    if ((int32_t)(now - s_next_jr_log_ms) >= 0) {
        s_next_jr_log_ms += 1000;
        JointRx_EverySecond();
    }
}
