/**
 * main.cpp: base receiver (Seeed XIAO ESP32C3 beside the Nucleo, on the fixed
 * base at the motor end).
 *
 *  Hears the link 2 node's ESP-NOW broadcast (joints 2 + 3, 1 kHz) and
 *  forwards every packet to the STM32 as esp_link frame 0x30, one way, at
 *  2 Mbaud: XIAO D6 (GPIO21, TX) -> STM32 PC7 (USART6 RX, M4 joint_uart.c).
 *  The receive logic is joint_rx.cpp, byte-identical with the display's:
 *  node MAC pin, duplicate and restart handling, link statistics.
 *
 *  USB serial: one "jr ..." status line a second (losses, outages, gaps,
 *  delivery jitter, RSSI, foreign packets, forward drops).
 *
 *  Power: XIAO 5V pin from the Nucleo's 5 V, GND common. Disconnect that 5 V
 *  wire before plugging the XIAO's USB in.
 */
#include <Arduino.h>
#include "joint_rx.h"
#include "uart_link.h"

static constexpr int8_t kPinTx = 21;   /* D6, labelled TX on the XIAO */

#if !JOINT_FORWARD_TO_STM32
#error "The base receiver exists to forward: build with -DJOINT_FORWARD_TO_STM32=1 (platformio.ini)"
#endif

void setup()
{
    Serial.begin(115200);
    delay(300);
    Serial.println("\n--- Base receiver (XIAO ESP32C3): joints 2 + 3 -> STM32 USART6 ---");
    UartLink_Begin(kPinTx);
    Serial.printf("UART out on GPIO%d (D6) at %lu baud, one way\n", kPinTx,
                  (unsigned long)JR_CART_UART_BAUD);
    JointRx_Begin();
}

void loop()
{
    static uint32_t next_ms = millis() + 1000;
    if ((int32_t)(millis() - next_ms) >= 0) {
        next_ms = millis() + 1000;
        JointRx_EverySecond();
    }
    delay(20);
}
