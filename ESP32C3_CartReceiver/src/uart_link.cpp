/**
 * uart_link.cpp: the cart receiver's one-way UART to the STM32 (see .h).
 */
#include "uart_link.h"
#include <Arduino.h>
#include <HardwareSerial.h>
#include <string.h>

static HardwareSerial s_uart(1);

void UartLink_Begin(int8_t tx_pin)
{
    /* RX pin -1: one way. 2 Mbaud is exact on the C3 (80 MHz / 40). */
    s_uart.begin(JR_CART_UART_BAUD, SERIAL_8N1, -1, tx_pin);
}

int UartLink_SendJoints(const JrForward_t *f)
{
    uint8_t buf[ESPLINK_OVERHEAD + sizeof(JrForward_t)];
    const uint8_t len = (uint8_t)sizeof(JrForward_t);
    buf[0] = ESPLINK_SYNC0;
    buf[1] = ESPLINK_SYNC1;
    buf[2] = ESPLINK_TYPE_JOINTS;
    buf[3] = len;
    memcpy(&buf[4], f, len);
    buf[4 + len] = esplink_crc8(&buf[2], (size_t)(2u + len));   /* type, len, payload */
    /* One write() = one frame: the core's UART mutex keeps it whole. */
    return (s_uart.write(buf, sizeof(buf)) == sizeof(buf)) ? 0 : -1;
}
