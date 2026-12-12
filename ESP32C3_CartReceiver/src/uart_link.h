/**
 * uart_link.h: the cart receiver's one-way UART to the STM32.
 *
 *  Only what joint_rx.cpp (shared with the display) needs: send a joints
 *  frame. esp_link framing (sync AA 55, type, length, payload, CRC-8 Maxim)
 *  at JR_CART_UART_BAUD, TX only, into the STM32's USART6 RX (PC7).
 */
#pragma once

#include <stdint.h>
#include <sys/cdefs.h>   /* newlib maps _Static_assert to static_assert in C++ */
#include "esp_link_proto.h"
#include "joint_radio_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

void UartLink_Begin(int8_t tx_pin);
int  UartLink_SendJoints(const JrForward_t *f);   /* safe from any task */

#ifdef __cplusplus
}
#endif
