/**
 ******************************************************************************
 * @file    joint_uart.h
 * @brief   USART6 receive from the cart receiver XIAO (M4): joints 2 + 3.
 *
 *  Pin:   PC7 = USART6_RX (AF7), pulled up. Nucleo-144: CN7 pin 11 (D21),
 *         also CN12 pin 19 [check against UM2408 / the board silkscreen].
 *         The receiver's TX (XIAO D6, GPIO21) goes here, plus GND. One way:
 *         nothing is sent back, PC6 stays free.
 *  Line:  JR_CART_UART_BAUD (2 Mbaud), 8N1. A 43-byte joint frame takes
 *         215 us on the wire (921600 on the display link: 467 us).
 *  DMA:   DMA1 Stream 2 circular into a 512-byte ring; idle-line and ring-wrap
 *         events are stamped with SharedClock_Us() in the ISR, so every
 *         frame's end time is known to a byte (esp_link.c does the same).
 *  Errors: any framing/noise/overrun error aborts DMA reception in the HAL;
 *         the RX task restarts it. The XIAO's ROM prints boot text on its TX
 *         at 115200 at every reset, so this happens at each receiver boot.
 *
 *  Set up here, not by CubeMX: the .ioc does not know USART6, PC7 or
 *  DMA1_Stream2. Leave them unassigned there (or add them with the same
 *  settings) so a regeneration does not hand them to something else.
 ******************************************************************************
 */
#ifndef JOINT_UART_H
#define JOINT_UART_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define JOINT_UART_RING_SIZE   512u

/* FreeRTOS task: sets up USART6 + DMA, then parses on every RX event. */
void JointUart_RxTask(void *argument);

/* From HAL_UARTEx_RxEventCallback / HAL_UART_ErrorCallback when
 * huart->Instance == USART6 (stm32h7xx_it.c). */
void JointUart_OnRxEventISR(uint16_t dma_pos);
void JointUart_OnErrorISR(void);

#ifdef __cplusplus
}
#endif

#endif /* JOINT_UART_H */
