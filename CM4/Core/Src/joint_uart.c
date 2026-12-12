/**
 ******************************************************************************
 * @file    joint_uart.c
 * @brief   USART6 receive from the cart receiver XIAO. See joint_uart.h.
 ******************************************************************************
 */
#include "joint_uart.h"
#include "joint_uart_rx.h"
#include "joint_radio_proto.h"
#include "esp_link_proto.h"
#include "joint_link.h"
#include "shared_clock.h"
#include "main.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"

/* One byte (start + 8 data + stop) at JR_CART_UART_BAUD, in ns: 5000. */
#define BYTE_NS   ((uint32_t)((10ull * 1000000000ull + JR_CART_UART_BAUD / 2u) / JR_CART_UART_BAUD))

static UART_HandleTypeDef s_huart;
static DMA_HandleTypeDef  s_hdma;
static uint8_t            s_ring[JOINT_UART_RING_SIZE];
static uint16_t           s_tail;
static TaskHandle_t       s_task;
static volatile uint8_t   s_restart;
static uint32_t           s_uart_err;

/* RX events (idle line or ring wrap) logged by the ISR, drained by the task. */
#define EVT_FIFO 8u
static volatile struct { uint32_t t_us; uint16_t head; uint8_t idle; } s_evt[EVT_FIFO];
static volatile uint32_t s_evt_w;
static uint32_t          s_evt_r;
static uint32_t          s_evt_overflow;

/* ---- Interrupt vectors (not in stm32h7xx_it.c: CubeMX doesn't know USART6) */
void USART6_IRQHandler(void)       { HAL_UART_IRQHandler(&s_huart); }
void DMA1_Stream2_IRQHandler(void) { HAL_DMA_IRQHandler(&s_hdma); }

static void wake_task_from_isr(void)
{
    BaseType_t hpw = pdFALSE;
    if (s_task) {
        vTaskNotifyGiveFromISR(s_task, &hpw);
        portYIELD_FROM_ISR(hpw);
    }
}

void JointUart_OnRxEventISR(uint16_t dma_pos)
{
    uint32_t w = s_evt_w;
    s_evt[w % EVT_FIFO].t_us = SharedClock_Us();
    s_evt[w % EVT_FIFO].head = (uint16_t)(dma_pos % JOINT_UART_RING_SIZE);
    s_evt[w % EVT_FIFO].idle =
        (HAL_UARTEx_GetRxEventType(&s_huart) == HAL_UART_RXEVENT_IDLE) ? 1u : 0u;
    s_evt_w = w + 1u;
    wake_task_from_isr();
}

void JointUart_OnErrorISR(void)
{
    s_uart_err++;
    s_restart = 1u;
    wake_task_from_isr();
}

/* ---- Set-up --------------------------------------------------------------- */
static void hw_init(void)
{
    RCC_PeriphCLKInitTypeDef clk = {0};
    clk.PeriphClockSelection = RCC_PERIPHCLK_USART16;
    clk.Usart16ClockSelection = RCC_USART16CLKSOURCE_D2PCLK2;   /* 100 MHz: BRR 50 */
    (void)HAL_RCCEx_PeriphCLKConfig(&clk);

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_USART6_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Pin       = GPIO_PIN_7;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;            /* receiver unplugged: line idles high */
    g.Speed     = GPIO_SPEED_FREQ_LOW;
    g.Alternate = GPIO_AF7_USART6;
    HAL_GPIO_Init(GPIOC, &g);

    s_hdma.Instance                 = DMA1_Stream2;
    s_hdma.Init.Request             = DMA_REQUEST_USART6_RX;
    s_hdma.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    s_hdma.Init.PeriphInc           = DMA_PINC_DISABLE;
    s_hdma.Init.MemInc              = DMA_MINC_ENABLE;
    s_hdma.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    s_hdma.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    s_hdma.Init.Mode                = DMA_CIRCULAR;
    s_hdma.Init.Priority            = DMA_PRIORITY_MEDIUM;
    s_hdma.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    (void)HAL_DMA_Init(&s_hdma);
    __HAL_LINKDMA(&s_huart, hdmarx, s_hdma);
    HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 6, 0);   /* FreeRTOS-safe, as USART2's */
    HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);

    s_huart.Instance                    = USART6;
    s_huart.Init.BaudRate               = JR_CART_UART_BAUD;
    s_huart.Init.WordLength             = UART_WORDLENGTH_8B;
    s_huart.Init.StopBits               = UART_STOPBITS_1;
    s_huart.Init.Parity                 = UART_PARITY_NONE;
    s_huart.Init.Mode                   = UART_MODE_RX;
    s_huart.Init.HwFlowCtl              = UART_HWCONTROL_NONE;
    s_huart.Init.OverSampling           = UART_OVERSAMPLING_16;
    s_huart.Init.OneBitSampling         = UART_ONE_BIT_SAMPLE_DISABLE;
    s_huart.Init.ClockPrescaler         = UART_PRESCALER_DIV1;
    s_huart.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    (void)HAL_UART_Init(&s_huart);
    (void)HAL_UARTEx_DisableFifoMode(&s_huart);
    HAL_NVIC_SetPriority(USART6_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(USART6_IRQn);

    SharedClock_Start();                 /* idempotent */
}

static void rx_start(void)
{
    JointUartRx_Reset();
    s_tail  = 0u;
    s_evt_r = s_evt_w;                   /* events from before a restart are void */
    (void)HAL_UARTEx_ReceiveToIdle_DMA(&s_huart, s_ring, JOINT_UART_RING_SIZE);
    __HAL_DMA_DISABLE_IT(&s_hdma, DMA_IT_HT);
}

/* ---- Task ----------------------------------------------------------------- */
void JointUart_RxTask(void *argument)
{
    (void)argument;
    s_task = xTaskGetCurrentTaskHandle();
    hw_init();
    rx_start();

    const uint32_t frame_us = JOINT_FRAME_US(JR_CART_UART_BAUD);
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
        if (s_restart) {
            s_restart = 0u;
            rx_start();
            continue;
        }
        uint32_t w = s_evt_w;
        if (w - s_evt_r > EVT_FIFO) {    /* task fell behind: oldest lost */
            s_evt_overflow++;
            s_evt_r = w - EVT_FIFO;
        }
        if (s_evt_r == w) {
            /* Timeout with no event: drain what the DMA holds, stamped now. */
            uint16_t ndtr = (uint16_t)__HAL_DMA_GET_COUNTER(&s_hdma);
            JointUartRx_Drain(s_ring, JOINT_UART_RING_SIZE, &s_tail,
                              (uint16_t)((JOINT_UART_RING_SIZE - ndtr) % JOINT_UART_RING_SIZE),
                              SharedClock_Us(), BYTE_NS, frame_us);
        }
        while (s_evt_r != w) {
            uint32_t i = s_evt_r % EVT_FIFO;
            uint32_t t = s_evt[i].t_us;
            if (s_evt[i].idle) t -= (BYTE_NS + 500u) / 1000u;   /* idle = one byte of silence */
            JointUartRx_Drain(s_ring, JOINT_UART_RING_SIZE, &s_tail, s_evt[i].head,
                              t, BYTE_NS, frame_us);
            s_evt_r++;
        }
    }
}
