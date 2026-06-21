#ifndef __BSP_UART3_H
#define __BSP_UART3_H

#include "stm32f4xx.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * USART3 for E220-400T22D wireless UART module
 * Default hardware mapping:
 *   PB10 -> USART3_TX -> E220 RXD
 *   PB11 -> USART3_RX <- E220 TXD
 *
 * DMA mapping on STM32F405/407/415/417 family:
 *   USART3_RX: DMA1_Stream1, Channel4
 *   USART3_TX: DMA1_Stream3, Channel4
 *
 * E220 transparent mode default is normally 9600, 8N1.
 */

#ifndef UART3_RX_BUF_SIZE
#define UART3_RX_BUF_SIZE    256U
#endif

#ifndef UART3_TX_BUF_SIZE
#define UART3_TX_BUF_SIZE    512U
#endif

#ifndef UART3_DEFAULT_BAUDRATE
#define UART3_DEFAULT_BAUDRATE 9600U
#endif

typedef struct {
    uint8_t  buffer[UART3_RX_BUF_SIZE];
    uint16_t head;
    uint16_t tail;
    uint16_t count;
} uart3_ring_buffer_t;

extern uint8_t uart3_dma_rx_buf[UART3_RX_BUF_SIZE];
extern volatile uint16_t uart3_rx_pos;

void UART3_Init(void);
void UART3_InitWithBaud(uint32_t baudrate);

uint8_t UART3_GetChar(uint8_t *ch);
uint16_t UART3_Available(void);
void UART3_ClearRxBuffer(void);

void UART3_SendData_NonBlocking(const uint8_t *data, uint16_t len);
void UART3_SendString_NonBlocking(const char *str);
void UART3_SendByte_NonBlocking(uint8_t ch);

/* Call these from stm32f4xx_it.c */
void UART3_RX_IdleCallback(uint16_t len);
void UART3_TX_DMACallback(void);
void UART3_IRQHandler(void);
void UART3_DMA_TX_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_UART3_H */
