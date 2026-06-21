#include "bsp_uart3.h"
#include <string.h>

/* ========================= USART3 hardware config ========================= */
#define UART3_GPIO_PORT              GPIOB
#define UART3_GPIO_CLK               RCC_AHB1Periph_GPIOB
#define UART3_TX_PIN                 GPIO_Pin_10
#define UART3_RX_PIN                 GPIO_Pin_11
#define UART3_TX_PIN_SOURCE          GPIO_PinSource10
#define UART3_RX_PIN_SOURCE          GPIO_PinSource11
#define UART3_GPIO_AF                GPIO_AF_USART3

#define UART3_USART                  USART3
#define UART3_USART_CLK              RCC_APB1Periph_USART3
#define UART3_USART_IRQn             USART3_IRQn

#define UART3_DMA_CLK                RCC_AHB1Periph_DMA1
#define UART3_DMA_RX_STREAM          DMA1_Stream1
#define UART3_DMA_TX_STREAM          DMA1_Stream3
#define UART3_DMA_CHANNEL            DMA_Channel_4
#define UART3_DMA_TX_IRQn            DMA1_Stream3_IRQn

#define UART3_DMA_RX_CLEAR_FLAGS     (DMA_FLAG_TCIF1 | DMA_FLAG_HTIF1 | \
                                      DMA_FLAG_TEIF1 | DMA_FLAG_DMEIF1 | DMA_FLAG_FEIF1)
#define UART3_DMA_TX_CLEAR_FLAGS     (DMA_FLAG_TCIF3 | DMA_FLAG_HTIF3 | \
                                      DMA_FLAG_TEIF3 | DMA_FLAG_DMEIF3 | DMA_FLAG_FEIF3)
#define UART3_DMA_TX_TC_IT           DMA_IT_TCIF3

#define UART3_DMA_DISABLE_TIMEOUT    100000UL

/* ========================= Local variables ========================= */
static uint8_t uart3_tx_buf[UART3_TX_BUF_SIZE];
static volatile uint16_t uart3_tx_wr = 0;
static volatile uint16_t uart3_tx_rd = 0;
static volatile uint8_t  uart3_tx_busy = 0;
static volatile uint16_t uart3_tx_len = 0;

static uart3_ring_buffer_t uart3_rx_buf = {{0}, 0, 0, 0};

uint8_t uart3_dma_rx_buf[UART3_RX_BUF_SIZE];
volatile uint16_t uart3_rx_pos = 0;

static void UART3_TxStart(void);
static uint8_t UART3_DMA_WaitDisable(DMA_Stream_TypeDef *stream);

/* ========================= Internal helpers ========================= */
static uint8_t UART3_DMA_WaitDisable(DMA_Stream_TypeDef *stream)
{
    uint32_t timeout = UART3_DMA_DISABLE_TIMEOUT;

    while (DMA_GetCmdStatus(stream) != DISABLE) {
        if (--timeout == 0U) {
            return 0U;
        }
    }
    return 1U;
}

static void UART3_TxStart(void)
{
    uint16_t cnt = 0;
    uint16_t idx = uart3_tx_rd;

    if (uart3_tx_rd == uart3_tx_wr) {
        uart3_tx_busy = 0U;
        return;
    }

    while (idx != uart3_tx_wr && cnt < UART3_TX_BUF_SIZE) {
        cnt++;
        idx = (uint16_t)((idx + 1U) % UART3_TX_BUF_SIZE);
    }

    if (cnt == 0U) {
        uart3_tx_busy = 0U;
        return;
    }

    /* If the TX ring crosses the end, send the continuous first part only. */
    if ((uint16_t)(uart3_tx_rd + cnt) > UART3_TX_BUF_SIZE) {
        cnt = (uint16_t)(UART3_TX_BUF_SIZE - uart3_tx_rd);
    }

    uart3_tx_len = cnt;

    DMA_Cmd(UART3_DMA_TX_STREAM, DISABLE);
    if (!UART3_DMA_WaitDisable(UART3_DMA_TX_STREAM)) {
        uart3_tx_busy = 0U;
        return;
    }

    DMA_ClearFlag(UART3_DMA_TX_STREAM, UART3_DMA_TX_CLEAR_FLAGS);
    UART3_DMA_TX_STREAM->M0AR = (uint32_t)&uart3_tx_buf[uart3_tx_rd];
    UART3_DMA_TX_STREAM->NDTR = cnt;
    DMA_Cmd(UART3_DMA_TX_STREAM, ENABLE);

    uart3_tx_busy = 1U;
}

/* ========================= Public API ========================= */
void UART3_Init(void)
{
    UART3_InitWithBaud(UART3_DEFAULT_BAUDRATE);
}

void UART3_InitWithBaud(uint32_t baudrate)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    DMA_InitTypeDef   DMA_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    if (baudrate == 0U) {
        baudrate = UART3_DEFAULT_BAUDRATE;
    }

    RCC_AHB1PeriphClockCmd(UART3_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(UART3_USART_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(UART3_DMA_CLK, ENABLE);

    GPIO_PinAFConfig(UART3_GPIO_PORT, UART3_TX_PIN_SOURCE, UART3_GPIO_AF);
    GPIO_PinAFConfig(UART3_GPIO_PORT, UART3_RX_PIN_SOURCE, UART3_GPIO_AF);

    GPIO_InitStructure.GPIO_Pin   = UART3_TX_PIN | UART3_RX_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(UART3_GPIO_PORT, &GPIO_InitStructure);

    USART_DeInit(UART3_USART);
    USART_InitStructure.USART_BaudRate            = baudrate;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(UART3_USART, &USART_InitStructure);

    USART_ITConfig(UART3_USART, USART_IT_IDLE, ENABLE);

    /* USART3_RX: DMA1 Stream1 Channel4, circular mode. */
    DMA_Cmd(UART3_DMA_RX_STREAM, DISABLE);
    (void)UART3_DMA_WaitDisable(UART3_DMA_RX_STREAM);
    DMA_DeInit(UART3_DMA_RX_STREAM);
    DMA_StructInit(&DMA_InitStructure);
    DMA_InitStructure.DMA_Channel            = UART3_DMA_CHANNEL;
    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&UART3_USART->DR;
    DMA_InitStructure.DMA_Memory0BaseAddr    = (uint32_t)uart3_dma_rx_buf;
    DMA_InitStructure.DMA_DIR                = DMA_DIR_PeripheralToMemory;
    DMA_InitStructure.DMA_BufferSize         = UART3_RX_BUF_SIZE;
    DMA_InitStructure.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    DMA_InitStructure.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
    DMA_InitStructure.DMA_Mode               = DMA_Mode_Circular;
    DMA_InitStructure.DMA_Priority           = DMA_Priority_High;
    DMA_InitStructure.DMA_FIFOMode           = DMA_FIFOMode_Disable;
    DMA_InitStructure.DMA_FIFOThreshold      = DMA_FIFOThreshold_1QuarterFull;
    DMA_InitStructure.DMA_MemoryBurst        = DMA_MemoryBurst_Single;
    DMA_InitStructure.DMA_PeripheralBurst    = DMA_PeripheralBurst_Single;
    DMA_Init(UART3_DMA_RX_STREAM, &DMA_InitStructure);
    DMA_ClearFlag(UART3_DMA_RX_STREAM, UART3_DMA_RX_CLEAR_FLAGS);

    /* USART3_TX: DMA1 Stream3 Channel4, normal mode. */
    DMA_Cmd(UART3_DMA_TX_STREAM, DISABLE);
    (void)UART3_DMA_WaitDisable(UART3_DMA_TX_STREAM);
    DMA_DeInit(UART3_DMA_TX_STREAM);
    DMA_StructInit(&DMA_InitStructure);
    DMA_InitStructure.DMA_Channel            = UART3_DMA_CHANNEL;
    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&UART3_USART->DR;
    DMA_InitStructure.DMA_Memory0BaseAddr    = (uint32_t)uart3_tx_buf;
    DMA_InitStructure.DMA_DIR                = DMA_DIR_MemoryToPeripheral;
    DMA_InitStructure.DMA_BufferSize         = 0U;
    DMA_InitStructure.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    DMA_InitStructure.DMA_MemoryDataSize     = DMA_MemoryDataSize_Byte;
    DMA_InitStructure.DMA_Mode               = DMA_Mode_Normal;
    DMA_InitStructure.DMA_Priority           = DMA_Priority_High;
    DMA_InitStructure.DMA_FIFOMode           = DMA_FIFOMode_Disable;
    DMA_InitStructure.DMA_FIFOThreshold      = DMA_FIFOThreshold_1QuarterFull;
    DMA_InitStructure.DMA_MemoryBurst        = DMA_MemoryBurst_Single;
    DMA_InitStructure.DMA_PeripheralBurst    = DMA_PeripheralBurst_Single;
    DMA_Init(UART3_DMA_TX_STREAM, &DMA_InitStructure);
    DMA_ClearFlag(UART3_DMA_TX_STREAM, UART3_DMA_TX_CLEAR_FLAGS);
    DMA_ITConfig(UART3_DMA_TX_STREAM, DMA_IT_TC, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = UART3_USART_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = UART3_DMA_TX_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    uart3_tx_wr = 0U;
    uart3_tx_rd = 0U;
    uart3_tx_busy = 0U;
    uart3_tx_len = 0U;
    UART3_ClearRxBuffer();
    memset(uart3_dma_rx_buf, 0, sizeof(uart3_dma_rx_buf));
    uart3_rx_pos = 0U;

    USART_DMACmd(UART3_USART, USART_DMAReq_Rx, ENABLE);
    USART_DMACmd(UART3_USART, USART_DMAReq_Tx, ENABLE);

    DMA_Cmd(UART3_DMA_RX_STREAM, ENABLE);
    USART_Cmd(UART3_USART, ENABLE);

    /* Clear possible pending IDLE flag: read SR first, then DR. */
    {
        volatile uint32_t tmp;
        tmp = UART3_USART->SR;
        tmp = UART3_USART->DR;
        (void)tmp;
    }
}

uint8_t UART3_GetChar(uint8_t *ch)
{
    uint8_t ret = 0U;
    uint32_t primask;

    if (ch == 0) {
        return 0U;
    }

    primask = __get_PRIMASK();
    __disable_irq();

    if (uart3_rx_buf.count > 0U) {
        *ch = uart3_rx_buf.buffer[uart3_rx_buf.tail];
        uart3_rx_buf.tail = (uint16_t)((uart3_rx_buf.tail + 1U) % UART3_RX_BUF_SIZE);
        uart3_rx_buf.count--;
        ret = 1U;
    }

    if (!primask) {
        __enable_irq();
    }
    return ret;
}

uint16_t UART3_Available(void)
{
    uint16_t cnt;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    cnt = uart3_rx_buf.count;
    if (!primask) {
        __enable_irq();
    }
    return cnt;
}

void UART3_ClearRxBuffer(void)
{
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    uart3_rx_buf.head = 0U;
    uart3_rx_buf.tail = 0U;
    uart3_rx_buf.count = 0U;
    memset(uart3_rx_buf.buffer, 0, sizeof(uart3_rx_buf.buffer));
    if (!primask) {
        __enable_irq();
    }
}

void UART3_SendData_NonBlocking(const uint8_t *data, uint16_t len)
{
    uint16_t i;
    uint32_t primask;

    if (data == 0 || len == 0U) {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();

    for (i = 0U; i < len; i++) {
        uint16_t next_wr = (uint16_t)((uart3_tx_wr + 1U) % UART3_TX_BUF_SIZE);
        if (next_wr != uart3_tx_rd) {
            uart3_tx_buf[uart3_tx_wr] = data[i];
            uart3_tx_wr = next_wr;
        } else {
            /* TX ring full: drop remaining bytes. */
            break;
        }
    }

    if (!uart3_tx_busy && (uart3_tx_rd != uart3_tx_wr)) {
        UART3_TxStart();
    }

    if (!primask) {
        __enable_irq();
    }
}

void UART3_SendString_NonBlocking(const char *str)
{
    if (str == 0) {
        return;
    }
    UART3_SendData_NonBlocking((const uint8_t *)str, (uint16_t)strlen(str));
}

void UART3_SendByte_NonBlocking(uint8_t ch)
{
    UART3_SendData_NonBlocking(&ch, 1U);
}

/* ========================= ISR callbacks ========================= */
void UART3_RX_IdleCallback(uint16_t len)
{
    uint16_t i;
    uint16_t pos;

    pos = uart3_rx_pos;

    for (i = 0U; i < len; i++) {
        uint8_t ch = uart3_dma_rx_buf[pos];
        uint16_t next_head = (uint16_t)((uart3_rx_buf.head + 1U) % UART3_RX_BUF_SIZE);

        pos++;
        if (pos >= UART3_RX_BUF_SIZE) {
            pos = 0U;
        }

        if (next_head != uart3_rx_buf.tail) {
            uart3_rx_buf.buffer[uart3_rx_buf.head] = ch;
            uart3_rx_buf.head = next_head;
            uart3_rx_buf.count++;
        } else {
            /* RX ring full: drop this byte. */
        }
    }

    uart3_rx_pos = pos;
}

void UART3_TX_DMACallback(void)
{
    uart3_tx_rd = (uint16_t)((uart3_tx_rd + uart3_tx_len) % UART3_TX_BUF_SIZE);
    uart3_tx_busy = 0U;

    if (uart3_tx_rd != uart3_tx_wr) {
        UART3_TxStart();
    }
}

void UART3_IRQHandler(void)
{
    volatile uint32_t tmp;
    uint16_t pos;
    uint16_t len;

    if (USART_GetITStatus(UART3_USART, USART_IT_IDLE) != RESET) {
        /* Clear IDLE flag: read SR first, then DR. */
        tmp = UART3_USART->SR;
        tmp = UART3_USART->DR;
        (void)tmp;

        pos = (uint16_t)(UART3_RX_BUF_SIZE - DMA_GetCurrDataCounter(UART3_DMA_RX_STREAM));
        if (pos >= UART3_RX_BUF_SIZE) {
            pos = 0U;
        }

        if (pos != uart3_rx_pos) {
            if (pos > uart3_rx_pos) {
                len = (uint16_t)(pos - uart3_rx_pos);
            } else {
                len = (uint16_t)(UART3_RX_BUF_SIZE - uart3_rx_pos + pos);
            }
            UART3_RX_IdleCallback(len);
        }
    }

    /* Optional: clear basic UART error flags by reading DR after SR. */
    if (USART_GetFlagStatus(UART3_USART, USART_FLAG_ORE) != RESET ||
        USART_GetFlagStatus(UART3_USART, USART_FLAG_NE)  != RESET ||
        USART_GetFlagStatus(UART3_USART, USART_FLAG_FE)  != RESET ||
        USART_GetFlagStatus(UART3_USART, USART_FLAG_PE)  != RESET) {
        tmp = UART3_USART->SR;
        tmp = UART3_USART->DR;
        (void)tmp;
    }
}

void UART3_DMA_TX_IRQHandler(void)
{
    if (DMA_GetITStatus(UART3_DMA_TX_STREAM, UART3_DMA_TX_TC_IT) != RESET) {
        DMA_ClearITPendingBit(UART3_DMA_TX_STREAM, UART3_DMA_TX_TC_IT);
        UART3_TX_DMACallback();
    }

    if (DMA_GetITStatus(UART3_DMA_TX_STREAM, DMA_IT_TEIF3) != RESET ||
        DMA_GetITStatus(UART3_DMA_TX_STREAM, DMA_IT_DMEIF3) != RESET ||
        DMA_GetITStatus(UART3_DMA_TX_STREAM, DMA_IT_FEIF3) != RESET) {
        DMA_ClearITPendingBit(UART3_DMA_TX_STREAM,
                              DMA_IT_TEIF3 | DMA_IT_DMEIF3 | DMA_IT_FEIF3);
        uart3_tx_busy = 0U;
    }
}
