#include "pmw3901.h"
#include "bsp_spi.h"
#include "bsp_timer.h"
#include <string.h>

#define PMW3901_CS_LOW()      GPIO_ResetBits(PMW3901_CS_PORT, PMW3901_CS_PIN)
#define PMW3901_CS_HIGH()     GPIO_SetBits(PMW3901_CS_PORT, PMW3901_CS_PIN)

#define PMW3901_RST_LOW()     GPIO_ResetBits(PMW3901_RST_PORT, PMW3901_RST_PIN)
#define PMW3901_RST_HIGH()    GPIO_SetBits(PMW3901_RST_PORT, PMW3901_RST_PIN)

/* 粗略 us 延时。F407 168MHz 下偏保守，调传感器足够。 */
static void PMW3901_DelayCycle(volatile uint32_t t)
{
    while (t--) {
        __NOP();
    }
}

static void PMW3901_DelayUs(uint32_t us)
{
    while (us--) {
        PMW3901_DelayCycle(28U);
    }
}

static void PMW3901_DelayMs_Blocking(uint32_t ms)
{
    while (ms--) {
        PMW3901_DelayUs(1000U);
    }
}

void PMW3901_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(PMW3901_GPIO_RCC, ENABLE);

    GPIO_InitStructure.GPIO_Pin = PMW3901_CS_PIN | PMW3901_RST_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(PMW3901_CS_PORT, &GPIO_InitStructure);

    PMW3901_CS_HIGH();
    PMW3901_RST_HIGH();
}

uint8_t PMW3901_ReadReg(uint8_t reg)
{
    uint8_t data = 0xFF;

    PMW3901_CS_LOW();
    PMW3901_DelayUs(5U);

    (void)SPI1_ReadWriteByte(reg & 0x7FU);

    /* PMW3901 tSRAD 保守拉长，避免读到 0xFF */
    PMW3901_DelayUs(160U);

    data = SPI1_ReadWriteByte(0x00U);

    PMW3901_CS_HIGH();

    /* tSRW / tSRR 保守间隔 */
    PMW3901_DelayUs(30U);

    return data;
}

void PMW3901_WriteReg(uint8_t reg, uint8_t data)
{
    PMW3901_CS_LOW();
    PMW3901_DelayUs(5U);

    (void)SPI1_ReadWriteByte(reg | 0x80U);
    (void)SPI1_ReadWriteByte(data);

    PMW3901_CS_HIGH();

    /* 写寄存器后需要间隔，调试阶段保守一点 */
    PMW3901_DelayUs(60U);
}

uint8_t PMW3901_ReadID(void)
{
    return PMW3901_ReadReg(PMW3901_REG_PRODUCT_ID);
}

uint8_t PMW3901_ReadRevisionID(void)
{
    return PMW3901_ReadReg(PMW3901_REG_REVISION_ID);
}

/* PixArt/开源驱动常见初始化序列，先照你给的设计保留。 */
static void PMW3901_LoadInitRegisters(void)
{
    static const uint8_t seq[][2] = {
        {0x7F,0x00}, {0x61,0xAD}, {0x7F,0x03}, {0x40,0x00},
        {0x7F,0x05}, {0x41,0xB3}, {0x43,0xF1}, {0x45,0x14},
        {0x5B,0x32}, {0x5F,0x34}, {0x7B,0x08}, {0x7F,0x06},
        {0x44,0x1B}, {0x40,0xBF}, {0x4E,0x3F}, {0x7F,0x08},
        {0x65,0x20}, {0x6A,0x18}, {0x7F,0x09}, {0x4F,0xAF},
        {0x5F,0x40}, {0x48,0x80}, {0x49,0x80}, {0x57,0x77},
        {0x60,0x78}, {0x61,0x78}, {0x62,0x08}, {0x63,0x50},
        {0x7F,0x0A}, {0x45,0x60}, {0x7F,0x00}, {0x4D,0x11},
        {0x55,0x80}, {0x74,0x1F}, {0x75,0x1F}, {0x4A,0x78},
        {0x4B,0x78}, {0x44,0x08}, {0x45,0x50}, {0x64,0xFF},
        {0x65,0x1F}, {0x7F,0x14}, {0x65,0x67}, {0x66,0x08},
        {0x63,0x70}, {0x7F,0x15}, {0x48,0x48}, {0x7F,0x07},
        {0x41,0x0D}, {0x43,0x14}, {0x4B,0x0E}, {0x45,0x0F},
        {0x44,0x42}, {0x4C,0x80}, {0x7F,0x10}, {0x5B,0x02},
        {0x7F,0x07}, {0x40,0x41}, {0x70,0x00}, {0x32,0x44},
        {0x7F,0x07}, {0x40,0x40}, {0x7F,0x06}, {0x62,0xF0},
        {0x63,0x00}, {0x7F,0x0D}, {0x48,0xC0}, {0x6F,0xD5},
        {0x7F,0x00}, {0x5B,0xA0}, {0x4E,0xA8}, {0x5A,0x50},
        {0x40,0x80}, {0x73,0x1F}, {0x7F,0x00}, {0x5A,0x10},
        {0x54,0x00}, {0x5B,0x10}, {0x7F,0x0D}, {0x5F,0xC0},
        {0x7F,0x00}, {0x7F,0x00}, {0x5A,0x15}, {0x7F,0x00},
        {0x4D,0x11}, {0x55,0x80}, {0x74,0x21}, {0x75,0x1F},
        {0x4A,0x78}, {0x4B,0x78}, {0x44,0x08}, {0x45,0x50},
        {0x64,0xFF}, {0x65,0x1F}, {0x7F,0x14}, {0x65,0x60},
        {0x66,0x08}, {0x63,0x78}, {0x7F,0x15}, {0x48,0x58},
        {0x7F,0x07}, {0x41,0x0D}, {0x43,0x14}, {0x4B,0x0E},
        {0x45,0x0F}, {0x44,0x42}, {0x4C,0x80}, {0x7F,0x10},
        {0x5B,0x02}, {0x7F,0x07}, {0x40,0x41}, {0x70,0x00},
        {0x32,0x44}, {0x7F,0x07}, {0x40,0x40}, {0x7F,0x06},
        {0x62,0xF0}, {0x63,0x00}, {0x7F,0x0D}, {0x48,0xC0},
        {0x6F,0xD5}, {0x7F,0x00}, {0x5B,0xA0}, {0x4E,0xA8},
        {0x5A,0x50}, {0x40,0x80}, {0x73,0x1F}, {0x7F,0x00},
        {0x5A,0x10}, {0x54,0x00}, {0x5B,0x10}, {0x7F,0x0D},
        {0x5F,0xC0}, {0x7F,0x00}, {0x7F,0x00}
    };
    uint16_t i;

    for (i = 0; i < (sizeof(seq) / sizeof(seq[0])); i++) {
        PMW3901_WriteReg(seq[i][0], seq[i][1]);
        if (i == 79U) {
            PMW3901_DelayMs_Blocking(100U);
        }
    }
}

uint8_t PMW3901_Init(void)
{
    uint8_t id;
    uint8_t id_inv;

    PMW3901_GPIO_Init();
    SPI1_Init();

    PMW3901_CS_HIGH();

    PMW3901_RST_LOW();
    PMW3901_DelayMs_Blocking(10U);
    PMW3901_RST_HIGH();
    PMW3901_DelayMs_Blocking(50U);

    /* Power-up reset */
    PMW3901_WriteReg(PMW3901_REG_POWER_UP_RESET, 0x5AU);
    PMW3901_DelayMs_Blocking(5U);

    id = PMW3901_ReadReg(PMW3901_REG_PRODUCT_ID);
    id_inv = PMW3901_ReadReg(0x5FU);
    if (id != PMW3901_PRODUCT_ID_VALUE ||
        id_inv != PMW3901_PRODUCT_ID_INV_VALUE) {
        return PMW3901_FAIL;
    }

    /* 清一次 motion 寄存器 */
    (void)PMW3901_ReadReg(PMW3901_REG_MOTION);
    (void)PMW3901_ReadReg(PMW3901_REG_DELTA_X_L);
    (void)PMW3901_ReadReg(PMW3901_REG_DELTA_X_H);
    (void)PMW3901_ReadReg(PMW3901_REG_DELTA_Y_L);
    (void)PMW3901_ReadReg(PMW3901_REG_DELTA_Y_H);

    PMW3901_LoadInitRegisters();

    PMW3901_DelayMs_Blocking(10U);

    return PMW3901_OK;
}

static void PMW3901_ParseBurst(const uint8_t *buf, pmw3901_t *flow)
{
    int16_t dx;
    int16_t dy;

    if (buf == 0 || flow == 0) {
        return;
    }

    flow->motion = buf[0];

    dx = (int16_t)((((uint16_t)buf[3]) << 8) | (uint16_t)buf[2]);
    dy = (int16_t)((((uint16_t)buf[5]) << 8) | (uint16_t)buf[4]);
    flow->dx = dx;
    flow->dy = dy;

    flow->quality = buf[6];

    flow->motion_detected = (buf[0] & 0x80U) ? 1U : 0U;
    flow->overflow = ((dx > 30000) || (dx < -30000) ||
                      (dy > 30000) || (dy < -30000)) ? 1U : 0U;

    flow->shutter = (uint16_t)((((uint16_t)buf[10]) << 8) | (uint16_t)buf[11]);

    flow->stamp_ms = GetTick();
    flow->valid = 1U;
}

static uint8_t PMW3901_RawAllFF(const uint8_t *buf, uint8_t len)
{
    uint8_t i;

    if (buf == 0) {
        return 1;
    }

    for (i = 0; i < len; i++) {
        if (buf[i] != 0xFFU) {
            return 0;
        }
    }

    return 1;
}

uint8_t PMW3901_ReadMotionBurst_Blocking(pmw3901_t *flow, uint8_t raw[12])
{
    uint8_t buf[12];
    uint8_t i;

    if (flow == 0) {
        return PMW3901_FAIL;
    }

    PMW3901_CS_LOW();
    PMW3901_DelayUs(5U);

    (void)SPI1_ReadWriteByte(PMW3901_REG_MOTION_BURST & 0x7FU);

    /* burst read 的 tSRAD 保守等待 */
    PMW3901_DelayUs(160U);

    for (i = 0; i < 12U; i++) {
        buf[i] = SPI1_ReadWriteByte(0x00U);
    }

    PMW3901_CS_HIGH();
    PMW3901_DelayUs(30U);

    if (raw != 0) {
        for (i = 0; i < 12U; i++) {
            raw[i] = buf[i];
        }
    }

    if (PMW3901_RawAllFF(buf, 12U)) {
        flow->valid = 0U;
        return PMW3901_FAIL;
    }

    PMW3901_ParseBurst(buf, flow);
    return PMW3901_OK;
}

uint8_t PMW3901_ReadMotion(pmw3901_t *flow)
{
    return PMW3901_ReadMotionBurst_Blocking(flow, 0);
}

/* ================= PMW3901 Async Motion Burst ================= */

typedef enum
{
    PMW3901_ASYNC_IDLE = 0,
    PMW3901_ASYNC_CMD_BUSY,
    PMW3901_ASYNC_WAIT_GAP,
    PMW3901_ASYNC_READ_BUSY,
    PMW3901_ASYNC_DONE,
    PMW3901_ASYNC_ERROR
} pmw3901_async_state_t;

static volatile pmw3901_async_state_t pmw3901_async_state = PMW3901_ASYNC_IDLE;

static pmw3901_t *pmw3901_async_flow = 0;

static uint8_t pmw3901_cmd_tx[1];
static uint8_t pmw3901_cmd_rx[1];

static uint8_t pmw3901_dummy_tx[12];
static uint8_t pmw3901_burst_rx[12];

static volatile uint8_t pmw3901_dma_done = 0;
static volatile uint8_t pmw3901_dma_status = 0;
static volatile uint8_t pmw3901_motion_done = 0;

static uint32_t pmw3901_state_tick = 0;

static void PMW3901_DMA_DoneCallback(void *ctx, uint8_t status)
{
    (void)ctx;

    /* DMA 中断上下文：只置标志，不做下一次传输，不打印 */
    pmw3901_dma_status = status;
    pmw3901_dma_done = 1U;
}

uint8_t PMW3901_ReadMotion_Async(pmw3901_t *flow)
{
    if (flow == 0) {
        return PMW3901_FAIL;
    }

    if (pmw3901_async_state != PMW3901_ASYNC_IDLE &&
        pmw3901_async_state != PMW3901_ASYNC_DONE &&
        pmw3901_async_state != PMW3901_ASYNC_ERROR)
    {
        return PMW3901_FAIL;
    }

    if (SPI1_IsBusy()) {
        return PMW3901_FAIL;
    }

    pmw3901_async_flow = flow;
    pmw3901_motion_done = 0U;
    pmw3901_dma_done = 0U;
    pmw3901_dma_status = 0U;

    pmw3901_cmd_tx[0] = PMW3901_REG_MOTION_BURST & 0x7FU;
    pmw3901_cmd_rx[0] = 0x00U;

    PMW3901_CS_LOW();
    PMW3901_DelayUs(5U);

    if (SPI1_TransferAsync_DMA(pmw3901_cmd_tx,
                               pmw3901_cmd_rx,
                               1U,
                               PMW3901_DMA_DoneCallback,
                               0) == 0U)
    {
        PMW3901_CS_HIGH();
        pmw3901_async_state = PMW3901_ASYNC_ERROR;
        return PMW3901_FAIL;
    }

    pmw3901_state_tick = GetTick();
    pmw3901_async_state = PMW3901_ASYNC_CMD_BUSY;

    return PMW3901_OK;
}

void PMW3901_Task(void)
{
    uint8_t i;

    switch (pmw3901_async_state)
    {
        case PMW3901_ASYNC_CMD_BUSY:
        {
            if ((GetTick() - pmw3901_state_tick) > 5U) {
                PMW3901_CS_HIGH();
                pmw3901_async_state = PMW3901_ASYNC_ERROR;
                break;
            }

            if (pmw3901_dma_done)
            {
                pmw3901_dma_done = 0U;

                if (pmw3901_dma_status != 0U)
                {
                    PMW3901_CS_HIGH();
                    pmw3901_async_state = PMW3901_ASYNC_ERROR;
                    break;
                }

                /*
                 * PMW3901 burst command 后需要等待 tSRAD。
                 * GetTick 只有 1ms 粒度，所以用 1ms，稳定优先。
                 */
                pmw3901_state_tick = GetTick();
                pmw3901_async_state = PMW3901_ASYNC_WAIT_GAP;
            }
            break;
        }

        case PMW3901_ASYNC_WAIT_GAP:
        {
            if ((GetTick() - pmw3901_state_tick) >= 1U)
            {
                if (SPI1_IsBusy()) {
                    break;
                }

                for (i = 0; i < 12U; i++) {
                    pmw3901_dummy_tx[i] = 0x00U;
                    pmw3901_burst_rx[i] = 0x00U;
                }

                pmw3901_dma_done = 0U;
                pmw3901_dma_status = 0U;

                if (SPI1_TransferAsync_DMA(pmw3901_dummy_tx,
                                           pmw3901_burst_rx,
                                           12U,
                                           PMW3901_DMA_DoneCallback,
                                           0) == 0U)
                {
                    PMW3901_CS_HIGH();
                    pmw3901_async_state = PMW3901_ASYNC_ERROR;
                }
                else
                {
                    pmw3901_state_tick = GetTick();
                    pmw3901_async_state = PMW3901_ASYNC_READ_BUSY;
                }
            }
            break;
        }

        case PMW3901_ASYNC_READ_BUSY:
        {
            if ((GetTick() - pmw3901_state_tick) > 5U) {
                PMW3901_CS_HIGH();
                pmw3901_async_state = PMW3901_ASYNC_ERROR;
                break;
            }

            if (pmw3901_dma_done)
            {
                pmw3901_dma_done = 0U;

                PMW3901_CS_HIGH();

                if (pmw3901_dma_status != 0U)
                {
                    pmw3901_async_state = PMW3901_ASYNC_ERROR;
                    break;
                }

                if (pmw3901_async_flow != 0) {
                    if (!PMW3901_RawAllFF(pmw3901_burst_rx, 12U)) {
                        PMW3901_ParseBurst(pmw3901_burst_rx, pmw3901_async_flow);
                    } else {
                        pmw3901_async_flow->valid = 0U;
                    }
                }

                pmw3901_motion_done = 1U;
                pmw3901_async_state = PMW3901_ASYNC_DONE;
            }
            break;
        }

        case PMW3901_ASYNC_DONE:
        case PMW3901_ASYNC_ERROR:
        case PMW3901_ASYNC_IDLE:
        default:
            break;
    }
}

uint8_t PMW3901_ReadMotion_IsDone(void)
{
    if (pmw3901_motion_done)
    {
        pmw3901_motion_done = 0U;
        pmw3901_async_state = PMW3901_ASYNC_IDLE;
        return 1U;
    }

    return 0U;
}

uint8_t PMW3901_IsBusy(void)
{
    return (pmw3901_async_state == PMW3901_ASYNC_CMD_BUSY ||
            pmw3901_async_state == PMW3901_ASYNC_WAIT_GAP ||
            pmw3901_async_state == PMW3901_ASYNC_READ_BUSY);
}

void PMW3901_GetAsyncRaw(uint8_t *buf)
{
    uint8_t i;

    if (buf == 0) {
        return;
    }

    for (i = 0; i < 12U; i++) {
        buf[i] = pmw3901_burst_rx[i];
    }
}
