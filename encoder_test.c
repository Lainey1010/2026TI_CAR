#include "stm32f4xx.h"

/*
编码器接线：

左前轮 LF：E1A -> PA0  TIM2_CH1
左前轮 LF：E1B -> PA1  TIM2_CH2

左后轮 LB：E2A -> PA6  TIM3_CH1
左后轮 LB：E2B -> PA7  TIM3_CH2

右后轮 RB：E3A -> PB6  TIM4_CH1
右后轮 RB：E3B -> PB7  TIM4_CH2

右前轮 RF：E4A -> PC6  TIM8_CH1
右前轮 RF：E4B -> PC7  TIM8_CH2
*/

/* Delay.c 里已经有 Delay_ms，这里只声明，不要重复定义 */
void Delay_ms(uint32_t xms);

/* 编码器计数器中间值 */
#define ENCODER_MID 30000

/*
编码器方向修正：

目标：
轮子按“让小车前进”的方向转动时，speed_xx 为正数。

你当前最终确定：
LF：speed_lf 原来为负，所以这里设为 1
LB：speed_lb 已经为正，所以 1
RB：speed_rb 已经为正，对应原始方向需要 -1
RF：speed_rf 已经为正，对应原始方向需要 -1
*/
#define ENC_LF_DIR    1
#define ENC_LB_DIR    1
#define ENC_RB_DIR   -1
#define ENC_RF_DIR   -1

/* 原始计数值 */
volatile uint16_t raw_lf = 0;
volatile uint16_t raw_lb = 0;
volatile uint16_t raw_rb = 0;
volatile uint16_t raw_rf = 0;

/* 未修正方向的本周期增量 */
volatile int16_t delta_lf_raw = 0;
volatile int16_t delta_lb_raw = 0;
volatile int16_t delta_rb_raw = 0;
volatile int16_t delta_rf_raw = 0;

/* 修正方向后的本周期速度，单位：每 100ms 编码器计数 */
volatile int32_t speed_lf = 0;
volatile int32_t speed_lb = 0;
volatile int32_t speed_rb = 0;
volatile int32_t speed_rf = 0;

/* 修正方向后的累计位置 */
volatile int32_t pos_lf = 0;
volatile int32_t pos_lb = 0;
volatile int32_t pos_rb = 0;
volatile int32_t pos_rf = 0;

/*
保留 enc_xx，方便你原来 Watch 里还在看这些变量。
这里让 enc_xx 等于累计位置 pos_xx。
*/
volatile int32_t enc_lf = 0;
volatile int32_t enc_lb = 0;
volatile int32_t enc_rb = 0;
volatile int32_t enc_rf = 0;


/* =========================
   编码器 GPIO + TIM 初始化
   ========================= */
void Encoder_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_ICInitTypeDef TIM_ICInitStructure;

    /* 1. 开 GPIO 时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

    /* 2. 开定时器时钟 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM8, ENABLE);

    /* =========================
       TIM2：PA0 / PA1，左前轮 LF
       ========================= */
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource0, GPIO_AF_TIM2);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource1, GPIO_AF_TIM2);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* =========================
       TIM3：PA6 / PA7，左后轮 LB
       ========================= */
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource6, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource7, GPIO_AF_TIM3);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* =========================
       TIM4：PB6 / PB7，右后轮 RB
       ========================= */
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource6, GPIO_AF_TIM4);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource7, GPIO_AF_TIM4);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* =========================
       TIM8：PC6 / PC7，右前轮 RF
       ========================= */
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource6, GPIO_AF_TIM8);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource7, GPIO_AF_TIM8);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    /* =========================
       定时器基础配置
       ========================= */
    TIM_TimeBaseStructure.TIM_Prescaler = 0;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_Period = 0xFFFF;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;

    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure);
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure);
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseStructure);
    TIM_TimeBaseInit(TIM8, &TIM_TimeBaseStructure);

    /* =========================
       编码器模式配置
       TI12 表示 A/B 两相都参与计数
       ========================= */
    TIM_EncoderInterfaceConfig(TIM2, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising,
                               TIM_ICPolarity_Rising);

    TIM_EncoderInterfaceConfig(TIM3, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising,
                               TIM_ICPolarity_Rising);

    TIM_EncoderInterfaceConfig(TIM4, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising,
                               TIM_ICPolarity_Rising);

    TIM_EncoderInterfaceConfig(TIM8, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising,
                               TIM_ICPolarity_Rising);

    /* =========================
       输入滤波，减少毛刺干扰
       ========================= */
    TIM_ICStructInit(&TIM_ICInitStructure);
    TIM_ICInitStructure.TIM_ICFilter = 6;

    TIM_ICInitStructure.TIM_Channel = TIM_Channel_1;
    TIM_ICInit(TIM2, &TIM_ICInitStructure);
    TIM_ICInit(TIM3, &TIM_ICInitStructure);
    TIM_ICInit(TIM4, &TIM_ICInitStructure);
    TIM_ICInit(TIM8, &TIM_ICInitStructure);

    TIM_ICInitStructure.TIM_Channel = TIM_Channel_2;
    TIM_ICInit(TIM2, &TIM_ICInitStructure);
    TIM_ICInit(TIM3, &TIM_ICInitStructure);
    TIM_ICInit(TIM4, &TIM_ICInitStructure);
    TIM_ICInit(TIM8, &TIM_ICInitStructure);

    /* =========================
       计数器初值设置到中间
       ========================= */
    TIM_SetCounter(TIM2, ENCODER_MID);
    TIM_SetCounter(TIM3, ENCODER_MID);
    TIM_SetCounter(TIM4, ENCODER_MID);
    TIM_SetCounter(TIM8, ENCODER_MID);

    /* 启动定时器 */
    TIM_Cmd(TIM2, ENABLE);
    TIM_Cmd(TIM3, ENABLE);
    TIM_Cmd(TIM4, ENABLE);
    TIM_Cmd(TIM8, ENABLE);
}


/* =========================
   清零编码器
   ========================= */
void Encoder_Clear(void)
{
    TIM_SetCounter(TIM2, ENCODER_MID);
    TIM_SetCounter(TIM3, ENCODER_MID);
    TIM_SetCounter(TIM4, ENCODER_MID);
    TIM_SetCounter(TIM8, ENCODER_MID);

    raw_lf = ENCODER_MID;
    raw_lb = ENCODER_MID;
    raw_rb = ENCODER_MID;
    raw_rf = ENCODER_MID;

    delta_lf_raw = 0;
    delta_lb_raw = 0;
    delta_rb_raw = 0;
    delta_rf_raw = 0;

    speed_lf = 0;
    speed_lb = 0;
    speed_rb = 0;
    speed_rf = 0;

    pos_lf = 0;
    pos_lb = 0;
    pos_rb = 0;
    pos_rf = 0;

    enc_lf = 0;
    enc_lb = 0;
    enc_rb = 0;
    enc_rf = 0;
}


/* =========================
   获取编码器速度

   每调用一次：
   1. 读取当前计数器值
   2. 减去 ENCODER_MID，得到本周期增量
   3. 乘方向修正系数
   4. 得到 speed_xx
   5. 累加得到 pos_xx
   6. 把计数器重新放回 ENCODER_MID

   现在 main 里 Delay_ms(100)，所以：
   speed_xx = 每 100ms 的编码器计数增量
   ========================= */
void Encoder_GetSpeed(void)
{
    raw_lf = TIM_GetCounter(TIM2);
    raw_lb = TIM_GetCounter(TIM3);
    raw_rb = TIM_GetCounter(TIM4);
    raw_rf = TIM_GetCounter(TIM8);

    /* 未修正方向的原始增量 */
    delta_lf_raw = (int16_t)((int32_t)raw_lf - ENCODER_MID);
    delta_lb_raw = (int16_t)((int32_t)raw_lb - ENCODER_MID);
    delta_rb_raw = (int16_t)((int32_t)raw_rb - ENCODER_MID);
    delta_rf_raw = (int16_t)((int32_t)raw_rf - ENCODER_MID);

    /* 修正方向后的速度 */
    speed_lf = ENC_LF_DIR * delta_lf_raw;
    speed_lb = ENC_LB_DIR * delta_lb_raw;
    speed_rb = ENC_RB_DIR * delta_rb_raw;
    speed_rf = ENC_RF_DIR * delta_rf_raw;

    /* 累计位置 */
    pos_lf += speed_lf;
    pos_lb += speed_lb;
    pos_rb += speed_rb;
    pos_rf += speed_rf;

    /* enc_xx 暂时等于累计位置，方便观察 */
    enc_lf = pos_lf;
    enc_lb = pos_lb;
    enc_rb = pos_rb;
    enc_rf = pos_rf;

    /* 重新归中，准备下一周期测速 */
    TIM_SetCounter(TIM2, ENCODER_MID);
    TIM_SetCounter(TIM3, ENCODER_MID);
    TIM_SetCounter(TIM4, ENCODER_MID);
    TIM_SetCounter(TIM8, ENCODER_MID);
}


///* =========================
//   主函数
//   ========================= */
//int main(void)
//{
//    Encoder_Init();
//    Encoder_Clear();

//    while (1)
//    {
//        Encoder_GetSpeed();

//        /*
//        在 Keil Watch 窗口添加这些变量：

//        speed_lf
//        speed_lb
//        speed_rb
//        speed_rf

//        pos_lf
//        pos_lb
//        pos_rb
//        pos_rf

//        delta_lf_raw
//        delta_lb_raw
//        delta_rb_raw
//        delta_rf_raw

//        raw_lf
//        raw_lb
//        raw_rb
//        raw_rf

//        测试方法：
//        按“让小车前进”的方向手转轮子。

//        正常现象：
//        左前轮前进方向转动 -> speed_lf 为正
//        左后轮前进方向转动 -> speed_lb 为正
//        右后轮前进方向转动 -> speed_rb 为正
//        右前轮前进方向转动 -> speed_rf 为正

//        反方向转，对应 speed_xx 应该为负。
//        */

//        Delay_ms(100);
//    }
//}