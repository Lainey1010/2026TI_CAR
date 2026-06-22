#include "stm32f4xx.h"

/*
四轮速度 PID 测试

电机映射：
Motor 1 / A / 左前 LF
Motor 2 / B / 左后 LB
Motor 3 / C / 右后 RB
Motor 4 / D / 右前 RF

编码器映射：
LF -> TIM2 PA0 PA1
LB -> TIM3 PA6 PA7
RB -> TIM4 PB6 PB7
RF -> TIM8 PC6 PC7

已经确认：
Motor_SetSpeed(x, 正数) -> 对应轮子让车前进
speed_xx 为正 -> 对应轮子前进方向
*/

void Delay_ms(uint32_t xms);

/* =========================
   电机参数
   ========================= */
#define PWM_MAX 839

#define MOTOR_LF  1
#define MOTOR_LB  2
#define MOTOR_RB  3
#define MOTOR_RF  4

/* =========================
   编码器参数
   ========================= */
#define ENCODER_MID 30000

#define ENC_LF_DIR    1
#define ENC_LB_DIR    1
#define ENC_RB_DIR   -1
#define ENC_RF_DIR   -1

/* =========================
   Watch 观察变量
   ========================= */

/* 目标速度，单位：每 50ms 编码器计数 */
volatile int32_t target_lf = 100;
volatile int32_t target_lb = 100;
volatile int32_t target_rb = 100;
volatile int32_t target_rf = 100;

/* 编码器原始计数 */
volatile uint16_t raw_lf = 0;
volatile uint16_t raw_lb = 0;
volatile uint16_t raw_rb = 0;
volatile uint16_t raw_rf = 0;

/* 原始增量 */
volatile int16_t delta_lf_raw = 0;
volatile int16_t delta_lb_raw = 0;
volatile int16_t delta_rb_raw = 0;
volatile int16_t delta_rf_raw = 0;

/* 修正后的实际速度 */
volatile int32_t speed_lf = 0;
volatile int32_t speed_lb = 0;
volatile int32_t speed_rb = 0;
volatile int32_t speed_rf = 0;

/* 累计位置 */
volatile int32_t pos_lf = 0;
volatile int32_t pos_lb = 0;
volatile int32_t pos_rb = 0;
volatile int32_t pos_rf = 0;

/* PID 误差 */
volatile int32_t error_lf = 0;
volatile int32_t error_lb = 0;
volatile int32_t error_rb = 0;
volatile int32_t error_rf = 0;

volatile int32_t last_error_lf = 0;
volatile int32_t last_error_lb = 0;
volatile int32_t last_error_rb = 0;
volatile int32_t last_error_rf = 0;

/* PID 参数：先四轮统一用左前轮调通的参数 */
volatile float kp_lf = 3.0f;
volatile float ki_lf = 0.25f;
volatile float kd_lf = 0.0f;

volatile float kp_lb = 3.0f;
volatile float ki_lb = 0.25f;
volatile float kd_lb = 0.0f;

volatile float kp_rb = 3.0f;
volatile float ki_rb = 0.25f;
volatile float kd_rb = 0.0f;

volatile float kp_rf = 3.0f;
volatile float ki_rf = 0.25f;
volatile float kd_rf = 0.0f;

/* 积分项 */
volatile float integral_lf = 0.0f;
volatile float integral_lb = 0.0f;
volatile float integral_rb = 0.0f;
volatile float integral_rf = 0.0f;

/* 微分项 */
volatile float derivative_lf = 0.0f;
volatile float derivative_lb = 0.0f;
volatile float derivative_rb = 0.0f;
volatile float derivative_rf = 0.0f;

/* PID 输出 PWM */
volatile int16_t pwm_lf = 0;
volatile int16_t pwm_lb = 0;
volatile int16_t pwm_rb = 0;
volatile int16_t pwm_rf = 0;

/* PID 总开关 */
volatile uint8_t pid_enable = 1;


/* =========================
   限幅函数
   ========================= */
int16_t Limit_Int16(int32_t value, int16_t min, int16_t max)
{
    if (value > max)
        return max;

    if (value < min)
        return min;

    return (int16_t)value;
}

float Limit_Float(float value, float min, float max)
{
    if (value > max)
        return max;

    if (value < min)
        return min;

    return value;
}


/* =========================
   电机 GPIO 初始化
   ========================= */
void Motor_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);

    /* PD0~PD7 方向控制 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 |
                                  GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOD, &GPIO_InitStructure);

    /* PE0 STBY */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_Init(GPIOE, &GPIO_InitStructure);

    GPIO_ResetBits(GPIOD, GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 |
                          GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7);

    GPIO_SetBits(GPIOE, GPIO_Pin_0);
}


/* =========================
   TIM1 PWM 初始化
   ========================= */
void Motor_PWM_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    GPIO_PinAFConfig(GPIOE, GPIO_PinSource9,  GPIO_AF_TIM1);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource11, GPIO_AF_TIM1);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource13, GPIO_AF_TIM1);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource14, GPIO_AF_TIM1);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_11 | GPIO_Pin_13 | GPIO_Pin_14;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_Init(GPIOE, &GPIO_InitStructure);

    /*
    PWM = 168MHz / (9 + 1) / (839 + 1) = 20kHz
    */
    TIM_TimeBaseStructure.TIM_Prescaler = 9;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_Period = PWM_MAX;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStructure);

    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Disable;
    TIM_OCInitStructure.TIM_Pulse = 0;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OCInitStructure.TIM_OCNPolarity = TIM_OCNPolarity_High;
    TIM_OCInitStructure.TIM_OCIdleState = TIM_OCIdleState_Reset;
    TIM_OCInitStructure.TIM_OCNIdleState = TIM_OCNIdleState_Reset;

    TIM_OC1Init(TIM1, &TIM_OCInitStructure);
    TIM_OC2Init(TIM1, &TIM_OCInitStructure);
    TIM_OC3Init(TIM1, &TIM_OCInitStructure);
    TIM_OC4Init(TIM1, &TIM_OCInitStructure);

    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(TIM1, TIM_OCPreload_Enable);

    TIM_ARRPreloadConfig(TIM1, ENABLE);
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
    TIM_Cmd(TIM1, ENABLE);
}


/* =========================
   设置单个电机速度
   speed > 0：让车前进方向
   speed < 0：让车后退方向
   ========================= */
void Motor_SetSpeed(uint8_t motor, int16_t speed)
{
    uint16_t duty;

    if (speed > PWM_MAX)
        speed = PWM_MAX;

    if (speed < -PWM_MAX)
        speed = -PWM_MAX;

    if (speed >= 0)
        duty = speed;
    else
        duty = -speed;

    switch (motor)
    {
        case MOTOR_LF:
            if (speed > 0)
            {
                GPIO_SetBits(GPIOD, GPIO_Pin_0);
                GPIO_ResetBits(GPIOD, GPIO_Pin_1);
            }
            else if (speed < 0)
            {
                GPIO_ResetBits(GPIOD, GPIO_Pin_0);
                GPIO_SetBits(GPIOD, GPIO_Pin_1);
            }
            else
            {
                GPIO_ResetBits(GPIOD, GPIO_Pin_0);
                GPIO_ResetBits(GPIOD, GPIO_Pin_1);
            }
            TIM_SetCompare1(TIM1, duty);
            break;

        case MOTOR_LB:
            if (speed > 0)
            {
                GPIO_ResetBits(GPIOD, GPIO_Pin_2);
                GPIO_SetBits(GPIOD, GPIO_Pin_3);
            }
            else if (speed < 0)
            {
                GPIO_SetBits(GPIOD, GPIO_Pin_2);
                GPIO_ResetBits(GPIOD, GPIO_Pin_3);
            }
            else
            {
                GPIO_ResetBits(GPIOD, GPIO_Pin_2);
                GPIO_ResetBits(GPIOD, GPIO_Pin_3);
            }
            TIM_SetCompare2(TIM1, duty);
            break;

        case MOTOR_RB:
            if (speed > 0)
            {
                GPIO_SetBits(GPIOD, GPIO_Pin_5);
                GPIO_ResetBits(GPIOD, GPIO_Pin_4);
            }
            else if (speed < 0)
            {
                GPIO_ResetBits(GPIOD, GPIO_Pin_5);
                GPIO_SetBits(GPIOD, GPIO_Pin_4);
            }
            else
            {
                GPIO_ResetBits(GPIOD, GPIO_Pin_5);
                GPIO_ResetBits(GPIOD, GPIO_Pin_4);
            }
            TIM_SetCompare3(TIM1, duty);
            break;

        case MOTOR_RF:
            if (speed > 0)
            {
                GPIO_SetBits(GPIOD, GPIO_Pin_6);
                GPIO_ResetBits(GPIOD, GPIO_Pin_7);
            }
            else if (speed < 0)
            {
                GPIO_ResetBits(GPIOD, GPIO_Pin_6);
                GPIO_SetBits(GPIOD, GPIO_Pin_7);
            }
            else
            {
                GPIO_ResetBits(GPIOD, GPIO_Pin_6);
                GPIO_ResetBits(GPIOD, GPIO_Pin_7);
            }
            TIM_SetCompare4(TIM1, duty);
            break;

        default:
            break;
    }
}


/* =========================
   停止全部电机
   ========================= */
void Motor_StopAll(void)
{
    Motor_SetSpeed(MOTOR_LF, 0);
    Motor_SetSpeed(MOTOR_LB, 0);
    Motor_SetSpeed(MOTOR_RB, 0);
    Motor_SetSpeed(MOTOR_RF, 0);
}


/* =========================
   编码器初始化
   ========================= */
void Encoder_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_ICInitTypeDef TIM_ICInitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM8, ENABLE);

    /* LF: TIM2 PA0 PA1 */
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource0, GPIO_AF_TIM2);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource1, GPIO_AF_TIM2);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* LB: TIM3 PA6 PA7 */
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource6, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource7, GPIO_AF_TIM3);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* RB: TIM4 PB6 PB7 */
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource6, GPIO_AF_TIM4);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource7, GPIO_AF_TIM4);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* RF: TIM8 PC6 PC7 */
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource6, GPIO_AF_TIM8);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource7, GPIO_AF_TIM8);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    TIM_TimeBaseStructure.TIM_Prescaler = 0;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_Period = 0xFFFF;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;

    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure);
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure);
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseStructure);
    TIM_TimeBaseInit(TIM8, &TIM_TimeBaseStructure);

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

    TIM_SetCounter(TIM2, ENCODER_MID);
    TIM_SetCounter(TIM3, ENCODER_MID);
    TIM_SetCounter(TIM4, ENCODER_MID);
    TIM_SetCounter(TIM8, ENCODER_MID);

    TIM_Cmd(TIM2, ENABLE);
    TIM_Cmd(TIM3, ENABLE);
    TIM_Cmd(TIM4, ENABLE);
    TIM_Cmd(TIM8, ENABLE);
}


/* =========================
   编码器清零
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
}


/* =========================
   获取四个编码器速度
   每 50ms 调用一次：
   speed_xx = 每 50ms 编码器计数增量
   ========================= */
void Encoder_GetSpeed(void)
{
    raw_lf = TIM_GetCounter(TIM2);
    raw_lb = TIM_GetCounter(TIM3);
    raw_rb = TIM_GetCounter(TIM4);
    raw_rf = TIM_GetCounter(TIM8);

    delta_lf_raw = (int16_t)((int32_t)raw_lf - ENCODER_MID);
    delta_lb_raw = (int16_t)((int32_t)raw_lb - ENCODER_MID);
    delta_rb_raw = (int16_t)((int32_t)raw_rb - ENCODER_MID);
    delta_rf_raw = (int16_t)((int32_t)raw_rf - ENCODER_MID);

    speed_lf = ENC_LF_DIR * delta_lf_raw;
    speed_lb = ENC_LB_DIR * delta_lb_raw;
    speed_rb = ENC_RB_DIR * delta_rb_raw;
    speed_rf = ENC_RF_DIR * delta_rf_raw;

    pos_lf += speed_lf;
    pos_lb += speed_lb;
    pos_rb += speed_rb;
    pos_rf += speed_rf;

    TIM_SetCounter(TIM2, ENCODER_MID);
    TIM_SetCounter(TIM3, ENCODER_MID);
    TIM_SetCounter(TIM4, ENCODER_MID);
    TIM_SetCounter(TIM8, ENCODER_MID);
}


/* =========================
   四轮 PID 清零
   ========================= */
void PID_ClearAll(void)
{
    error_lf = 0;
    error_lb = 0;
    error_rb = 0;
    error_rf = 0;

    last_error_lf = 0;
    last_error_lb = 0;
    last_error_rb = 0;
    last_error_rf = 0;

    integral_lf = 0.0f;
    integral_lb = 0.0f;
    integral_rb = 0.0f;
    integral_rf = 0.0f;

    derivative_lf = 0.0f;
    derivative_lb = 0.0f;
    derivative_rb = 0.0f;
    derivative_rf = 0.0f;

    pwm_lf = 0;
    pwm_lb = 0;
    pwm_rb = 0;
    pwm_rf = 0;
}


/* =========================
   四轮速度 PID 计算
   ========================= */
void PID_CalcAll(void)
{
    float output_lf;
    float output_lb;
    float output_rb;
    float output_rf;

    error_lf = target_lf - speed_lf;
    error_lb = target_lb - speed_lb;
    error_rb = target_rb - speed_rb;
    error_rf = target_rf - speed_rf;

    integral_lf += error_lf;
    integral_lb += error_lb;
    integral_rb += error_rb;
    integral_rf += error_rf;

    integral_lf = Limit_Float(integral_lf, -3000.0f, 3000.0f);
    integral_lb = Limit_Float(integral_lb, -3000.0f, 3000.0f);
    integral_rb = Limit_Float(integral_rb, -3000.0f, 3000.0f);
    integral_rf = Limit_Float(integral_rf, -3000.0f, 3000.0f);

    derivative_lf = error_lf - last_error_lf;
    derivative_lb = error_lb - last_error_lb;
    derivative_rb = error_rb - last_error_rb;
    derivative_rf = error_rf - last_error_rf;

    output_lf = kp_lf * error_lf + ki_lf * integral_lf + kd_lf * derivative_lf;
    output_lb = kp_lb * error_lb + ki_lb * integral_lb + kd_lb * derivative_lb;
    output_rb = kp_rb * error_rb + ki_rb * integral_rb + kd_rb * derivative_rb;
    output_rf = kp_rf * error_rf + ki_rf * integral_rf + kd_rf * derivative_rf;

    pwm_lf = Limit_Int16((int32_t)output_lf, -PWM_MAX, PWM_MAX);
    pwm_lb = Limit_Int16((int32_t)output_lb, -PWM_MAX, PWM_MAX);
    pwm_rb = Limit_Int16((int32_t)output_rb, -PWM_MAX, PWM_MAX);
    pwm_rf = Limit_Int16((int32_t)output_rf, -PWM_MAX, PWM_MAX);

    last_error_lf = error_lf;
    last_error_lb = error_lb;
    last_error_rb = error_rb;
    last_error_rf = error_rf;
}


/* =========================
   应用四轮 PWM
   ========================= */
void Motor_ApplyAll(void)
{
    Motor_SetSpeed(MOTOR_LF, pwm_lf);
    Motor_SetSpeed(MOTOR_LB, pwm_lb);
    Motor_SetSpeed(MOTOR_RB, pwm_rb);
    Motor_SetSpeed(MOTOR_RF, pwm_rf);
}


/* =========================
   主函数
   ========================= */
int main(void)
{
    Motor_GPIO_Init();
    Motor_PWM_Init();

    Encoder_Init();
    Encoder_Clear();

    PID_ClearAll();

    Motor_StopAll();
    Delay_ms(1000);

    while (1)
    {
        /*
        每 50ms 执行一次四轮速度闭环
        */

        Encoder_GetSpeed();

        if (pid_enable)
        {
            PID_CalcAll();
            Motor_ApplyAll();
        }
        else
        {
            Motor_StopAll();
            PID_ClearAll();
        }

        /*
        Watch 里重点添加：

        target_lf  speed_lf  error_lf  pwm_lf
        target_lb  speed_lb  error_lb  pwm_lb
        target_rb  speed_rb  error_rb  pwm_rb
        target_rf  speed_rf  error_rf  pwm_rf

        kp_lf ki_lf kd_lf
        kp_lb ki_lb kd_lb
        kp_rb ki_rb kd_rb
        kp_rf ki_rf kd_rf

        integral_lf
        integral_lb
        integral_rb
        integral_rf

        pid_enable

        初始目标：
        四个 target 都是 100。

        正常现象：
        四个 speed 都应该稳定在 90~110 附近。
        四个 pwm 不一定一样，这是正常的。
        */

        Delay_ms(50);
    }
}
Watch 里先添加这些
target_lf
speed_lf
error_lf
pwm_lf

target_lb
speed_lb
error_lb
pwm_lb

target_rb
speed_rb
error_rb
pwm_rb

target_rf
speed_rf
error_rf
pwm_rf

pid_enable
判断是否成功
四个轮子悬空，运行后正常应该是：

target_lf = 100，speed_lf 接近 100
target_lb = 100，speed_lb 接近 100
target_rb = 100，speed_rb 接近 100
target_rf = 100，speed_rf 接近 100
允许有波动，比如：

90 ~ 110
都可以接受。

如果某一个轮子速度明显上不去，比如一直 70、80，把对应轮子的 ki_xx 从 0.25 改到 0.30。
如果某一个轮子来回抖动很大，把对应轮子的 kp_xx 从 3.0 改到 2.5。


a50f26fa-c177-4d82-9cf3-66032313d60a.png
e40193ee-50a3-4652-af47-41f09c285677.png
741c941d-6bee-4073-8343-14f77b9b8e24.png

你这三张图说明：四轮 PID 代码能运行，但现在四个轮子一起跑时，左前轮已经接近“满 PWM 也跑不上去”了。

你的数据是：

target_lf	speed_lf	pwm_lf	integral_lf	判断
50	51	692	2783	能达到 50，但 PWM 很大
100	46	839	3000	PWM 已满，速度上不去
150	56	839	3000	PWM 已满，速度上不去
关键看这个：

pwm_lf = 839
839 是我们设置的最大 PWM。也就是说程序已经“油门踩到底”了，但 speed_lf 还是只有 46~56。

先不要继续调大 PID
现在不是 kp、ki 太小的问题。因为：

pwm_lf 已经到最大 839
PID 再怎么加大，输出也不能超过 839。

现在优先检查这几件事。

第一步：确认车是不是四轮悬空
四轮 PID 测试时，车必须这样：

四个轮子全部悬空
不能放地上跑
不能轮子蹭桌子
不能有线卡住轮子
如果轮子接触桌面或者线缠住，速度会明显上不去，PWM 就会顶满。

第二步：Watch 加上四个轮子的速度和 PWM
你现在只看了左前轮。四轮 PID 必须同时看这些：

target_lf
speed_lf
pwm_lf

target_lb
speed_lb
pwm_lb

target_rb
speed_rb
pwm_rb

target_rf
speed_rf
pwm_rf
看一下是不是四个轮子都出现：

pwm = 839，但 speed 只有几十
如果四个都是这样，大概率是供电不够 / 电池电压掉了 / TB6612 限流 / 轮子负载太大。

如果只有左前轮这样，才是左前轮单独的问题，比如电机阻力、线接触、电机损坏、编码器测速异常。

第三步：先把四个目标速度都设成 50
不要只改 target_lf。

在 Watch 里把这四个都改成：

target_lf = 50
target_lb = 50
target_rb = 50
target_rf = 50
然后观察四个速度。

正常应该是：

speed_lf ≈ 50
speed_lb ≈ 50
speed_rb ≈ 50
speed_rf ≈ 50
先不要测 100、150。你现在四轮一起跑，100 对当前供电/负载来说可能太高了。

第四步：改目标值前先清 PID 积分
你刚才 integral_lf 已经累到 3000 了。
所以你每次改目标值前，先这样操作：

1. 在 Watch 里把 pid_enable 改成 0
2. 等轮子停下来
3. 改 target_lf / target_lb / target_rb / target_rf
4. 再把 pid_enable 改成 1
因为代码里：

pid_enable = 0
时会执行：

Motor_StopAll();
PID_ClearAll();
这样积分会清零，不然积分会一直残留，导致你看到的 pwm_lf 很大。

现在建议你这样测
先做低速四轮同步测试：

pid_enable = 0

target_lf = 50
target_lb = 50
target_rb = 50
target_rf = 50

pid_enable = 1
然后看：

speed_lf / speed_lb / speed_rb / speed_rf
pwm_lf / pwm_lb / pwm_rb / pwm_rf
如果四个速度都能稳定在 45~55，四轮 PID 初步通过。

如果目标 50 都需要 pwm 接近 700~839，也能跑，但是说明当前电机供电余量不大，后面真实落地速度目标就不能定太高。

结论
你现在不是代码方向错，也不是 PID 没跑，而是：

四轮同时运行时，PWM 已经顶满，速度上不去。
所以下一步不是调 PID，而是先确认：

四轮悬空
电池电压够
线没有卡轮子
四个 target 都设成 50
pid_enable 先 0 再 1 清积分
然后把四个轮子的 speed_xx 和 pwm_xx 截图发我。



pwm\_lb

转换为写作模块

已转换：

pwm_lb


7b08c7da-0b85-4084-a14d-7bbacf493ab1.png
void Delay_ms(uint32_t xms);

/* =========================
   电机参数
   ========================= */
#define PWM_MAX 839

#define MOTOR_LF  1
#define MOTOR_LB  2
#define MOTOR_RB  3
#define MOTOR_RF  4

/* =========================
   编码器参数
   ========================= */
#define ENCODER_MID 30000

#define ENC_LF_DIR    1
#define ENC_LB_DIR    1
#define ENC_RB_DIR   -1
#define ENC_RF_DIR   -1

/* =========================
   Watch 观察变量
   ========================= */

/* 目标速度，单位：每 50ms 编码器计数 */
volatile int32_t target_lf = 100;
volatile int32_t target_lb = 100;
volatile int32_t target_rb = 100;
volatile int32_t target_rf = 100;

/* 编码器原始计数 */
volatile uint16_t raw_lf = 0;
volatile uint16_t raw_lb = 0;
volatile uint16_t raw_rb = 0;
volatile uint16_t raw_rf = 0;

/* 原始增量 */
volatile int16_t delta_lf_raw = 0;
volatile int16_t delta_lb_raw = 0;
volatile int16_t delta_rb_raw = 0;
volatile int16_t delta_rf_raw = 0;

/* 修正后的实际速度 */
volatile int32_t speed_lf = 0;
volatile int32_t speed_lb = 0;
volatile int32_t speed_rb = 0;
volatile int32_t speed_rf = 0;

/* 累计位置 */
volatile int32_t pos_lf = 0;
volatile int32_t pos_lb = 0;
volatile int32_t pos_rb = 0;
volatile int32_t pos_rf = 0;

/* PID 误差 */
volatile int32_t error_lf = 0;
volatile int32_t error_lb = 0;
volatile int32_t error_rb = 0;
volatile int32_t error_rf = 0;

volatile int32_t last_error_lf = 0;
volatile int32_t last_error_lb = 0;
volatile int32_t last_error_rb = 0;
volatile int32_t last_error_rf = 0;

/* PID 参数：先四轮统一用左前轮调通的参数 */
volatile float kp_lf = 3.0f;
volatile float ki_lf = 0.25f;
volatile float kd_lf = 0.0f;

volatile float kp_lb = 3.0f;
volatile float ki_lb = 0.25f;
volatile float kd_lb = 0.0f;

volatile float kp_rb = 3.0f;
volatile float ki_rb = 0.25f;
volatile float kd_rb = 0.0f;

volatile float kp_rf = 3.0f;
volatile float ki_rf = 0.25f;
volatile float kd_rf = 0.0f;

/* 积分项 */在以上参数下测试成功了

记忆已更新
成功，这一步可以确认：四轮速度 PID 已经初步调通。

你现在的稳定参数先固定为：

kp = 3.0f
ki = 0.25f
kd = 0.0f
积分限幅 = ±3000
PWM_MAX = 839
周期 = 50ms
target = 100
你的结果大概是：

LF：target=100，speed=101，pwm=446
LB：target=100，error=0，pwm=454
RB：target=100，speed=100，pwm=449
RF：target=100，speed=100，pwm=468
这说明四个轮子的闭环输出都在 400 多，比较接近，状态是正常的。

不过你 Watch 里最后一行：

speed_lb  <cannot evaluate>
这个不是程序问题，因为 error_lb = 0、pwm_lb = 454 已经说明 speed_lb 在代码里正常参与 PID 了。大概率是 Watch 里这个变量名输错了，可能把小写字母 l 输成了数字 1。把这一行删掉，重新输入：

speed_lb
注意是：

speed_小写L b
不是：

speed_数字1 b
下一步：不要继续调 PID，先做“落地低速直线测试”
现在四轮架空 PID 通过了，下一步要验证小车放地上能不能低速直走。

先把目标速度降下来，不要一上来 100：

target_lf = 50;
target_lb = 50;
target_rb = 50;
target_rf = 50;
测试顺序：

1. 小车放地上
2. 前方留出 1~2 米空间
3. 手随时准备断电
4. pid_enable = 1
5. 观察小车是否缓慢直线前进
如果能直走，说明底盘闭环第一阶段成功。

如果偏左或偏右，先不要改 PID 参数，改左右目标速度：

// 如果小车往左偏：说明左边慢或右边快
target_lf = 55;
target_lb = 55;
target_rb = 50;
target_rf = 50;

// 如果小车往右偏：说明右边慢或左边快
target_lf = 50;
target_lb = 50;
target_rb = 55;
target_rf = 55;
建议现在提交一次
这个版本很重要：

git add .
git commit -m "test: tune four wheel speed PID"
git push
下一步就是把现在的测试代码整理成正式模块：motor.c / encoder.c / pid.c / chassis.c，然后写 Car_Forward_PID(speed) 这种正式底盘函数。


我现在把车头换了一个方向，应该只要改一下映射吧？

对，如果你只是把“哪一边算车头”换了，没有重新插电机线和编码器线，那就不要改底层驱动，只改底盘逻辑映射。

重点：不要改这些已经测试成功的底层参数：

#define MOTOR_LF  1
#define MOTOR_LB  2
#define MOTOR_RB  3
#define MOTOR_RF  4

#define ENC_LF_DIR    1
#define ENC_LB_DIR    1
#define ENC_RB_DIR   -1
#define ENC_RF_DIR   -1
这些代表的是旧物理位置，已经校准好了，不要动。

假设你现在是把原来的车尾当新车头，也就是车头旋转了 180°，那么新旧位置关系是：

新车头方向下的位置	对应原来的轮子
新左前 LF	原右后 RB
新左后 LB	原右前 RF
新右后 RB	原左前 LF
新右前 RF	原左后 LB
而且还有一个关键点：

新前进方向 = 原后退方向
所以不仅是换位置，还要整体取反号。

最推荐做法：加一个底盘映射函数
不要直接改 Motor_SetSpeed()，不要改 PID 里面的电机 case。

在你的四轮 PID 代码里，加入下面这个函数：

void Chassis_SetWheelTarget(int32_t new_lf,
                            int32_t new_lb,
                            int32_t new_rb,
                            int32_t new_rf)
{
    /*
    当前情况：
    新车头 = 原车尾

    新 LF = 原 RB
    新 LB = 原 RF
    新 RB = 原 LF
    新 RF = 原 LB

    同时：
    新前进 = 原后退
    所以要加负号
    */

    target_rb = -new_lf;
    target_rf = -new_lb;
    target_lf = -new_rb;
    target_lb = -new_rf;
}
然后以后你不要直接手写：

target_lf = 50;
target_lb = 50;
target_rb = 50;
target_rf = 50;
而是用：

Chassis_SetWheelTarget(50, 50, 50, 50);
这表示：按新车头方向前进，四轮目标速度都是 50。

再封装几个动作函数
void Car_Forward_PID(int32_t speed)
{
    Chassis_SetWheelTarget(speed, speed, speed, speed);
}

void Car_Backward_PID(int32_t speed)
{
    Chassis_SetWheelTarget(-speed, -speed, -speed, -speed);
}

void Car_TurnLeft_PID(int32_t speed)
{
    Chassis_SetWheelTarget(-speed, -speed, speed, speed);
}

void Car_TurnRight_PID(int32_t speed)
{
    Chassis_SetWheelTarget(speed, speed, -speed, -speed);
}

void Car_SetDifferential_PID(int32_t left_speed, int32_t right_speed)
{
    Chassis_SetWheelTarget(left_speed, left_speed, right_speed, right_speed);
}
你现在立刻测试的话
如果还没有加这个映射函数，只是在原来代码里手动改 Watch：

想让新车头方向前进，原来的四个 target 应该设成负数：

target_lf = -50;
target_lb = -50;
target_rb = -50;
target_rf = -50;
因为现在新前进就是原后退。

结论
你这次不要改：

Motor_SetSpeed()
ENC_LF_DIR
ENC_LB_DIR
ENC_RB_DIR
ENC_RF_DIR
只在上层加一个 新车头方向映射函数：

target_rb = -new_lf;
target_rf = -new_lb;
target_lf = -new_rb;
target_lb = -new_rf;
这样最稳，底层已经验证成功的东西不破坏。


还是说我把新的方向的小车位置	程序编号	TB6612通道	正数 speed
左前轮 LF	接Motor 1	A	让车前进 
左后轮 LB	接Motor 2	B	让车前进 
右前轮 RF接	Motor 4	D	让车前进 
右后轮 RB接	Motor 3	C	让车前进？？

如果你只是把车头换到原来的车尾方向，没有重新插电机线，那么你写的这个表 不对。

你写的是：

新左前 LF -> Motor 1 / A
新左后 LB -> Motor 2 / B
新右前 RF -> Motor 4 / D
新右后 RB -> Motor 3 / C
这个其实还是原来的车头方向映射。

情况 1：只是把“原车尾”当成新车头
这种最常见。也就是车没有重新接线，只是现在认为另一头是车头。

那么新的映射应该是：

新车头方向下的位置	实际对应原来的轮子	程序编号	TB6612通道
新左前 LF	原右后 RB	Motor 3	C
新左后 LB	原右前 RF	Motor 4	D
新右前 RF	原左后 LB	Motor 2	B
新右后 RB	原左前 LF	Motor 1	A
也就是：

新 LF = Motor 3 / C
新 LB = Motor 4 / D
新 RF = Motor 2 / B
新 RB = Motor 1 / A
而且还要注意：

新前进方向 = 原后退方向
所以不要只换编号，还要加负号。

推荐你这样写映射函数
不要改 Motor_SetSpeed()，也不要改 ENC_LF_DIR。
直接在上层加这个函数：

void Chassis_SetTarget_NewFront(int32_t new_lf,
                                int32_t new_lb,
                                int32_t new_rf,
                                int32_t new_rb)
{
    /*
    新车头 = 原车尾

    新 LF = 原 RB -> target_rb
    新 LB = 原 RF -> target_rf
    新 RF = 原 LB -> target_lb
    新 RB = 原 LF -> target_lf

    新前进 = 原后退，所以全部加负号
    */

    target_rb = -new_lf;
    target_rf = -new_lb;
    target_lb = -new_rf;
    target_lf = -new_rb;
}
然后新车头方向前进就写：

Chassis_SetTarget_NewFront(50, 50, 50, 50);
新车头方向后退：

Chassis_SetTarget_NewFront(-50, -50, -50, -50);
新车头方向原地左转：

Chassis_SetTarget_NewFront(-50, -50, 50, 50);
新车头方向原地右转：

Chassis_SetTarget_NewFront(50, 50, -50, -50);
情况 2：你真的重新接线了
只有在你实际把线接成下面这样时，你写的表才对：

新车头位置	接到
新左前 LF	Motor 1 / A
新左后 LB	Motor 2 / B
新右前 RF	Motor 4 / D
新右后 RB	Motor 3 / C
并且你重新测试过：

Motor_SetSpeed(1, 正数) -> 新左前轮让车新方向前进
Motor_SetSpeed(2, 正数) -> 新左后轮让车新方向前进
Motor_SetSpeed(3, 正数) -> 新右后轮让车新方向前进
Motor_SetSpeed(4, 正数) -> 新右前轮让车新方向前进
如果你只是换了车头定义，没改线，就不要按这个表。

结论
你现在大概率应该用这个新映射：

新 LF = Motor 3 / C
新 LB = Motor 4 / D
新 RF = Motor 2 / B
新 RB = Motor 1 / A
并且新前进要取负号：

target_rb = -new_lf;
target_rf = -new_lb;
target_lb = -new_rf;
target_lf = -new_rb;
底层这些不要动：

#define ENC_LF_DIR    1
#define ENC_LB_DIR    1
#define ENC_RB_DIR   -1
#define ENC_RF_DIR   -1
因为它们已经测试成功了。



粘贴的文本 (1).txt
文档

粘贴的文本 (2).txt
文档
情况 2：你真的重新接线了

只有在你实际把线接成下面这样时，

新车头位置	接到
新左前 LF	Motor 1 / A
新左后 LB	Motor 2 / B
新右前 RF	Motor 4 / D
新右后 RB	Motor 3 / C。。并且代码如上，你整理出我的映射

对，如果你已经真的重新接线，并且现在新车头方向下：

新左前 LF 接 Motor 1 / A
新左后 LB 接 Motor 2 / B
新右后 RB 接 Motor 3 / C
新右前 RF 接 Motor 4 / D
那你的代码映射就可以整理成下面这样。你现在的代码里 MOTOR_LF=1, MOTOR_LB=2, MOTOR_RB=3, MOTOR_RF=4，以及四路 PWM/编码器配置都是按这个逻辑来的。


你的最终新车头映射表
新车头方向下的位置	程序编号	TB6612 通道	PWM 引脚	方向脚	编码器	正数 speed 的含义
新左前轮 LF	Motor 1	A	PE9 / TIM1_CH1	PD0 / PD1	TIM2 PA0/PA1	让车按新车头前进
新左后轮 LB	Motor 2	B	PE11 / TIM1_CH2	PD2 / PD3	TIM3 PA6/PA7	让车按新车头前进
新右后轮 RB	Motor 3	C	PE13 / TIM1_CH3	PD4 / PD5	TIM4 PB6/PB7	让车按新车头前进
新右前轮 RF	Motor 4	D	PE14 / TIM1_CH4	PD6 / PD7	TIM8 PC6/PC7	让车按新车头前进
所以代码里保留：

#define MOTOR_LF  1
#define MOTOR_LB  2
#define MOTOR_RB  3
#define MOTOR_RF  4
注意你的表里写的是：

右前轮 RF 接 Motor 4 / D
右后轮 RB 接 Motor 3 / C
这是对的，只是代码习惯通常先写 RB 再写 RF，也就是：

#define MOTOR_RB  3
#define MOTOR_RF  4
你的编码器方向参数也保留
如果重新接线后你已经测试成功，那这组也固定：

#define ENC_LF_DIR    1
#define ENC_LB_DIR    1
#define ENC_RB_DIR   -1
#define ENC_RF_DIR   -1
含义是：

新位置	编码器变量	前进方向时
新左前 LF	speed_lf	正数
新左后 LB	speed_lb	正数
新右后 RB	speed_rb	正数
新右前 RF	speed_rf	正数
你的四轮 PID 目标值含义
现在代码里的：

target_lf = 100;
target_lb = 100;
target_rb = 100;
target_rf = 100;
含义就是：

新左前轮速度目标 = 100
新左后轮速度目标 = 100
新右后轮速度目标 = 100
新右前轮速度目标 = 100
所以让小车按新车头方向前进，直接写：

target_lf = speed;
target_lb = speed;
target_rb = speed;
target_rf = speed;
让小车按新车头方向后退：

target_lf = -speed;
target_lb = -speed;
target_rb = -speed;
target_rf = -speed;
原地左转：

target_lf = -speed;
target_lb = -speed;
target_rb = speed;
target_rf = speed;
原地右转：

target_lf = speed;
target_lb = speed;
target_rb = -speed;
target_rf = -speed;
结论
你现在是情况 2：重新接线后重新定义车头，所以不用加“新旧车头转换函数”。

直接把这套作为最终底盘映射：

#define MOTOR_LF  1   // 新左前轮，A通道
#define MOTOR_LB  2   // 新左后轮，B通道
#define MOTOR_RB  3   // 新右后轮，C通道
#define MOTOR_RF  4   // 新右前轮，D通道

#define ENC_LF_DIR    1
#define ENC_LB_DIR    1
#define ENC_RB_DIR   -1
#define ENC_RF_DIR   -1
后续所有 LF / LB / RB / RF 都按新车头方向理解。


下一步

下一步做：把四轮 PID 封装成底盘动作函数，不要再手动改 target_lf / target_lb / target_rb / target_rf。

也就是以后用：

Car_Forward_PID(50);
Car_Backward_PID(50);
Car_TurnLeft_PID(50);
Car_TurnRight_PID(50);
Car_Stop_PID();
1. 在你的 pid_test.c 里加这些函数
放在 Motor_ApplyAll() 后面，main() 前面。

/* =========================
   底盘 PID 目标速度设置
   当前映射：
   LF = Motor 1 / A
   LB = Motor 2 / B
   RB = Motor 3 / C
   RF = Motor 4 / D

   speed > 0 表示按新车头方向前进
   ========================= */

void Chassis_SetTarget(int32_t lf, int32_t lb, int32_t rb, int32_t rf)
{
    target_lf = lf;
    target_lb = lb;
    target_rb = rb;
    target_rf = rf;
}

void Car_Forward_PID(int32_t speed)
{
    Chassis_SetTarget(speed, speed, speed, speed);
}

void Car_Backward_PID(int32_t speed)
{
    Chassis_SetTarget(-speed, -speed, -speed, -speed);
}

void Car_TurnLeft_PID(int32_t speed)
{
    Chassis_SetTarget(-speed, -speed, speed, speed);
}

void Car_TurnRight_PID(int32_t speed)
{
    Chassis_SetTarget(speed, speed, -speed, -speed);
}

void Car_SetDifferential_PID(int32_t left_speed, int32_t right_speed)
{
    Chassis_SetTarget(left_speed, left_speed, right_speed, right_speed);
}

void Car_Stop_PID(void)
{
    Chassis_SetTarget(0, 0, 0, 0);
}
2. 把 main() 改成动作测试版
先不要放地上，先架空测试动作方向。

把你现在的 main() 改成下面这样：

int main(void)
{
    Motor_GPIO_Init();
    Motor_PWM_Init();

    Encoder_Init();
    Encoder_Clear();

    PID_ClearAll();

    Motor_StopAll();
    Delay_ms(1000);

    pid_enable = 1;

    while (1)
    {
        /*
        测试动作顺序：
        1. 前进
        2. 停止
        3. 后退
        4. 停止
        5. 原地左转
        6. 停止
        7. 原地右转
        8. 停止
        */

        Car_Forward_PID(50);
        Delay_ms(3000);

        Car_Stop_PID();
        Delay_ms(1500);

        Car_Backward_PID(50);
        Delay_ms(3000);

        Car_Stop_PID();
        Delay_ms(1500);

        Car_TurnLeft_PID(50);
        Delay_ms(3000);

        Car_Stop_PID();
        Delay_ms(1500);

        Car_TurnRight_PID(50);
        Delay_ms(3000);

        Car_Stop_PID();
        Delay_ms(3000);
    }
}
3. Watch 里看这些
target_lf
target_lb
target_rb
target_rf

speed_lf
speed_lb
speed_rb
speed_rf

pwm_lf
pwm_lb
pwm_rb
pwm_rf

pid_enable
4. 判断动作是否正确
车架空时看轮子方向：

动作	正常轮子方向
Car_Forward_PID(50)	四个轮子都让车按新车头前进
Car_Backward_PID(50)	四个轮子都让车按新车头后退
Car_TurnLeft_PID(50)	左边后退，右边前进
Car_TurnRight_PID(50)	左边前进，右边后退
如果这四个动作都对，下一步才是放地上低速直线测试。
先用 Car_Forward_PID(30)，不要一开始用 50 或 100。



粘贴的文本 (1).txt
文档
为什么烧进去没有反应

原因找到了：你现在的 main() 只是在改目标速度，没有让 PID 循环继续运行。

你现在代码是这种逻辑：

Car_Forward_PID(50);
Delay_ms(3000);
但是 Car_Forward_PID(50) 只是执行：

target_lf = 50;
target_lb = 50;
target_rb = 50;
target_rf = 50;
它不会直接让电机转。真正让电机转的是这三句：

Encoder_GetSpeed();
PID_CalcAll();
Motor_ApplyAll();
你之前四轮 PID 成功的版本里，while(1) 每 50ms 都在执行这三句；现在动作测试版里，Delay_ms(3000) 期间 CPU 一直在延时，没有执行 PID 和 Motor_ApplyAll()，所以烧进去看起来就“没有反应”。你当前文件里确实是动作函数后面直接 Delay_ms(...)，而不是周期性执行 PID。


你要加两个函数
把下面这两个函数放在 Car_Stop_PID() 后面，main() 前面：

/* =========================
   底盘 PID 周期更新
   每 50ms 调用一次
   ========================= */
void Chassis_Update(void)
{
    Encoder_GetSpeed();

    if (pid_enable)
    {
        PID_CalcAll();
        Motor_ApplyAll();
    }
    else
    {
        Motor_StopAll();
        PID_ClearAll();
    }
}

/* =========================
   运行一段时间
   duration_ms：持续时间，单位 ms
   ========================= */
void Chassis_RunMs(uint32_t duration_ms)
{
    uint32_t i;
    uint32_t count;

    count = duration_ms / 50;

    for (i = 0; i < count; i++)
    {
        Chassis_Update();
        Delay_ms(50);
    }
}
然后把你的 main() 完整替换成这个
int main(void)
{
    Motor_GPIO_Init();
    Motor_PWM_Init();

    Encoder_Init();
    Encoder_Clear();

    PID_ClearAll();

    Motor_StopAll();
    Delay_ms(1000);

    pid_enable = 1;

    while (1)
    {
        /*
        测试动作顺序：
        1. 前进
        2. 停止
        3. 后退
        4. 停止
        5. 原地左转
        6. 停止
        7. 原地右转
        8. 停止
        */

        PID_ClearAll();
        Car_Forward_PID(50);
        Chassis_RunMs(3000);

        Car_Stop_PID();
        Chassis_RunMs(1500);

        PID_ClearAll();
        Car_Backward_PID(50);
        Chassis_RunMs(3000);

        Car_Stop_PID();
        Chassis_RunMs(1500);

        PID_ClearAll();
        Car_TurnLeft_PID(50);
        Chassis_RunMs(3000);

        Car_Stop_PID();
        Chassis_RunMs(1500);

        PID_ClearAll();
        Car_TurnRight_PID(50);
        Chassis_RunMs(3000);

        Car_Stop_PID();
        Chassis_RunMs(3000);
    }
}
为什么这样就会动？
原来：

Car_Forward_PID(50);
Delay_ms(3000);
只是设置目标，然后干等 3 秒。

现在：

Car_Forward_PID(50);
Chassis_RunMs(3000);
是每 50ms 执行一次：

Encoder_GetSpeed();
PID_CalcAll();
Motor_ApplyAll();
所以 PID 会不断计算 pwm_lf / pwm_lb / pwm_rb / pwm_rf，再真正输出到电机。

烧录后 Watch 看这些
target_lf
target_lb
target_rb
target_rf

speed_lf
speed_lb
speed_rb
speed_rf

pwm_lf
pwm_lb
pwm_rb
pwm_rf
正常现象：

前进阶段：四个 target 都是 50，四个 pwm 变成正数
停止阶段：四个 target 都是 0，四个 speed 慢慢回 0
后退阶段：四个 target 都是 -50，四个 pwm 变成负数
这次先把车架空测，确认四个动作方向都对后，再落地低速测。


#include "stm32f4xx.h"

/*
电机接线：

STBY -> PE0

Motor 1 / A / 左前轮 LF:
PWMA -> PE9 TIM1_CH1
AIN1 -> PD0
AIN2 -> PD1

Motor 2 / B / 左后轮 LB:
PWMB -> PE11 TIM1_CH2
BIN1 -> PD2
BIN2 -> PD3

Motor 3 / C / 右后轮 RB:
PWMC -> PE13 TIM1_CH3
CIN1 -> PD4
CIN2 -> PD5

Motor 4 / D / 右前轮 RF:
PWMD -> PE14 TIM1_CH4
DIN1 -> PD6
DIN2 -> PD7

编码器接线：

左前轮 LF：E1A -> PA0 TIM2_CH1
左前轮 LF：E1B -> PA1 TIM2_CH2

左后轮 LB：E2A -> PA6 TIM3_CH1
左后轮 LB：E2B -> PA7 TIM3_CH2

右后轮 RB：E3A -> PB6 TIM4_CH1
右后轮 RB：E3B -> PB7 TIM4_CH2

右前轮 RF：E4A -> PC6 TIM8_CH1
右前轮 RF：E4B -> PC7 TIM8_CH2
*/

/* Delay.c 里已经有 Delay_ms，这里只声明，不重复定义 */
void Delay_ms(uint32_t xms);

/* =========================
电机参数
========================= */
#define PWM_MAX 839

#define MOTOR_LF 1 // Motor 1 / A / 左前轮
#define MOTOR_LB 2 // Motor 2 / B / 左后轮
#define MOTOR_RB 3 // Motor 3 / C / 右后轮
#define MOTOR_RF 4 // Motor 4 / D / 右前轮

/* =========================
编码器参数
========================= */
#define ENCODER_MID 30000

/*
编码器方向修正：
目标：轮子让小车前进时，speed_xx 为正数。

你已经确认：
LF = +1
LB = +1
RB = -1
RF = -1
*/
#define ENC_LF_DIR 1
#define ENC_LB_DIR 1
#define ENC_RB_DIR -1
#define ENC_RF_DIR -1

/* =========================
Watch 观察变量
========================= */

/* 当前正在测试哪个电机 */
volatile uint8_t test_motor = 0;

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

/* 修正方向后的速度，单位：每 100ms 编码器计数 */
volatile int32_t speed_lf = 0;
volatile int32_t speed_lb = 0;
volatile int32_t speed_rb = 0;
volatile int32_t speed_rf = 0;

/* 修正方向后的累计位置 */
volatile int32_t pos_lf = 0;
volatile int32_t pos_lb = 0;
volatile int32_t pos_rb = 0;
volatile int32_t pos_rf = 0;

/* =========================
电机 GPIO 初始化
PD0~PD7: 方向控制
PE0: STBY
========================= */
void Motor_GPIO_Init(void)
{
GPIO_InitTypeDef GPIO_InitStructure;

RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);

/* PD0~PD7 方向控制 */
GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 |
                              GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7;
GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;
GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
GPIO_Init(GPIOD, &GPIO_InitStructure);

/* PE0 STBY */
GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
GPIO_Init(GPIOE, &GPIO_InitStructure);

/* 默认全部停止 */
GPIO_ResetBits(GPIOD, GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 |
                      GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7);

/* STBY 拉高，TB6612 工作 */
GPIO_SetBits(GPIOE, GPIO_Pin_0);
}

/* =========================
TIM1 PWM 初始化
PE9 -> TIM1_CH1 -> PWMA
PE11 -> TIM1_CH2 -> PWMB
PE13 -> TIM1_CH3 -> PWMC
PE14 -> TIM1_CH4 -> PWMD
========================= */
void Motor_PWM_Init(void)
{
GPIO_InitTypeDef GPIO_InitStructure;
TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
TIM_OCInitTypeDef TIM_OCInitStructure;

RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);
RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

GPIO_PinAFConfig(GPIOE, GPIO_PinSource9,  GPIO_AF_TIM1);
GPIO_PinAFConfig(GPIOE, GPIO_PinSource11, GPIO_AF_TIM1);
GPIO_PinAFConfig(GPIOE, GPIO_PinSource13, GPIO_AF_TIM1);
GPIO_PinAFConfig(GPIOE, GPIO_PinSource14, GPIO_AF_TIM1);

GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_11 | GPIO_Pin_13 | GPIO_Pin_14;
GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
GPIO_Init(GPIOE, &GPIO_InitStructure);

/*
   假设系统时钟 168MHz:
   PWM频率 = 168MHz / (9 + 1) / (839 + 1) = 20kHz
*/
TIM_TimeBaseStructure.TIM_Prescaler = 9;
TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
TIM_TimeBaseStructure.TIM_Period = PWM_MAX;
TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStructure);

TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
TIM_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Disable;
TIM_OCInitStructure.TIM_Pulse = 0;
TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
TIM_OCInitStructure.TIM_OCNPolarity = TIM_OCNPolarity_High;
TIM_OCInitStructure.TIM_OCIdleState = TIM_OCIdleState_Reset;
TIM_OCInitStructure.TIM_OCNIdleState = TIM_OCNIdleState_Reset;

TIM_OC1Init(TIM1, &TIM_OCInitStructure);
TIM_OC2Init(TIM1, &TIM_OCInitStructure);
TIM_OC3Init(TIM1, &TIM_OCInitStructure);
TIM_OC4Init(TIM1, &TIM_OCInitStructure);

TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
TIM_OC2PreloadConfig(TIM1, TIM_OCPreload_Enable);
TIM_OC3PreloadConfig(TIM1, TIM_OCPreload_Enable);
TIM_OC4PreloadConfig(TIM1, TIM_OCPreload_Enable);

TIM_ARRPreloadConfig(TIM1, ENABLE);

/* TIM1 是高级定时器，必须开启主输出 */
TIM_CtrlPWMOutputs(TIM1, ENABLE);

TIM_Cmd(TIM1, ENABLE);
}

/* =========================
设置电机速度
speed > 0：让对应轮子使小车前进
speed < 0：让对应轮子使小车后退
========================= */
void Motor_SetSpeed(uint8_t motor, int16_t speed)
{
uint16_t duty;

if (speed > PWM_MAX)
    speed = PWM_MAX;

if (speed < -PWM_MAX)
    speed = -PWM_MAX;

if (speed >= 0)
    duty = speed;
else
    duty = -speed;

switch (motor)
{
    case 1:
        /* Motor 1 / A / 左前轮 LF
           PWMA PE9, AIN1 PD0, AIN2 PD1
        */
        if (speed > 0)
        {
            GPIO_SetBits(GPIOD, GPIO_Pin_0);
            GPIO_ResetBits(GPIOD, GPIO_Pin_1);
        }
        else if (speed < 0)
        {
            GPIO_ResetBits(GPIOD, GPIO_Pin_0);
            GPIO_SetBits(GPIOD, GPIO_Pin_1);
        }
        else
        {
            GPIO_ResetBits(GPIOD, GPIO_Pin_0);
            GPIO_ResetBits(GPIOD, GPIO_Pin_1);
        }
        TIM_SetCompare1(TIM1, duty);
        break;

    case 2:
        /* Motor 2 / B / 左后轮 LB
           PWMB PE11, BIN1 PD2, BIN2 PD3
           你已经校准过：正数让车前进
        */
        if (speed > 0)
        {
            GPIO_ResetBits(GPIOD, GPIO_Pin_2);
            GPIO_SetBits(GPIOD, GPIO_Pin_3);
        }
        else if (speed < 0)
        {
            GPIO_SetBits(GPIOD, GPIO_Pin_2);
            GPIO_ResetBits(GPIOD, GPIO_Pin_3);
        }
        else
        {
            GPIO_ResetBits(GPIOD, GPIO_Pin_2);
            GPIO_ResetBits(GPIOD, GPIO_Pin_3);
        }
        TIM_SetCompare2(TIM1, duty);
        break;

    case 3:
        /* Motor 3 / C / 右后轮 RB
           PWMC PE13, CIN1 PD4, CIN2 PD5
           你已经校准过：正数让车前进
        */
        if (speed > 0)
        {
            GPIO_SetBits(GPIOD, GPIO_Pin_5);
            GPIO_ResetBits(GPIOD, GPIO_Pin_4);
        }
        else if (speed < 0)
        {
            GPIO_ResetBits(GPIOD, GPIO_Pin_5);
            GPIO_SetBits(GPIOD, GPIO_Pin_4);
        }
        else
        {
            GPIO_ResetBits(GPIOD, GPIO_Pin_5);
            GPIO_ResetBits(GPIOD, GPIO_Pin_4);
        }
        TIM_SetCompare3(TIM1, duty);
        break;

    case 4:
        /* Motor 4 / D / 右前轮 RF
           PWMD PE14, DIN1 PD6, DIN2 PD7
        */
        if (speed > 0)
        {
            GPIO_SetBits(GPIOD, GPIO_Pin_6);
            GPIO_ResetBits(GPIOD, GPIO_Pin_7);
        }
        else if (speed < 0)
        {
            GPIO_ResetBits(GPIOD, GPIO_Pin_6);
            GPIO_SetBits(GPIOD, GPIO_Pin_7);
        }
        else
        {
            GPIO_ResetBits(GPIOD, GPIO_Pin_6);
            GPIO_ResetBits(GPIOD, GPIO_Pin_7);
        }
        TIM_SetCompare4(TIM1, duty);
        break;

    default:
        break;
}
}

/* =========================
停止全部电机
========================= */
void Motor_StopAll(void)
{
Motor_SetSpeed(1, 0);
Motor_SetSpeed(2, 0);
Motor_SetSpeed(3, 0);
Motor_SetSpeed(4, 0);
}

/* =========================
编码器初始化
========================= */
void Encoder_Init(void)
{
GPIO_InitTypeDef GPIO_InitStructure;
TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
TIM_ICInitTypeDef TIM_ICInitStructure;

/* GPIO 时钟 */
RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

/* 定时器时钟 */
RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM8, ENABLE);

/* TIM2：PA0 / PA1，左前轮 LF */
GPIO_PinAFConfig(GPIOA, GPIO_PinSource0, GPIO_AF_TIM2);
GPIO_PinAFConfig(GPIOA, GPIO_PinSource1, GPIO_AF_TIM2);

GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
GPIO_Init(GPIOA, &GPIO_InitStructure);

/* TIM3：PA6 / PA7，左后轮 LB */
GPIO_PinAFConfig(GPIOA, GPIO_PinSource6, GPIO_AF_TIM3);
GPIO_PinAFConfig(GPIOA, GPIO_PinSource7, GPIO_AF_TIM3);

GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
GPIO_Init(GPIOA, &GPIO_InitStructure);

/* TIM4：PB6 / PB7，右后轮 RB */
GPIO_PinAFConfig(GPIOB, GPIO_PinSource6, GPIO_AF_TIM4);
GPIO_PinAFConfig(GPIOB, GPIO_PinSource7, GPIO_AF_TIM4);

GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
GPIO_Init(GPIOB, &GPIO_InitStructure);

/* TIM8：PC6 / PC7，右前轮 RF */
GPIO_PinAFConfig(GPIOC, GPIO_PinSource6, GPIO_AF_TIM8);
GPIO_PinAFConfig(GPIOC, GPIO_PinSource7, GPIO_AF_TIM8);

GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
GPIO_Init(GPIOC, &GPIO_InitStructure);

/* 定时器基础配置 */
TIM_TimeBaseStructure.TIM_Prescaler = 0;
TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
TIM_TimeBaseStructure.TIM_Period = 0xFFFF;
TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;

TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure);
TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure);
TIM_TimeBaseInit(TIM4, &TIM_TimeBaseStructure);
TIM_TimeBaseInit(TIM8, &TIM_TimeBaseStructure);

/* 编码器模式 */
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

/* 输入滤波 */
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

/* 计数器归中 */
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
}

/* =========================
获取编码器速度
main 里每 100ms 调一次：
speed_xx = 每 100ms 编码器计数增量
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

/* 重新归中，准备下一周期测速 */
TIM_SetCounter(TIM2, ENCODER_MID);
TIM_SetCounter(TIM3, ENCODER_MID);
TIM_SetCounter(TIM4, ENCODER_MID);
TIM_SetCounter(TIM8, ENCODER_MID);
}

/* =========================
单电机测试函数
motor: 1/2/3/4
pwm: 建议先 200
========================= */
void Test_OneMotor(uint8_t motor, int16_t pwm)
{
uint8_t i;

Motor_StopAll();
Encoder_Clear();
Delay_ms(500);

test_motor = motor;

Motor_SetSpeed(motor, pwm);

/*
   电机运行 2 秒，
   每 100ms 读一次编码器。
*/
for (i = 0; i < 20; i++)
{
    Encoder_GetSpeed();
    Delay_ms(100);
}

Motor_StopAll();

/*
   停止后再读 1 秒，观察速度是否回到 0 附近。
*/
for (i = 0; i < 10; i++)
{
    Encoder_GetSpeed();
    Delay_ms(100);
}

test_motor = 0;
}

/* =========================
//主函数
//========================= */
//int main(void)
//{
//Motor_GPIO_Init();
//Motor_PWM_Init();

//Encoder_Init();
//Encoder_Clear();

//Motor_StopAll();
//Delay_ms(1000);

//while (1)
//{
//    /*
//    Watch 里添加：

//    test_motor

//    speed_lf
//    speed_lb
//    speed_rb
//    speed_rf

//    pos_lf
//    pos_lb
//    pos_rb
//    pos_rf

//    正常结果：

//    test_motor = 1 时：
//    左前轮转，speed_lf > 0，其他 speed 接近 0

//    test_motor = 2 时：
//    左后轮转，speed_lb > 0，其他 speed 接近 0

//    test_motor = 3 时：
//    右后轮转，speed_rb > 0，其他 speed 接近 0

//    test_motor = 4 时：
//    右前轮转，speed_rf > 0，其他 speed 接近 0
//    */

//    Test_OneMotor(MOTOR_LF, 200);
//    Delay_ms(1000);

//    Test_OneMotor(MOTOR_LB, 200);
//    Delay_ms(1000);

//    Test_OneMotor(MOTOR_RB, 200);
//    Delay_ms(1000);

//    Test_OneMotor(MOTOR_RF, 200);
//    Delay_ms(2000);
//}
//}


