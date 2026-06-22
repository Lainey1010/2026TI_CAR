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
volatile int32_t target_lf = 50;
volatile int32_t target_lb = 50;
volatile int32_t target_rb = 50;
volatile int32_t target_rf = 50;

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
///* =========================
//   主函数
//   ========================= */
//int main(void)
//{
//    Motor_GPIO_Init();
//    Motor_PWM_Init();

//    Encoder_Init();
//    Encoder_Clear();

//    PID_ClearAll();

//    Motor_StopAll();
//    Delay_ms(1000);

//    pid_enable = 1;

//    while (1)
//    {
//        PID_ClearAll();
//        Car_Forward_PID(30);
//        Chassis_RunMs(2000);

//        Car_Stop_PID();
//        Chassis_RunMs(3000);
//    }
//}