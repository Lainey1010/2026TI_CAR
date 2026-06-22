#include "stm32f4xx.h"
void Delay_ms(uint32_t xms);
#define PWM_MAX 839   // 20kHz PWM, 占空比范围 0~839

/* =========================
   简单延时
   ========================= */

/* =========================
   GPIO方向脚初始化
   PD0~PD7: 电机方向
   PE0: STBY
   ========================= */
void Motor_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);

    // PD0~PD7 方向控制
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 |
                                  GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOD, &GPIO_InitStructure);

    // PE0 STBY
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_Init(GPIOE, &GPIO_InitStructure);

    // 默认全部停止
    GPIO_ResetBits(GPIOD, GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 |
                          GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7);

    // STBY 拉高，TB6612开始工作
    GPIO_SetBits(GPIOE, GPIO_Pin_0);
}

/* =========================
   TIM1 PWM初始化
   PE9  -> TIM1_CH1 -> PWMA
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

    // PE9 PE11 PE13 PE14 复用为 TIM1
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
       假设系统时钟 168MHz
       TIM1时钟约168MHz
       PWM频率 = 168MHz / (Prescaler+1) / (Period+1)
              = 168MHz / 10 / 840
              = 20kHz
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

    // 高级定时器 TIM1 必须加这一句，否则没有PWM输出
    TIM_CtrlPWMOutputs(TIM1, ENABLE);

    TIM_Cmd(TIM1, ENABLE);
}

/* =========================
   设置PWM占空比
   motor: 1=A, 2=B, 3=C, 4=D
   duty: 0~PWM_MAX
   ========================= */
void Motor_SetPWM(uint8_t motor, uint16_t duty)
{
    if (duty > PWM_MAX) duty = PWM_MAX;

    switch (motor)
    {
        case 1:
            TIM_SetCompare1(TIM1, duty);
            break;
        case 2:
            TIM_SetCompare2(TIM1, duty);
            break;
        case 3:
            TIM_SetCompare3(TIM1, duty);
            break;
        case 4:
            TIM_SetCompare4(TIM1, duty);
            break;
        default:
            break;
    }
}

/* =========================
   设置电机速度
   speed范围：-839 ~ +839
   正数正转，负数反转，0停止
   ========================= */
void Motor_SetSpeed(uint8_t motor, int16_t speed)
{
    uint16_t duty;

    if (speed > PWM_MAX) speed = PWM_MAX;
    if (speed < -PWM_MAX) speed = -PWM_MAX;

    if (speed >= 0)
    {
        duty = speed;
    }
    else
    {
        duty = -speed;
    }

    switch (motor)
    {
        case 1: // A电机：PD0 AIN1，PD1 AIN2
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

       case 2: // B电机：PD2 BIN1，PD3 BIN2，左后轮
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

        case 3: // C电机：PD4 CIN1，PD5 CIN2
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

        case 4: // D电机：PD6 DIN1，PD7 DIN2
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
#define MOTOR_LF  1   // 左前轮 A
#define MOTOR_LB  2   // 左后轮 B
#define MOTOR_RB  3   // 右后轮 C
#define MOTOR_RF  4   // 右前轮 D

void Car_Forward(int16_t speed)
{
    Motor_SetSpeed(MOTOR_LF, speed);
    Motor_SetSpeed(MOTOR_LB, speed);
    Motor_SetSpeed(MOTOR_RB, speed);
    Motor_SetSpeed(MOTOR_RF, speed);
}

void Car_Backward(int16_t speed)
{
    Motor_SetSpeed(MOTOR_LF, -speed);
    Motor_SetSpeed(MOTOR_LB, -speed);
    Motor_SetSpeed(MOTOR_RB, -speed);
    Motor_SetSpeed(MOTOR_RF, -speed);
}

void Car_TurnLeft(int16_t speed)
{
    Motor_SetSpeed(MOTOR_LF, -speed);
    Motor_SetSpeed(MOTOR_LB, -speed);
    Motor_SetSpeed(MOTOR_RB, speed);
    Motor_SetSpeed(MOTOR_RF, speed);
}

void Car_TurnRight(int16_t speed)
{
    Motor_SetSpeed(MOTOR_LF, speed);
    Motor_SetSpeed(MOTOR_LB, speed);
    Motor_SetSpeed(MOTOR_RB, -speed);
    Motor_SetSpeed(MOTOR_RF, -speed);
}

void Car_SetDifferentialSpeed(int16_t left_speed, int16_t right_speed)
{
    Motor_SetSpeed(MOTOR_LF, left_speed);
    Motor_SetSpeed(MOTOR_LB, left_speed);

    Motor_SetSpeed(MOTOR_RB, right_speed);
    Motor_SetSpeed(MOTOR_RF, right_speed);
}

void Car_Stop(void)
{
    Motor_StopAll();
}
///* =========================
//   主函数测试
//   ========================= */
//int main(void)
//{
//    Motor_GPIO_Init();
//    Motor_PWM_Init();

//    Car_Stop();
//    Delay_ms(1000);

//    while (1)
//    {
////        // 前进
////        Car_Forward(250);
////        Delay_ms(2000);
////        Car_Stop();
////        Delay_ms(1000);

////        // 后退
////        Car_Backward(250);
////        Delay_ms(2000);
////        Car_Stop();
////        Delay_ms(1000);

////        // 原地左转
////        Car_TurnLeft(250);
////        Delay_ms(1500);
////        Car_Stop();
////        Delay_ms(1000);

////        // 原地右转
////        Car_TurnRight(250);
////        Delay_ms(1500);
////        Car_Stop();
////        Delay_ms(1000);

////        // 左侧慢，右侧快：小车向左缓弯
////        Car_SetDifferentialSpeed(150, 300);
////        Delay_ms(2000);
////        Car_Stop();
////        Delay_ms(1000);

//        // 左侧快，右侧慢：小车向右缓弯
//        Car_SetDifferentialSpeed(300, 150);
//        Delay_ms(2000);
//        Car_Stop();
//        Delay_ms(2000);
//    }
//}