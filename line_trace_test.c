#include "stm32f4xx.h"
#include "No_Mcu_Ganv_Grayscale_Sensor_Config.h"
#include "adc.h"
#include "pid_test.c"
/* =========================
   灰度传感器校准值
   ========================= */
unsigned short gray_white_ref[8] = {
    825, 1833, 3213, 2718,
    2686, 2313, 2605, 2103
};

unsigned short gray_black_ref[8] = {
    94, 96, 97, 98,
    99, 99, 99, 100
};

No_MCU_Sensor gray_sensor;

volatile unsigned short gray_analog[8] = {0};
volatile unsigned short gray_normal[8] = {0};
volatile unsigned char gray_digital = 0;

volatile uint8_t g0 = 0;
volatile uint8_t g1 = 0;
volatile uint8_t g2 = 0;
volatile uint8_t g3 = 0;
volatile uint8_t g4 = 0;
volatile uint8_t g5 = 0;
volatile uint8_t g6 = 0;
volatile uint8_t g7 = 0;

volatile uint8_t black_0 = 0;
volatile uint8_t black_1 = 0;
volatile uint8_t black_2 = 0;
volatile uint8_t black_3 = 0;
volatile uint8_t black_4 = 0;
volatile uint8_t black_5 = 0;
volatile uint8_t black_6 = 0;
volatile uint8_t black_7 = 0;

volatile int32_t gray_error = 0;
volatile int32_t gray_last_error = 0;
volatile uint8_t gray_count = 0;
volatile uint8_t gray_lost = 0;
/* =========================
   循迹控制参数
   ========================= */
volatile int32_t line_base_speed = 20;
volatile float line_kp = 0.05f;

volatile int32_t line_turn = 0;
volatile int32_t line_left_speed = 0;
volatile int32_t line_right_speed = 0;

volatile uint8_t line_enable = 1;
void Ganv_Gray_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOE, &GPIO_InitStructure);

    GPIO_ResetBits(GPIOE, GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3);
}
void Gray_Update(void)
{
    No_Mcu_Ganv_Sensor_Task_Without_tick(&gray_sensor);

    gray_digital = Get_Digtal_For_User(&gray_sensor);

    Get_Anolog_Value(&gray_sensor, (unsigned short *)gray_analog);
    Get_Normalize_For_User(&gray_sensor, (unsigned short *)gray_normal);
}


void Gray_CalcError_ByDigital(void)
{
    int32_t sum = 0;
    int32_t count = 0;

    g0 = (gray_digital >> 0) & 0x01;
    g1 = (gray_digital >> 1) & 0x01;
    g2 = (gray_digital >> 2) & 0x01;
    g3 = (gray_digital >> 3) & 0x01;
    g4 = (gray_digital >> 4) & 0x01;
    g5 = (gray_digital >> 5) & 0x01;
    g6 = (gray_digital >> 6) & 0x01;
    g7 = (gray_digital >> 7) & 0x01;

    /*
    你的黑白关系：
    白底 ADC 大，黑底 ADC 小。
    官方 digital 一般：
    1 = 白底
    0 = 黑线
    */
    black_0 = (g0 == 0) ? 1 : 0;
    black_1 = (g1 == 0) ? 1 : 0;
    black_2 = (g2 == 0) ? 1 : 0;
    black_3 = (g3 == 0) ? 1 : 0;
    black_4 = (g4 == 0) ? 1 : 0;
    black_5 = (g5 == 0) ? 1 : 0;
    black_6 = (g6 == 0) ? 1 : 0;
    black_7 = (g7 == 0) ? 1 : 0;

    if (black_0) { sum += -350; count++; }
    if (black_1) { sum += -250; count++; }
    if (black_2) { sum += -150; count++; }
    if (black_3) { sum +=  -50; count++; }
    if (black_4) { sum +=   50; count++; }
    if (black_5) { sum +=  150; count++; }
    if (black_6) { sum +=  250; count++; }
    if (black_7) { sum +=  350; count++; }

    gray_count = count;

    if (count == 0)
    {
        gray_lost = 1;
        gray_error = gray_last_error;
    }
    else
    {
        gray_lost = 0;
        gray_error = sum / count;
        gray_last_error = gray_error;
    }
}


int32_t Limit_Int32(int32_t value, int32_t min, int32_t max)
{
    if (value > max)
        return max;

    if (value < min)
        return min;

    return value;
}

void Line_Trace_UpdateTarget(void)
{
    if (gray_lost)
    {
        Car_Stop_PID();
        return;
    }

    /*
    gray_error < 0：黑线在左边
    gray_error > 0：黑线在右边

    turn < 0 时：
    左轮减速，右轮加速，小车向左修正。
    */
    line_turn = (int32_t)(line_kp * gray_error);

    line_turn = Limit_Int32(line_turn, -20, 20);

    line_left_speed  = line_base_speed + line_turn;
    line_right_speed = line_base_speed - line_turn;

    line_left_speed  = Limit_Int32(line_left_speed, -40, 40);
    line_right_speed = Limit_Int32(line_right_speed, -40, 40);

    Car_SetDifferential_PID(line_left_speed, line_right_speed);
}
int main(void)
{
    Motor_GPIO_Init();
    Motor_PWM_Init();

    Encoder_Init();
    Encoder_Clear();

    Ganv_Gray_GPIO_Init();
    adc_init();

    No_MCU_Ganv_Sensor_Init(&gray_sensor, gray_white_ref, gray_black_ref);

    PID_ClearAll();

    Motor_StopAll();
    Delay_ms(1000);

    pid_enable = 1;
    line_enable = 1;

    while (1)
    {
        Gray_Update();
        Gray_CalcError_ByDigital();

        if (line_enable)
        {
            Line_Trace_UpdateTarget();
        }
        else
        {
            Car_Stop_PID();
        }

        Chassis_Update();

        Delay_ms(50);
    }
}
