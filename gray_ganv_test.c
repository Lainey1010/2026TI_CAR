#include "stm32f4xx.h"
#include "No_Mcu_Ganv_Grayscale_Sensor_Config.h"
#include "adc.h"

/*
感为无 MCU 八路灰度测试

推荐接线：

VCC -> 5V
GND -> GND

AD0 -> PE1
AD1 -> PE2
AD2 -> PE3
OUT -> PC0 / ADC1_IN10

注意：
如果 OUT 最高电压可能到 5V，PC0 前面要加分压，不能直接进 STM32 ADC。
*/

void Delay_ms(uint32_t xms);

/* =========================
   初始黑白参考值
   后面根据实际 analog 值再调整
   ========================= */
unsigned short gray_white_ref[8] = {
    2500, 2500, 2500, 2500,
    2500, 2500, 2500, 2500
};

unsigned short gray_black_ref[8] = {
    800, 800, 800, 800,
    800, 800, 800, 800
};

/* 传感器对象 */
No_MCU_Sensor gray_sensor;

/* Watch 观察变量 */
volatile unsigned short gray_analog[8] = {0};
volatile unsigned short gray_normal[8] = {0};
volatile unsigned char gray_digital = 0;

/*
g0~g7 是官方数字输出的每一位
一般：
1 表示白
0 表示黑

如果实际相反，后面再改判断逻辑。
*/
volatile uint8_t g0 = 0;
volatile uint8_t g1 = 0;
volatile uint8_t g2 = 0;
volatile uint8_t g3 = 0;
volatile uint8_t g4 = 0;
volatile uint8_t g5 = 0;
volatile uint8_t g6 = 0;
volatile uint8_t g7 = 0;

/* 黑线检测结果：1 表示该路检测到黑线 */
volatile uint8_t black_0 = 0;
volatile uint8_t black_1 = 0;
volatile uint8_t black_2 = 0;
volatile uint8_t black_3 = 0;
volatile uint8_t black_4 = 0;
volatile uint8_t black_5 = 0;
volatile uint8_t black_6 = 0;
volatile uint8_t black_7 = 0;

/*
gray_error：
负数：线在左边
0 附近：线在中间
正数：线在右边
*/
volatile int32_t gray_error = 0;
volatile int32_t gray_last_error = 0;

/* 检测到黑线的数量 */
volatile uint8_t gray_count = 0;

/* 丢线标志 */
volatile uint8_t gray_lost = 0;


/* =========================
   感为灰度地址线初始化
   AD0 -> PE1
   AD1 -> PE2
   AD2 -> PE3
   ========================= */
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


/* =========================
   根据官方 digital 结果计算循迹误差
   当前默认：
   bit = 0 表示黑线
   bit = 1 表示白底
   ========================= */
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


/* =========================
   主函数
   ========================= */
int main(void)
{
    Ganv_Gray_GPIO_Init();
    adc_init();

    /*
    使用黑白参考值初始化传感器。
    后面如果 digital 判断不准，就根据 gray_analog 实测值改 gray_white_ref / gray_black_ref。
    */
    No_MCU_Ganv_Sensor_Init(&gray_sensor, gray_white_ref, gray_black_ref);

    while (1)
    {
        /*
        官方无 tick 任务：
        每次调用会依次切换 AD0/AD1/AD2，并读取 OUT 的 ADC。
        */
        No_Mcu_Ganv_Sensor_Task_Without_tick(&gray_sensor);

        gray_digital = Get_Digtal_For_User(&gray_sensor);

        Get_Anolog_Value(&gray_sensor, (unsigned short *)gray_analog);
        Get_Normalize_For_User(&gray_sensor, (unsigned short *)gray_normal);

        Gray_CalcError_ByDigital();

        Delay_ms(20);
    }
}