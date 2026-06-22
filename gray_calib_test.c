#include "stm32f4xx.h"
#include "No_Mcu_Ganv_Grayscale_Sensor_Config.h"
#include "adc.h"
#include <stdio.h>
#pragma import(__use_no_semihosting)

struct __FILE
{
    int handle;
};

FILE __stdout;

void _sys_exit(int x)
{
    x = x;
}

int fputc(int ch, FILE *f)
{
    USART_SendData(USART1, (uint8_t)ch);

    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);

    return ch;
}
/*
感为无 MCU 八路灰度校准程序

接线：
AD0 -> PE1
AD1 -> PE2
AD2 -> PE3
OUT -> PC0 / ADC1_IN10

串口：
USART1_TX -> PA9
GND 共地
波特率 115200
*/

void Delay_ms(uint32_t xms);

/* 临时参考值，只是为了初始化官方库 */
unsigned short gray_white_ref[8] = {
    2500, 2500, 2500, 2500,
    2500, 2500, 2500, 2500
};

unsigned short gray_black_ref[8] = {
    800, 800, 800, 800,
    800, 800, 800, 800
};

No_MCU_Sensor gray_sensor;

volatile unsigned short gray_analog[8] = {0};
volatile unsigned short gray_normal[8] = {0};
volatile unsigned char gray_digital = 0;


/* =========================
   USART1 初始化
   PA9  -> TX
   PA10 -> RX
   ========================= */
void USART1_Init_115200(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = 115200;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;

    USART_Init(USART1, &USART_InitStructure);
    USART_Cmd(USART1, ENABLE);
}




/* =========================
   感为地址线 GPIO 初始化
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
   更新一次灰度数据
   ========================= */
void Gray_Update(void)
{
    No_Mcu_Ganv_Sensor_Task_Without_tick(&gray_sensor);

    gray_digital = Get_Digtal_For_User(&gray_sensor);

    Get_Anolog_Value(&gray_sensor, (unsigned short *)gray_analog);
    Get_Normalize_For_User(&gray_sensor, (unsigned short *)gray_normal);
}


/* =========================
   打印当前 8 路模拟值
   ========================= */
void Gray_PrintAnalog(void)
{
    printf("A0=%4d A1=%4d A2=%4d A3=%4d A4=%4d A5=%4d A6=%4d A7=%4d\r\n",
           gray_analog[0],
           gray_analog[1],
           gray_analog[2],
           gray_analog[3],
           gray_analog[4],
           gray_analog[5],
           gray_analog[6],
           gray_analog[7]);
}


/* =========================
   采样平均值
   sample_num：采样次数
   avg[8]：保存平均结果
   ========================= */
void Gray_GetAverage(uint16_t sample_num, unsigned short avg[8])
{
    uint32_t sum[8] = {0};
    uint16_t i;

    for (i = 0; i < sample_num; i++)
    {
        Gray_Update();

        sum[0] += gray_analog[0];
        sum[1] += gray_analog[1];
        sum[2] += gray_analog[2];
        sum[3] += gray_analog[3];
        sum[4] += gray_analog[4];
        sum[5] += gray_analog[5];
        sum[6] += gray_analog[6];
        sum[7] += gray_analog[7];

        Delay_ms(10);
    }

    avg[0] = sum[0] / sample_num;
    avg[1] = sum[1] / sample_num;
    avg[2] = sum[2] / sample_num;
    avg[3] = sum[3] / sample_num;
    avg[4] = sum[4] / sample_num;
    avg[5] = sum[5] / sample_num;
    avg[6] = sum[6] / sample_num;
    avg[7] = sum[7] / sample_num;
}


/* =========================
   打印数组
   ========================= */
void Gray_PrintArray(const char *name, unsigned short value[8])
{
    printf("%s[8] = {%d, %d, %d, %d, %d, %d, %d, %d};\r\n",
           name,
           value[0],
           value[1],
           value[2],
           value[3],
           value[4],
           value[5],
           value[6],
           value[7]);
}


/* =========================
   主函数
   ========================= */
int main(void)
{
    unsigned short white_avg[8];
    unsigned short black_avg[8];

    USART1_Init_115200();

    Ganv_Gray_GPIO_Init();
    adc_init();

    No_MCU_Ganv_Sensor_Init(&gray_sensor, gray_white_ref, gray_black_ref);

    printf("\r\n========== Ganv 8-Gray Sensor Calibration ==========\r\n");
    printf("USART1 PA9, 115200\r\n");
    printf("AD0=PE1, AD1=PE2, AD2=PE3, OUT=PC0 ADC1_IN10\r\n\r\n");

    printf("Step 1: Put sensor on WHITE background.\r\n");
    printf("Sampling will start after 3 seconds...\r\n\r\n");

    Delay_ms(3000);

    Gray_GetAverage(100, white_avg);

    printf("WHITE average result:\r\n");
    Gray_PrintArray("gray_white_ref", white_avg);
    printf("\r\n");

    printf("Step 2: Put sensor on BLACK line/background.\r\n");
    printf("Sampling will start after 5 seconds...\r\n\r\n");

    Delay_ms(5000);

    Gray_GetAverage(100, black_avg);

    printf("BLACK average result:\r\n");
    Gray_PrintArray("gray_black_ref", black_avg);
    printf("\r\n");

    printf("Copy these two arrays back to your gray test / line tracking code.\r\n");
    printf("Then observe live analog values below:\r\n\r\n");

    while (1)
    {
        Gray_Update();
        Gray_PrintAnalog();
        Delay_ms(300);
    }
}