#ifndef __ADC_H
#define __ADC_H

#include "stm32f4xx.h"

void adc_init(void);
unsigned short adc_getValue(void);

#endif