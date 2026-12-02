#ifndef __HX711_H
#define __HX711_H

#include "stm32f1xx_hal.h"

#define HX711_SCK_GPIO GPIOB
#define HX711_SCK_PIN GPIO_PIN_0

#define HX711_DT_GPIO GPIOB
#define HX711_DT_PIN GPIO_PIN_1

void HX711_Init(void);
int32_t HX711_ReadRaw(void);
float HX711_ReadWeight(void);
void HX711_DelayUS(uint32_t us);

extern int32_t HX711_Offset;
extern float HX711_Scale;

#endif
