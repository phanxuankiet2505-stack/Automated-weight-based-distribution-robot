#include "Hx711.h"

int32_t HX711_Offset = 0;
float HX711_Scale = 1.0;

// Delay microsecond
void HX711_DelayUS(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * (SystemCoreClock / 1000000);
    while (DWT->CYCCNT - start < cycles);
}

void HX711_Init(void)
{
    // SCK = 0
    HAL_GPIO_WritePin(HX711_SCK_GPIO, HX711_SCK_PIN, GPIO_PIN_RESET);

    // Enable DWT counter
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

// Read 24-bit raw data
int32_t HX711_ReadRaw(void)
{
    uint32_t data = 0;

    // Wait for data ready (DT = LOW)
    while(HAL_GPIO_ReadPin(HX711_DT_GPIO, HX711_DT_PIN));

    for (int i = 0; i < 24; i++)
    {
        HAL_GPIO_WritePin(HX711_SCK_GPIO, HX711_SCK_PIN, GPIO_PIN_SET);
        HX711_DelayUS(2);

        data = data << 1;

        HAL_GPIO_WritePin(HX711_SCK_GPIO, HX711_SCK_PIN, GPIO_PIN_RESET);
        HX711_DelayUS(2);

        if (HAL_GPIO_ReadPin(HX711_DT_GPIO, HX711_DT_PIN))
            data++;
    }

    // Gain 128 – 1 extra pulse
    HAL_GPIO_WritePin(HX711_SCK_GPIO, HX711_SCK_PIN, GPIO_PIN_SET);
    HX711_DelayUS(1);
    HAL_GPIO_WritePin(HX711_SCK_GPIO, HX711_SCK_PIN, GPIO_PIN_RESET);
    HX711_DelayUS(1);

    // Convert to signed 32bit
    if (data & 0x800000)
        data |= 0xFF000000;

    return (int32_t)data;
}

float HX711_ReadWeight(void)
{
    int32_t raw = HX711_ReadRaw();
    return (raw - HX711_Offset) / HX711_Scale;
}
