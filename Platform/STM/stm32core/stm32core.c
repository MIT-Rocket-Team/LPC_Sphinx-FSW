#include "stm32core.h"
#include <sphinx_io.h>
#include <stm32h7xx_hal.h>

extern ADC_HandleTypeDef hadc3;

void MCUGetTemp(FC_Health* health) {
    uint32_t raw;
    if (HAL_ADC_Start(&hadc3) == HAL_OK &&
        HAL_ADC_PollForConversion(&hadc3, 10) == HAL_OK) {
        raw = HAL_ADC_GetValue(&hadc3);
        uint32_t vref_raw = HAL_ADC_GetValue(&hadc3);
        HAL_ADC_Stop(&hadc3);
        
        int vref_analog = __HAL_ADC_CALC_VREFANALOG_VOLTAGE(vref_raw, ADC_RESOLUTION_16B);
        int32_t temp_c = __HAL_ADC_CALC_TEMPERATURE(vref_analog, raw, ADC_RESOLUTION_16B);
        health->power_board_core_temp = temp_c;
    } else {
        health->power_board_core_temp = -1; // error
    }
}
