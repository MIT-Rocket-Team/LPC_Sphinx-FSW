#include "internal_temperature.h"

int32_t get_internal_temp() {

    HAL_ADC_Start(&hadc3);
    HAL_ADC_PollForConversion(&hadc3, 100);
    double adc_temp = HAL_ADC_GetValue(&hadc3);

    HAL_ADC_Start(&hadc3);
    HAL_ADC_PollForConversion(&hadc3, 100);
    double adc_vrefint = HAL_ADC_GetValue(&hadc3);
    
    HAL_ADC_Stop(&hadc3);

    uint32_t raw = adc_values; 
    int32_t sense_temp = __HAL_ADC_CALC_TEMPERATURE(adc_vrefint, raw, ADC_RESOLUTION_16B); 
    //3300mV = 3.3V
    //SYNTAX:__HAL_ADC_CALC_TEMPERATURE(__VREFANALOG_VOLTAGE__, __TEMPSENSOR_ADC_DATA__, __ADC_RESOLUTION__)
    return sense_temp;
}


"""
void process_adc() {
    // In discontinuous mode with NbrOfDiscConversion=1, each start triggers one rank.
    for (int i = 0; i < 4; i++) {//reads four channels
        HAL_ADC_Start(&hadc3);
        if (HAL_ADC_PollForConversion(&hadc3, 100) == HAL_OK) {
            adc_values[i] = HAL_ADC_GetValue(&hadc3);// read the result
            if (adc_values[i] > 0) HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET);
        }
        else {
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET);
        }
    }
    HAL_ADC_Stop(&hadc3);
}
"""