#pragma once


#include "stm32g4xx_hal.h"

#define ADC_SUPPLAY_48V_CHANNEL	2
#define ADC_SUPPLAY_12V_CHANNEL	1
#define ADC_SUPPLAY_5V_CHANNEL	0
#define ADC_CURRENT_IN_CHANNEL	1

#define ADC_MOT_TEMP_CHANNEL	0




#define NUM_OF_MAX_CHANNEL       5
#define MEDIAN_FILTER_DEPTH      5
#define AVERAGE_FILTER_DEPTH     10
#define MEDIAN_FILTER_USE        1
#define AVERAGE_FILTER_USE       1

typedef struct adcs adcs;

typedef struct adcs_ops
{
	void (*adc_handler)(adcs*);
	void (*adc_average_filter)(adcs*);
	void (*adc_median_filter)(adcs*);

	void (*insertion_sort)(volatile uint16_t*, volatile uint8_t);
} adcs_ops;

typedef struct adcs
{
    ADC_HandleTypeDef* hadc;
    TIM_HandleTypeDef* htim;

    volatile uint8_t state;
    volatile uint8_t start_mes;
    volatile uint8_t start_mes_avr;

    volatile uint8_t num_of_channel;
    volatile uint16_t channels[NUM_OF_MAX_CHANNEL];

    volatile uint16_t median_filter[NUM_OF_MAX_CHANNEL][MEDIAN_FILTER_DEPTH];
    volatile uint16_t median_filter_sorted[NUM_OF_MAX_CHANNEL][MEDIAN_FILTER_DEPTH];
    volatile uint16_t after_median_filter[NUM_OF_MAX_CHANNEL];

    volatile uint32_t sum[NUM_OF_MAX_CHANNEL];
    volatile uint16_t average_filter[NUM_OF_MAX_CHANNEL][AVERAGE_FILTER_DEPTH];
    volatile float after_average_filter[NUM_OF_MAX_CHANNEL];

    volatile float last_final_num[NUM_OF_MAX_CHANNEL];
    volatile float final_num[NUM_OF_MAX_CHANNEL];

    const struct adcs_ops* ops;
} adcs;

void adc_init(adcs *new_adc, ADC_HandleTypeDef* new_hadc, TIM_HandleTypeDef* htim, uint8_t num_of_channel);
