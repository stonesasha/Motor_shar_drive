
#include "main.h"
#include "adc.h"
#include "string.h"
#include <stdlib.h>

static void pr_adc_handler(adcs* adc);
static void pr_adc_average_filter(adcs* adc);
static void pr_adc_median_filter(adcs* adc);
static void pr_insertion_sort(volatile uint16_t* arr, volatile uint8_t n);

static const adcs_ops adc_operations =
{
	.adc_handler 			= pr_adc_handler,
	.adc_average_filter 	= pr_adc_average_filter,
	.adc_median_filter		= pr_adc_median_filter,

	.insertion_sort			= pr_insertion_sort,
};

void adc_init(adcs *new_adc, ADC_HandleTypeDef* new_hadc, TIM_HandleTypeDef* htim, uint8_t num_of_channel)
{
    memset(new_adc, 0, sizeof(adcs));

    new_adc->hadc = new_hadc;
    new_adc->htim = htim;
    new_adc->num_of_channel = (num_of_channel > NUM_OF_MAX_CHANNEL) ? NUM_OF_MAX_CHANNEL : num_of_channel;
    new_adc->ops = &adc_operations;


    if (HAL_ADC_Start_DMA(new_adc->hadc, (uint32_t*)new_adc->channels, new_adc->num_of_channel) != HAL_OK) {
        Error_Handler();
    }

    HAL_TIM_Base_Start_IT(new_adc->htim);
}

static void pr_adc_handler(adcs* adc)
{
	adc->state = 0;
    HAL_ADC_Stop_DMA(adc->hadc);
    HAL_ADC_Start_DMA(adc->hadc, (uint32_t*)adc->channels, adc->num_of_channel);
    if (adc->start_mes > MEDIAN_FILTER_DEPTH) adc->start_mes = MEDIAN_FILTER_DEPTH;
    if (adc->start_mes_avr > AVERAGE_FILTER_DEPTH) adc->start_mes_avr = AVERAGE_FILTER_DEPTH;

    if (MEDIAN_FILTER_USE == 1) {
        adc->ops->adc_median_filter(adc);
    }

    if (AVERAGE_FILTER_USE == 1) {
    	adc->ops->adc_average_filter(adc);
    }
}

static void pr_adc_median_filter(adcs* adc)
{
    if (adc->start_mes < MEDIAN_FILTER_DEPTH)
    {
        // ��������� ����� ���������������
        for (uint8_t i = 0; i < adc->num_of_channel; i++) {
            adc->median_filter[i][adc->start_mes] = adc->channels[i];
        }

        // ������ �� ������������
        if (adc->start_mes < MEDIAN_FILTER_DEPTH) {
            adc->start_mes++;
        }

        // ���� ����� �������� �������, �������� ������ ��� ����������
        if (adc->start_mes == MEDIAN_FILTER_DEPTH) {
            for (uint8_t i = 0; i < adc->num_of_channel; i++) {

                memcpy((void*)adc->median_filter_sorted[i],
                      (const void*)adc->median_filter[i],
                      sizeof(adc->median_filter[i]));
            }
        }
    }
    else
    {
        for (uint8_t i = 0; i < adc->num_of_channel; i++)
        {
            // ����� �������� (FIFO)
            for (uint8_t j = 0; j < MEDIAN_FILTER_DEPTH - 1; j++) {
                adc->median_filter[i][j] = adc->median_filter[i][j + 1];
            }
            adc->median_filter[i][MEDIAN_FILTER_DEPTH - 1] = adc->channels[i];

            // �������� � ����� ��� ����������
            memcpy((void*)adc->median_filter_sorted[i],
                  (const void*)adc->median_filter[i],
                  sizeof(adc->median_filter[i]));

            // ���������� ����������� ���������� ������ qsort
            adc->ops->insertion_sort(adc->median_filter_sorted[i], MEDIAN_FILTER_DEPTH);

            // �������� �������
            adc->after_median_filter[i] = adc->median_filter_sorted[i][MEDIAN_FILTER_DEPTH / 2];

            if (AVERAGE_FILTER_USE == 0) {
                adc->final_num[i] = adc->after_median_filter[i];
            }
        }
    }
}

static void pr_adc_average_filter(adcs* adc)
{
    if (adc->start_mes_avr < AVERAGE_FILTER_DEPTH)
    {
        // ������������� ���� ��� ������ �������
        if (adc->start_mes_avr == 0) {
            for (uint8_t i = 0; i < adc->num_of_channel; i++) {
                adc->sum[i] = 0;
            }
        }

        for (uint8_t i = 0; i < adc->num_of_channel; i++)
        {
            uint16_t value = 0;
            if (MEDIAN_FILTER_USE == 1) {
                value = (adc->start_mes >= MEDIAN_FILTER_DEPTH)
                        ? adc->after_median_filter[i]
                        : adc->channels[i];
            } else {
                value = adc->channels[i];
            }

            adc->average_filter[i][adc->start_mes_avr] = value;
            adc->sum[i] += value;
        }

        // ������ �� ������������
        if (adc->start_mes_avr < AVERAGE_FILTER_DEPTH) {
            adc->start_mes_avr++;
        }
    }
    else
    {
        for (uint8_t i = 0; i < adc->num_of_channel; i++)
        {
            uint16_t oldest = adc->average_filter[i][0];

            // ����� ��������
            for (uint8_t j = 0; j < AVERAGE_FILTER_DEPTH - 1; j++) {
                adc->average_filter[i][j] = adc->average_filter[i][j + 1];
            }

            // ����� ��������
            uint16_t new_value = 0;
            if (MEDIAN_FILTER_USE == 1) {
                new_value = adc->after_median_filter[i];
            } else {
                new_value = adc->channels[i];
            }

            adc->average_filter[i][AVERAGE_FILTER_DEPTH - 1] = new_value;
            adc->sum[i] = adc->sum[i] - oldest + new_value;

            // ���������� ��������
            adc->after_average_filter[i] = (float)(adc->sum[i]) / (float)(AVERAGE_FILTER_DEPTH);
            adc->final_num[i] = (float)adc->after_average_filter[i]+0.001;
        }
    }
}

//qsort
static void pr_insertion_sort(volatile uint16_t* arr, volatile uint8_t n) {
    for (uint8_t i = 1; i < n; i++) {
        uint16_t key = arr[i];
        int8_t j = i - 1;

        while (j >= 0 && arr[j] > key) {
            arr[j + 1] = arr[j];
            j--;
        }
        arr[j + 1] = key;
    }
}
