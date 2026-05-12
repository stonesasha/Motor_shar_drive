/*
 * lir208.c
 *
 *  Created on: Feb 3, 2025
 *      Author: kucheryaviiai
 */
#include "encoder.h"

#include "main.h"
#include <string.h>
#include <stdlib.h>

static uint32_t filterPosition	(encoder *encoder, uint32_t result, uint32_t last_result);
static void encoder_handler		(encoder *encoder);
static inline uint16_t apply_encoder_offset(uint16_t raw_position, int16_t offset);

static const encoder_ops encoder_operations =
{
	.handler = encoder_handler,
};

void encoder_init(encoder *encoder, SPI_HandleTypeDef *spi)
{
	encoder->ops		= &encoder_operations;
	encoder->spi 		= spi;
	encoder->data[0] 	= 0x05;

	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
	HAL_Delay(100);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);

    HAL_SPI_TransmitReceive(encoder->spi, encoder->data, encoder->data_r, 5, 1000);

	encoder->data[0]			= 0x00;

	encoder->mag_error			= 0;
	encoder->max_jump_th 		= 1000;
	encoder->max_value   		= 65535;

	encoder->encoder_offset		= 0;
}

static void encoder_handler(encoder *encoder)
{

	HAL_SPI_TransmitReceive(encoder->spi, encoder->data, encoder->data_r, 4, 1000);

	uint8_t status = encoder->data_r[2];

	// Проверка статуса:
	if (status & 0x80)
	{
		encoder->mag_error = 1;
	  // Статус[7] = 1 → аномальное магнитное поле
	  // Обработать ошибку
	}
	else
	{
		encoder->mag_error = 0;
	}


	encoder->previous_position 	= encoder->current_position;

	uint16_t row_encoder_pos = encoder->data_r[0] * 0x100 + encoder->data_r[1];;
	encoder->current_position 	= apply_encoder_offset(row_encoder_pos, encoder->encoder_offset);
}

static uint32_t filterPosition(encoder *encoder, uint32_t result, uint32_t last_result)
{
    int32_t delta_raw = result - last_result;
    int32_t delta_overflow = (delta_raw > 0) ?
                            (delta_raw - (encoder->max_value + 1)) :
                            ((encoder->max_value + 1) + delta_raw);

    // Используем labs() для int32_t
    int32_t delta = (labs(delta_raw) < labs(delta_overflow)) ?
                    labs(delta_raw) :
                    labs(delta_overflow);

    if (delta > encoder->max_jump_th) {
        return last_result;
    } else {
        return result;
    }
}

static inline uint16_t apply_encoder_offset(uint16_t raw_position, int16_t offset)
{
    // Используем 16-битную арифметику с переносом
    uint16_t aligned = raw_position + (uint16_t)offset;  // Автоматический wrap-around

    return aligned;  // 16-битное сложение само нормализуется
}

