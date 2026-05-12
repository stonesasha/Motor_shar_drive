/*
 * lir208.h
 *
 *  Created on: Feb 3, 2025
 *      Author: kucheryaviiai
 */


#pragma once

#include "stm32g4xx_hal.h"

typedef struct encoder encoder;

typedef struct encoder_ops
{
	void (*handler)(struct encoder*);
} encoder_ops;

typedef struct encoder
{
	const struct 		encoder_ops* ops;
	uint8_t 			first_start_flag;

	uint8_t 			state;

	uint8_t 			data[6];
	uint8_t 			data_r[6];
	float 				speed;
	float 				speed_rpm;

	int16_t 			encoder_offset;
	uint16_t 			current_position;  // Текущее положение
	uint16_t 			previous_position ; // Предыдущее положение

	uint32_t 			max_jump_th;
	uint32_t 			max_value;

	uint8_t 			mag_error;

	SPI_HandleTypeDef* 	spi;
} encoder;

void encoder_init(encoder *encoder, SPI_HandleTypeDef *spi);
