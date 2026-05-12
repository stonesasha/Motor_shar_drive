/*
 * motor.h
 *
 *  Created on: Jul 26, 2025
 *      Author: Пепельный
 */

#pragma once

#include "stm32g4xx_hal.h"

#define ENCODER_TO_ANGLE_SCALE      (360.0f / 65536.0f)

#define ENCODER_MAX_VALUE     65535.0f
#define ENCODER_HALF_RANGE    32768.0f  // 65535/2
#define ERROR_NORMALIZATION_FACTOR (1.0f / ENCODER_HALF_RANGE)  // для [-1, 1]


typedef struct motor motor;

typedef struct motor_ops
{
	void (*handler)(struct motor*, uint16_t, uint16_t);
}motor_ops;


typedef struct motor
{
	float		temperature;
	const struct motor_ops* 	ops;

	uint16_t	rotor_pos_enc;
	float		rotor_pos_degree;

	uint16_t	rotor_target_pos_enc;
	float		rotor_target_pos_degree;

	int32_t		rotor_pos_error_enc;

	float 		rotor_pos_error_normalized;
} motor;

void motor_init(motor *motor);
