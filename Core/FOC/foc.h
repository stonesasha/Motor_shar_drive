/*
 * motor.h
 *
 *  Created on: Jul 26, 2025
 *      Author: Пепельный
 */

#pragma once

#include "stm32g4xx_hal.h"

#define DIRECT_DIRECTION	1
#define REVERCE_DIRECTION 	-1

#define NUM_OF_POLE 				28
#define NUM_OF_POLE_PAIRS 			14
#define NUM_OF_COILS 				24

#define ENCODER_TO_ELECTRIC_SCALE   ((360.0f * NUM_OF_POLE_PAIRS) / 65536.0f)

#define BASE_PWM					0.50f
#define MAX_ADD_TO_BASE_PWM			0.45f
#define MAX_PWM						BASE_PWM + MAX_ADD_TO_BASE_PWM

#define PHASE_SHIFT_0 M_PI
#define PHASE_SHIFT_1 (-M_PI/3.0f)
#define PHASE_SHIFT_2 (M_PI/3.0f)

typedef struct foc foc;

typedef struct foc_ops
{
	void (*handler)(struct foc*, float, uint16_t);
}foc_ops;


typedef struct foc
{
	const struct foc_ops* ops;

	float 	rotor_electric_coordinat_degree;
	float	rotor_target_electric_coordinat_degree;
	float	rotor_target_electric_coordinat_rad;

	int8_t	direction;

	float	pwm_after_pid;
	float	cos_to_pwm_coef;

	float	phase_cos[3];

	float	pwm_koefs[3];


} foc;

void foc_init(foc *foc);
