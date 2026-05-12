/*
 * motor.c
 *
 *  Created on: Jul 26, 2025
 *      Author: Пепельный
 */
#include "main.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <stdint.h>
#include "foc.h"

static void foc_handler(foc* foc, float, uint16_t);
static float encoder_to_electric_angle(uint16_t encoder_pos);
static float calculate_target_electric_angle(float current_elec_angle, int8_t direction);
static float cos_to_pwm_coef_calculation(float cos[3], float max_pwm);
static uint8_t pwms_check(float pwm_koefs[3], float max_pwm_add);
static float degree_to_rad(float angle_degree);


static const foc_ops foc_operations =
{
	.handler		= foc_handler,
};

void foc_init(foc* foc)
{
    if (foc == NULL) return;

    foc->ops	= &foc_operations;

    foc->rotor_electric_coordinat_degree			= 0;
	foc->rotor_target_electric_coordinat_degree		= 0;
	foc->rotor_target_electric_coordinat_rad		= 0;

	foc->direction									= 0;

	foc->pwm_after_pid								= 0;
	foc->cos_to_pwm_coef							= 0;

	foc->phase_cos[0] = 0.0f;
	foc->phase_cos[1] = 0.0f;
	foc->phase_cos[2] = 0.0f;

	foc->pwm_koefs[0] = 0.0f;
	foc->pwm_koefs[1] = 0.0f;
	foc->pwm_koefs[2] = 0.0f;
}

static void foc_handler(foc* foc, float pid_out, uint16_t enc_pos)
{
	if(pid_out > 1e-6f)
	{
	    foc->direction = DIRECT_DIRECTION;
	}
	else if(pid_out < -1e-6f)
	{
	    foc->direction = REVERCE_DIRECTION;
	} else
	{
	    foc->direction = 0;  // Стоп
	}

	if(foc->direction == 0)
	{
		foc->pwm_koefs[0] = BASE_PWM;
		foc->pwm_koefs[1] = BASE_PWM;
		foc->pwm_koefs[2] = BASE_PWM;
		return;  // Выходим раньше, не вычисляем углы
	}

	// 3. Текущий электрический угол
	foc->rotor_electric_coordinat_degree = encoder_to_electric_angle(enc_pos);

	// 6. ВЫЧИСЛЯЕМ ЦЕЛЕВОЙ ЭЛЕКТРИЧЕСКИЙ УГОЛ
	foc->rotor_target_electric_coordinat_degree = calculate_target_electric_angle(foc->rotor_electric_coordinat_degree, foc->direction);

	foc->pwm_after_pid	= MAX_ADD_TO_BASE_PWM * fabsf(pid_out);

	foc->rotor_target_electric_coordinat_rad = degree_to_rad(foc->rotor_target_electric_coordinat_degree);

	foc->phase_cos[0] = cosf(PHASE_SHIFT_0 - foc->rotor_target_electric_coordinat_rad);
	foc->phase_cos[1] = cosf(PHASE_SHIFT_1 + foc->rotor_target_electric_coordinat_rad);
	foc->phase_cos[2] = cosf(PHASE_SHIFT_2 + foc->rotor_target_electric_coordinat_rad);

	foc->cos_to_pwm_coef = cos_to_pwm_coef_calculation(foc->phase_cos, foc->pwm_after_pid);

	foc->pwm_koefs[0] = BASE_PWM + foc->cos_to_pwm_coef * foc->phase_cos[0];
	foc->pwm_koefs[1] = BASE_PWM + foc->cos_to_pwm_coef * foc->phase_cos[1];
	foc->pwm_koefs[2] = BASE_PWM + foc->cos_to_pwm_coef * foc->phase_cos[2];

	if(pwms_check(foc->pwm_koefs, foc->pwm_after_pid) == 1)
	{
		foc->pwm_koefs[0] = BASE_PWM;
		foc->pwm_koefs[1] = BASE_PWM;
		foc->pwm_koefs[2] = BASE_PWM;
	}
}

static float degree_to_rad(float angle_degree)
{
	return angle_degree * (M_PI / 180.0f);
}

static float encoder_to_electric_angle(uint16_t encoder_pos)
{
    float electric_angle = (float)encoder_pos * ENCODER_TO_ELECTRIC_SCALE;
    electric_angle = fmodf(electric_angle, 360.0f);

    if (electric_angle < 0.0f)
    {
        electric_angle += 360.0f;
    }

    return electric_angle;
}

static float calculate_target_electric_angle(float current_elec_angle, int8_t direction)
{
    float target_angle;

    if (direction == DIRECT_DIRECTION)
    {
        // Нужно двигаться ВПЕРЕД → создаем момент вперед
        // В синхронных машинах: для движения вперед отстаем на 90°
        target_angle = current_elec_angle - 90.0f;
    }
    else if (direction == REVERCE_DIRECTION)
    {
        // Нужно двигаться НАЗАД → создаем момент назад
        // Для движения назад опережаем на 90°
        target_angle = current_elec_angle + 90.0f;
    }
    else
    {
    	target_angle = current_elec_angle;  // угол без момента
    }

    // Нормализация угла к диапазону [0, 360)
    target_angle = fmodf(target_angle, 360.0f);

    if (target_angle < 0.0f) {
        target_angle += 360.0f;
    }

    return target_angle;
}

static float cos_to_pwm_coef_calculation(float cos[3], float max_pwm_add)
{
    // Находим максимум из 3-х значений
    float max_abs = fmaxf(fmaxf(fabsf(cos[0]), fabsf(cos[1])), fabsf(cos[2]));

    if (max_abs < 1e-6f) return 0.0f;  // защита от деления на 0

    return max_pwm_add / max_abs;
}

static uint8_t pwms_check(float pwm_koefs[3], float max_pwm_add)
{
    float max_pwm = BASE_PWM + max_pwm_add;
    float min_pwm = BASE_PWM - max_pwm_add;

    for(int i = 0; i < 3; i++) {
        if(pwm_koefs[i] > max_pwm || pwm_koefs[i] < min_pwm) {
            return 1;
        }
    }
    return 0;
}
