/*
 * motor.c
 *
 *  Created on: Jul 26, 2025
 *      Author: Пепельный
 */
#include "motor.h"

#include "main.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <stdint.h>

static void motor_handler(motor *motor, uint16_t rotor_new_pos_enc, uint16_t rotor_new_target_pos_enc);
static float encoder_to_degree(uint16_t encoder_value);
static inline int32_t calculate_position_error(uint16_t current, uint16_t target);
static float calculate_normalized_error(uint16_t current, uint16_t target);

static const motor_ops motor_operations =
{
	.handler		= motor_handler,
};

void motor_init(motor* motor)
{
	motor->ops					= &motor_operations;
	motor->temperature 			= 0.0f;

	motor->rotor_pos_enc							= 0;
	motor->rotor_pos_degree							= 0;

	motor->rotor_target_pos_enc						= 0;
	motor->rotor_target_pos_degree					= 0;

	motor->rotor_pos_error_enc						= 0;
	motor->rotor_pos_error_normalized				= 0.0f;
}

static void motor_handler(motor *motor, uint16_t rotor_new_pos_enc, uint16_t rotor_new_target_pos_enc)
{
	// 1. Сохраняем новые значения
	motor->rotor_pos_enc            = rotor_new_pos_enc;
	motor->rotor_target_pos_enc     = rotor_new_target_pos_enc;

	// 2. Преобразуем в механические углы
	motor->rotor_pos_degree         = encoder_to_degree(motor->rotor_pos_enc);
	motor->rotor_target_pos_degree  = encoder_to_degree(motor->rotor_target_pos_enc);

	/*
	// 3. Текущий электрический угол
	motor->rotor_electric_coordinat_degree = encoder_to_electric_angle(motor->rotor_pos_enc);
	*/

	// 4. Вычисляем ошибку положения
	motor->rotor_pos_error_enc = calculate_position_error(motor->rotor_pos_enc, motor->rotor_target_pos_enc);

	// 5. Вычисляем НОРМАЛИЗОВАННУЮ ошибку [-1, 1]
	motor->rotor_pos_error_normalized = calculate_normalized_error(motor->rotor_pos_enc,
	                                                                   motor->rotor_target_pos_enc);
}


static float encoder_to_degree(uint16_t encoder_value)
{
    return (float)encoder_value * ENCODER_TO_ANGLE_SCALE;
}

static inline int32_t calculate_position_error(uint16_t current, uint16_t target)
{
    // 1. Вычисляем прямую разницу
    int32_t error = (int32_t)target - (int32_t)current;

    // 2. Корректируем если путь длиннее половины круга
    if (error > 32768) {
        // Через 0 вперед слишком далеко → идем назад (отрицательная ошибка)
    	error -= 65536;
    }
    else if (error < -32768) {
        // Через 0 назад слишком далеко → идем вперед (положительная ошибка)
    	error += 65536;
    }

    // Теперь diff всегда в диапазоне [-32768, 32767]
    // и имеет интуитивный знак:
    // diff > 0 = ВПЕРЕД, diff < 0 = НАЗАД
    return error;
}

static float calculate_normalized_error(uint16_t current, uint16_t target)
{
    // Используем твою существующую функцию для корректного расчета через 0
    int32_t raw_error = calculate_position_error(current, target);

    // Нормализуем в диапазон [-1, 1]
    // где 1.0 = максимальная ошибка 32768 единиц
    // -1.0 = максимальная ошибка -32768 единиц
    float normalized_error = (float)raw_error / ENCODER_HALF_RANGE;

    // Гарантируем, что в пределах [-1, 1]
    if (normalized_error > 1.0f) normalized_error = 1.0f;
    if (normalized_error < -1.0f) normalized_error = -1.0f;

    return normalized_error;
}



