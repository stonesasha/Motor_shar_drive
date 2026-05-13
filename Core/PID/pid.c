/*
 * motor.c
 *
 *  Created on: Jul 26, 2025
 *      Author: Пепельный
 */
#include "pid.h"

#include "main.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <stdint.h>

static inline int32_t calculate_position_error(uint16_t current, uint16_t target);
static float calculate_normalized_error(uint16_t current, float target);
static void pid_handler(pid* pid, uint16_t current, float target);
static void pid_update(pid* pid);

static const pid_ops pid_operations =
{
	.handler		= pid_handler,
	.update			= pid_update,
};

void pid_init(pid* pid)
{
    if (pid == NULL) return;

    pid->ops	= &pid_operations;

    // Устанавливаем период дискретизации
    pid->dt = PID_DT_SECONDS;

    // Устанавливаем коэффициенты по умолчанию
    pid->k_p = 1.0f;
    pid->k_i = 0.1f;
    pid->k_d = 0.0001f;

    // Устанавливаем разумные ограничения по умолчанию
    pid->limits.integral_max   = 0.01f;
    pid->limits.derivative_max = 0.01f;     // по умолчанию без ограничения
    pid->limits.output_max     = 1.0f;     // -1..+1 диапазон

    // Инициализируем состояние
    pid->integral	 = 0.0f;
    pid->error		 = 0.0f;
    pid->prev_error	 = 0.0f;

    // Сбрасываем флаги
    pid->max_koef_flag.i = 0;
    pid->max_koef_flag.d = 0;
    pid->max_koef_flag.output = 0;

    // Обнуляем звенья
	pid->output 				= 0;
	pid->p_term					= 0;
	pid->i_term					= 0;
	pid->d_term					= 0;
}

static void pid_update(pid* pid)
{
	pid->integral				= 0.0f;
	pid->error					= 0.0f;
	pid->prev_error	 			= 0.0f;

	pid->max_koef_flag.i 		= 0;
	pid->max_koef_flag.d 		= 0;
	pid->max_koef_flag.output 	= 0;
	pid->output 				= 0;

	pid->p_term					= 0;
	pid->i_term					= 0;
	pid->d_term					= 0;
}

static void pid_handler(pid* pid, uint16_t current, float target)
{
	pid->error					= calculate_normalized_error(current, target);
	pid->max_koef_flag.i 		= 0;
	pid->max_koef_flag.d 		= 0;
	pid->max_koef_flag.output 	= 0;

    // P-составляющая
    pid->p_term = pid->k_p * pid->error;

    // I-составляющая
    pid->integral += pid->error * pid->dt;


    // Кламп интегратора
    if (pid->integral > pid->limits.integral_max)
    {
    	pid->integral = pid->limits.integral_max;
    	pid->max_koef_flag.i = 1;
    }
    else if (pid->integral < -pid->limits.integral_max)
    {
    	pid->integral = -pid->limits.integral_max;
    	pid->max_koef_flag.i = 2;
    }

    pid->i_term = pid->k_i * pid->integral;

    // D-составляющая
    pid->d_term = 0;
    if (pid->k_d > 1e-6f)
    {
        float derivative = (pid->error - pid->prev_error) / pid->dt;

        // Ограничение производной (если нужно)
        if (pid->limits.derivative_max > 0)
        {
            if (derivative > pid->limits.derivative_max)
            {
            	derivative = pid->limits.derivative_max;
            	pid->max_koef_flag.d = 1;
            }
            else if (derivative < -pid->limits.derivative_max)
            {
            	derivative = -pid->limits.derivative_max;
            	pid->max_koef_flag.d = 2;
            }
        }

        pid->d_term = pid->k_d * derivative;
    }

    // Суммирование
    pid->output = pid->p_term + pid->i_term + pid->d_term;

    // 5. Ограничение общего выхода
    if (pid->output > pid->limits.output_max)
    {
    	pid->output = pid->limits.output_max;
    	pid->max_koef_flag.output = 1;
    }
    else if (pid->output < -pid->limits.output_max)
    {
    	pid->output = -pid->limits.output_max;
    	pid->max_koef_flag.output = 2;
    }

    pid->prev_error = pid->error;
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

static float calculate_normalized_error(uint16_t current, float target)
{
    // Используем твою существующую функцию для корректного расчета через 0
    float raw_error = calculate_position_error(current, target);

    // Нормализуем в диапазон [-1, 1]
    // где 1.0 = максимальная ошибка 32768 единиц
    // -1.0 = максимальная ошибка -32768 единиц
    float normalized_error = (float)raw_error / ENCODER_HALF_RANGE;

    // Гарантируем, что в пределах [-1, 1]
    if (normalized_error > 1.0f) normalized_error = 1.0f;
    if (normalized_error < -1.0f) normalized_error = -1.0f;

    return normalized_error;
}
