/*
 * motor.h
 *
 *  Created on: Jul 26, 2025
 *      Author: Пепельный
 */

#pragma once

#include "stm32g4xx_hal.h"

// Конфигурация HRTIM
#define HRTIM_PWM_FREQUENCY_HZ    48000.0f  // Частота ШИМ
#define HRTIM_REPETITION_COUNTER  7         // Счётчик повторений

// Расчёт периода ПИД в разных единицах
#define PID_DT_SECONDS    (1.0f / (HRTIM_PWM_FREQUENCY_HZ / (HRTIM_REPETITION_COUNTER + 1.0f))) // 1/6000
//#define PID_DT_MS         (1000.0f * PID_DT_SECONDS)   // 0.166667 мс
//#define PID_DT_US         (1000000.0f * PID_DT_SECONDS) // 166.667 мкс

#define ENCODER_HALF_RANGE    32768.0f  // 65535/2

typedef struct pid pid;

typedef struct pid_ops
{
	void (*handler)(struct pid*, uint16_t, float);
	void (*update)(struct pid*);
}pid_ops;


typedef struct pid
{
	const struct pid_ops* ops;

    // Коэффициенты
    float k_p, k_i, k_d;

    float p_term, i_term, d_term;

    // Состояние
    float integral;
    float error;
    float prev_error;

    // Ограничения
    struct
	{
        float integral_max;      // Анти-windup
        float derivative_max;    // Макс. производная
        float output_max;        // Макс. выход
    } limits;

    struct
	{
    	uint8_t	i;
    	uint8_t	d;
    	uint8_t	output;
	}max_koef_flag;

    // Время
    float dt;

    // Выходное
    float output;
} pid;

void pid_init(pid *pid);
