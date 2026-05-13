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
#include "error_splitter.h"
#include "../PID/pid.h"

static void calculate_data_for_small_move(error_splitter *error_splitter, int32_t delta_coordinat);

static void error_splitter_handler(error_splitter* error_splitter, int32_t error, uint8_t new_pos_flag);

static const error_splitter_ops error_splitter_operations =
{
	.handler		= error_splitter_handler,
};

void error_splitter_init(error_splitter *error_splitter)
{
    error_splitter->ops = &error_splitter_operations;

    // 1
    if(error_splitter->max_speed_rps == 0)
    {
    	error_splitter->max_speed_rps = 1.0f;
    }

    error_splitter->max_speed_enc_steps_s = error_splitter->max_speed_rps * UINT16_MAX;

    // 2
    if(error_splitter->acceleration_pos_time == 0)
	{
		error_splitter->acceleration_pos_time = 1.0f;
	}

    if(error_splitter->acceleration_neg_time == 0)
	{
		error_splitter->acceleration_neg_time = 1.0f;
	}



    // 3
    error_splitter->acceleration_pos = error_splitter->max_speed_enc_steps_s / error_splitter->acceleration_pos_time;
    error_splitter->acceleration_neg = error_splitter->max_speed_enc_steps_s / error_splitter->acceleration_neg_time;

    // 4
    error_splitter->coordinate_max_add = error_splitter->max_speed_enc_steps_s * PID_DT_SECONDS;

    // 5
    error_splitter->iterations_before_max_speed = error_splitter->acceleration_pos_time / PID_DT_SECONDS;
    error_splitter->iterations_before_stop 		= error_splitter->acceleration_neg_time / PID_DT_SECONDS;

    error_splitter->coordinate_add_per_iteration_pos = error_splitter->coordinate_max_add / error_splitter->iterations_before_max_speed;
    error_splitter->coordinate_add_per_iteration_neg = error_splitter->coordinate_max_add / error_splitter->iterations_before_stop;

    // 6
    error_splitter->delta_coordinate_pos_max = error_splitter->acceleration_pos * error_splitter->acceleration_pos_time * error_splitter->acceleration_pos_time / 2.0f;
    error_splitter->delta_coordinate_neg_max = error_splitter->max_speed_enc_steps_s * error_splitter->acceleration_neg_time -
                                               error_splitter->acceleration_neg * error_splitter->acceleration_neg_time * error_splitter->acceleration_neg_time / 2.0f;

    // Инициализация рабочих переменных
    error_splitter->max_coordinat_add_for_small_move 	= 0.0f;
    error_splitter->max_coordinat_add_per_iteration 	= 0.0f;
    error_splitter->current_coordinate_add 				= 0.0f;
    error_splitter->delta_coordinate_for_stop 			= 0.0f;
    error_splitter->delta_coordinate_neg_small_move 	= 0.0f;
    error_splitter->add_to_target_coordinat 			= 0.0f;
}

static void calculate_data_for_small_move(error_splitter *error_splitter, int32_t delta_coordinat)
{
	float abs_delta = fabsf((float)delta_coordinat);

	float accel_ratio = error_splitter->acceleration_pos / error_splitter->acceleration_neg;

	error_splitter->max_coordinat_add_per_iteration = (sqrtf(2*abs_delta*error_splitter->acceleration_pos/(1 + accel_ratio))*PID_DT_SECONDS);

	error_splitter->delta_coordinate_for_stop		= abs_delta * accel_ratio  / (1 + accel_ratio);
}

static void error_splitter_handler(error_splitter* error_splitter, int32_t error, uint8_t new_pos_flag)
{
	//если новый этап перемещения
	if(new_pos_flag == 1)
	{
		error_splitter->current_coordinate_add = 0;

		//если хватает место на разгон то разгоняемся до максимума, иначе до расчетного
		if(fabsf((float)error) > error_splitter->delta_coordinate_pos_max + error_splitter->delta_coordinate_neg_max)
		{
			error_splitter->max_coordinat_add_per_iteration = error_splitter->coordinate_max_add;
			error_splitter->delta_coordinate_for_stop		= error_splitter->delta_coordinate_neg_max;
		}
		else
		{
			calculate_data_for_small_move(error_splitter, error);
		}
	}

	//если ошибка больше чем расточние нужное на торможение то разгоняемся
	if(fabsf((float)error) > error_splitter->delta_coordinate_for_stop)
	{
		//если достигли максимальной доступной скорости
		if(error_splitter->current_coordinate_add >= error_splitter->max_coordinat_add_per_iteration)
		{
			error_splitter->current_coordinate_add = error_splitter->max_coordinat_add_per_iteration;
		}
		//если нужно еще разгонятся
		else
		{
			error_splitter->current_coordinate_add += error_splitter->coordinate_add_per_iteration_pos;
			if(error_splitter->current_coordinate_add > error_splitter->max_coordinat_add_per_iteration)
			{
				error_splitter->current_coordinate_add = error_splitter->max_coordinat_add_per_iteration;
			}
		}
	}
	//если ошибка меньше то тормозим
	else
	{
		error_splitter->current_coordinate_add -= error_splitter->coordinate_add_per_iteration_neg;
		if(error_splitter->current_coordinate_add < 0)
		{
			error_splitter->current_coordinate_add = 0.0f;
		}
	}

	if(error < 0)
	{
		error_splitter->add_to_target_coordinat = -1.0f*error_splitter->current_coordinate_add;
	}
	else
	{
		error_splitter->add_to_target_coordinat = error_splitter->current_coordinate_add;
	}
}
