/*
 * motor.h
 *
 *  Created on: Jul 26, 2025
 *      Author: Пепельный
 */

#pragma once

#include "stm32g4xx_hal.h"

typedef struct error_splitter error_splitter;

typedef struct error_splitter_ops
{
	void (*handler)(error_splitter*, int32_t, uint8_t);
}error_splitter_ops;


typedef struct error_splitter
{
	const struct error_splitter_ops* ops;

	float 		acceleration_pos_time;
	float 		acceleration_neg_time;

	float		max_speed_rps;
	float		max_speed_enc_steps_s;

	float		acceleration_pos;				  //ускорение при разгоне
	float		acceleration_neg;				  //ускорение при торможении

	float		coordinate_max_add;				  //максимальая добавка к координате, чтобы не превысить макс скорость

	float		iterations_before_max_speed;	  //количество итераций до разгона до максимальной скорости
	float		iterations_before_stop;			  //количество итераций до остановки

	float		coordinate_add_per_iteration_pos; //изменение добавки к координате при разгоне за итерацию
	float		coordinate_add_per_iteration_neg; //изменение добавки к координате при торможении за итерацию

	float		delta_coordinate_pos_max;		  //изменение координаты необходимое для разгона до максимальной скорости
	float		delta_coordinate_neg_max;		  //изменение координаты необходимое для торможение с максимальноей скорости

	float		delta_coordinate_neg_small_move;  //сколько надо места для остановки при небольшом перемещении

	float		max_coordinat_add_for_small_move; //максимальное изменение координаты при перемещнии на растояние меньшее чем необходимо для максимального разгона с томожением
	float		max_coordinat_add_per_iteration;  //максимальное изменение координаты при перемещнии за итерацию

	float		current_coordinate_add;			  //текущее добавление ошибки
	float		delta_coordinate_for_stop;		  //сколько нужно место для остановки
	float		add_to_target_coordinat;
} error_splitter;

void error_splitter_init(error_splitter *error_splitter);
