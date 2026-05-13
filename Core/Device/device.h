/*
 * device.h
 *
 *  Created on: Jul 26, 2025
 *      Author: Пепельный
 */

#pragma once
#ifndef DEVICE_DEVICE_H_
#define DEVICE_DEVICE_H_

#include <stdint.h>

#include "../ADC/ADC.h"
#include "../Encoder/encoder.h"
#include "../motor/motor.h"
#include "../PID/pid.h"
#include "../FOC/foc.h"
#include "../RS422/rs422.h"
#include "../Error_splitter/error_splitter.h"

#define ERROR_NONE        0x00       /* Нет ошибок                 */
#define ERROR_TEMPERATURE (1 << 0)   /* Бит 0 — ошибка температуры */
#define ERROR_CURRENT     (1 << 1)   /* Бит 1 — ошибка тока       */
#define ERROR_VOLTAGE     (1 << 2)   /* Бит 2 — ошибка напряжения */
#define ERROR_SPEED       (1 << 3)   /* Бит 3 — ошибка скорости   */
#define ERROR_UART		  (1 << 4)   /* Бит 4 — ошибка скорости   */

#define UPDATE_ERRORS	  (1 << 7)   /* Бит 8 — ошибка скорости   */

typedef struct devices devices;

typedef struct devices_ops
{
	void (*hrtim_settings)(void);
	void (*init_finish)(void);
	void (*pwm_apply)(void);

	void (*adc_values_to_real)(void);
	void (*btns_control)(void);
	void (*all_adc_handler)(void);
	void (*uart_error)(void);
} devices_ops;

typedef struct devices
{
	volatile float 				v_in;
	volatile float 				v_5v;
	volatile float 				v_12v;
	volatile float				i_in;

	volatile float				speed_limit;
	volatile float				vin_limit;
	volatile float 				current_limit;
	volatile float				temp_limit;

	volatile float				applied_pwm[3];

	volatile GPIO_TypeDef* 		led1_port;
	volatile uint16_t 			led1_pin;
	volatile GPIO_PinState 		led1_state;

	volatile float				target_pos_for_pid;
	volatile uint16_t			target_rotor_coordinat_enc;
	volatile uint16_t			last_target_rotor_coordinat_enc;
			 uint8_t			new_pos_flag;
			 uint8_t			new_pos_ready_flag;

	volatile int16_t			new_pos_step;

	volatile uint8_t			errors;

			 adcs 				adc1;
			 adcs 				adc2;
			 adcs 				adc4;

			 motor 				motor;
			 encoder 			encoder;
			 pid				pid;
			 foc				foc;
			 error_splitter		error_splitter;

			 rs422				rs422;

			 uint32_t 			last_num_of_message;

	const struct devices_ops* ops;

} devices;


void device_init(devices* device);

#endif /* DEVICE_DEVICE_H_ */
