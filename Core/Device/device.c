/*
 * device.c
 *
 *  Created on: Jul 26, 2025
 *      Author: Пепельный
 */


#include "device.h"
#include "main.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>

extern devices device;

static void device_hrtim_settings();
static void device_adc_values_to_real();
static void device_all_adc_handler();
static void device_pwm_apply();
static float check_temp(float adc_counters);
static void device_uart_error(void);
static void device_init_finish();
static float wrap_add_float(float current, float delta);

/*debag*/
extern UART_HandleTypeDef huart1;
char tx_buffer[32];  // буфер с запасом
uint8_t len;
uint8_t counter;
uint16_t test_flag;

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == device.adc1.htim->Instance)
	{
		device.adc1.state = 1;
		device.adc2.state = 1;
		device.adc4.state = 1;
	}

	if(htim->Instance == TIM1)
	{
		if(device.rs422.connect_flag == 0)
		{
			device.rs422.ops->transmit_try(&device.rs422);
		}
		else
		{
			if(device.rs422.num_of_message == device.last_num_of_message)
			{
				device.rs422.connect_flag = 0;
			}
			device.last_num_of_message = device.rs422.num_of_message;
		}
	}
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	device.errors |= ERROR_UART;
}



void HRTIM1_Master_IRQHandler(void)
{
    LL_HRTIM_ClearFlag_REP(HRTIM1, LL_HRTIM_TIMER_MASTER);

    // 1. Обновление энкодера
    device.encoder.ops->handler(&device.encoder);

    // 2. Обновление мотора (вычисление ошибки)
    device.motor.ops->handler(&device.motor, device.encoder.current_position, device.target_rotor_coordinat_enc);



    // 3. Определение нового перемещения
    if(device.last_target_rotor_coordinat_enc != device.target_rotor_coordinat_enc)
    {
        device.new_pos_flag = 1;
        if( device.new_pos_ready_flag == 1)
        {
        	device.target_pos_for_pid = device.motor.rotor_pos_enc;
        	device.pid.ops->update(&device.pid);
        }

        device.new_pos_ready_flag = 0;

    }

    // 4. Обработка профиля скорости
    device.error_splitter.ops->handler(&device.error_splitter,
                                        device.motor.rotor_pos_error_enc,
                                        device.new_pos_flag);

    // 5. Проверка на достижение цели (ПОСЛЕ error_splitter)
    if(abs(device.motor.rotor_pos_error_enc) < 100)
    {
        device.new_pos_ready_flag = 1;
    }

    // 6. Формирование цели для PID

    if(device.new_pos_ready_flag == 1)
    {
        // Если уже близко к цели - даём финальную позицию
    	device.target_pos_for_pid = device.motor.rotor_target_pos_enc;
    }
    else
    {
        // Иначе - промежуточная точка на профиле скорости

    	device.target_pos_for_pid = wrap_add_float(device.target_pos_for_pid, device.error_splitter.add_to_target_coordinat);

    }

    // 7. PID и FOC
    device.pid.ops->handler(&device.pid, device.motor.rotor_pos_enc, device.target_pos_for_pid);
    device.foc.ops->handler(&device.foc, device.pid.output, device.encoder.current_position);
    device.ops->pwm_apply();

    // 8. Сброс флагов
    device.last_target_rotor_coordinat_enc = device.target_rotor_coordinat_enc;
    device.new_pos_flag = 0;

    //debag
	if(test_flag > 0)
	{
		if(test_flag == 1)
		{
			device.target_rotor_coordinat_enc += 10000;
		}

		test_flag = 2;

		counter++;
		if(counter >= 10)
		{
			counter = 0;
			len = snprintf(tx_buffer, sizeof(tx_buffer), "%5u %5u\n",
							   device.motor.rotor_pos_enc,
							   (uint16_t)device.target_pos_for_pid);

			HAL_UART_Transmit_IT(&huart1, (uint8_t*)tx_buffer, 12);
			/*
			tx_buffer[0] = device.motor.rotor_pos_enc/0x100;
			tx_buffer[1] = device.motor.rotor_pos_enc%0x100;

			tx_buffer[2] = ((uint16_t)device.target_pos_for_pid)/0x100;
			tx_buffer[3] = ((uint16_t)device.target_pos_for_pid)%0x100;

			HAL_UART_Transmit_IT(&huart1, (uint8_t*)tx_buffer, 4);
		*/

		}
	}

	if(abs(device.motor.rotor_pos_error_enc) < 10)
	{
		test_flag = 0;
	}
}

/*  */
// Функция циклического сложения для диапазона [0.0, 65535.0]
static float wrap_add_float(float current, float delta)
{
    float result = current + delta;

    // fmodf даёт остаток, прибавляем 65536 если отрицательный
    result = fmodf(result, 65536.0f);
    if (result < 0.0f) {
        result += 65536.0f;
    }

    return result;
}

static const devices_ops device_operations =
{
	.hrtim_settings 		= device_hrtim_settings,
	.init_finish			= device_init_finish,
	.pwm_apply				= device_pwm_apply,

	.adc_values_to_real 	= device_adc_values_to_real,
	.all_adc_handler		= device_all_adc_handler,
	.uart_error				= device_uart_error,
};

void device_init(devices* device)
{
	device->ops = &device_operations;

	device->last_num_of_message			= UINT32_MAX;

	device->target_rotor_coordinat_enc		= 0.0;
	device->last_target_rotor_coordinat_enc	= 200.0;

	device->applied_pwm[0]				= 0.5;
	device->applied_pwm[1]				= 0.5;
	device->applied_pwm[2]				= 0.5;

	device->errors						= 0;



	device->new_pos_step				= 0;

	device->speed_limit					= 1;
	device->vin_limit					= 15;
	device->current_limit				= 1;
	device->temp_limit					= 30;
	device->new_pos_flag				= 0;
	device->new_pos_ready_flag			= 1;
	device->target_pos_for_pid			= 0;
}

static void device_init_finish()
{
	device.speed_limit = device.error_splitter.max_speed_rps;
}

static void device_pwm_apply()
{
	device.applied_pwm[0] = device.foc.pwm_koefs[0];
	device.applied_pwm[1] = device.foc.pwm_koefs[1];
	device.applied_pwm[2] = device.foc.pwm_koefs[2];

	if(device.errors != 0)
	{
		device.applied_pwm[0] = 0.50f;
		device.applied_pwm[1] = 0.50f;
		device.applied_pwm[2] = 0.50f;
	}

	uint32_t compare_value[3];
	compare_value[0] = (uint32_t)(device.applied_pwm[0] * LL_HRTIM_TIM_GetPeriod(HRTIM1, LL_HRTIM_TIMER_A));
	compare_value[1] = (uint32_t)(device.applied_pwm[1] * LL_HRTIM_TIM_GetPeriod(HRTIM1, LL_HRTIM_TIMER_A));
	compare_value[2] = (uint32_t)(device.applied_pwm[2] * LL_HRTIM_TIM_GetPeriod(HRTIM1, LL_HRTIM_TIMER_A));
	LL_HRTIM_TIM_SetCompare1(HRTIM1, LL_HRTIM_TIMER_A, compare_value[0]);
	LL_HRTIM_TIM_SetCompare1(HRTIM1, LL_HRTIM_TIMER_B, compare_value[1]);
	LL_HRTIM_TIM_SetCompare1(HRTIM1, LL_HRTIM_TIMER_C, compare_value[2]);
}



static void device_adc_values_to_real()
{
	device.v_in = device.adc2.final_num[ADC_SUPPLAY_48V_CHANNEL] * 0.0154 + 1.1146;
	device.v_12v = device.adc1.final_num[ADC_SUPPLAY_12V_CHANNEL] * 0.003968;
	device.v_5v = device.adc2.final_num[ADC_SUPPLAY_5V_CHANNEL] * 0.001648;
	device.i_in = device.adc2.final_num[ADC_CURRENT_IN_CHANNEL] * 0.0088 - 2.7487;

	device.motor.temperature = check_temp(device.adc4.final_num[ADC_MOT_TEMP_CHANNEL]);
}

static void device_all_adc_handler()
{
	if(device.adc1.state == 1)
	{
	  device.adc1.ops->adc_handler(&device.adc1);
	  device.adc1.ops->adc_handler(&device.adc2);
	  device.adc1.ops->adc_handler(&device.adc4);

	  device.ops->adc_values_to_real();
	}
}

static float check_temp(float adc_counters)
{
	float temp = 0;

	for(int i = 0;i<4;i++)
	{
		temp = adc_counters;
		if((temp<3800)&&(temp>200))
		{
			temp = temp*3300/4096/1000.000;

			temp = 1.4087*temp*temp + 56.931*temp-57.3485;

		}
		else
		{
			temp = 0;
		}
	}

	return temp;
}

static void device_hrtim_settings()
{
	//disable diffence
	HAL_GPIO_WritePin(nSD_GPIO_Port, nSD_Pin, GPIO_PIN_SET);

	NVIC_EnableIRQ(HRTIM1_Master_IRQn);
	LL_HRTIM_EnableIT_REP(HRTIM1, LL_HRTIM_TIMER_MASTER);

	uint32_t compare_value_start = (uint32_t)(0.5f * LL_HRTIM_TIM_GetPeriod(HRTIM1, LL_HRTIM_TIMER_A));
	LL_HRTIM_TIM_SetCompare1(HRTIM1, LL_HRTIM_TIMER_A, compare_value_start);
	compare_value_start = (uint32_t)(0.50f * LL_HRTIM_TIM_GetPeriod(HRTIM1, LL_HRTIM_TIMER_A));
	LL_HRTIM_TIM_SetCompare1(HRTIM1, LL_HRTIM_TIMER_B, compare_value_start);
	compare_value_start = (uint32_t)(0.50f * LL_HRTIM_TIM_GetPeriod(HRTIM1, LL_HRTIM_TIMER_A));
	LL_HRTIM_TIM_SetCompare1(HRTIM1, LL_HRTIM_TIMER_C, compare_value_start);

	// разрешаем пребуферинг только здесь, чтобы начальные значения 50% со старта попадали в регистры
	LL_HRTIM_TIM_EnablePreload(HRTIM1, LL_HRTIM_TIMER_A);
	LL_HRTIM_TIM_EnablePreload(HRTIM1, LL_HRTIM_TIMER_B);
	LL_HRTIM_TIM_EnablePreload(HRTIM1, LL_HRTIM_TIMER_C);


	LL_HRTIM_TIM_SetCounter(HRTIM1, LL_HRTIM_TIMER_A, 0);
	LL_HRTIM_TIM_SetCounter(HRTIM1, LL_HRTIM_TIMER_B, 0);
	LL_HRTIM_TIM_SetCounter(HRTIM1, LL_HRTIM_TIMER_C, 0);

	LL_HRTIM_TIM_CounterEnable(HRTIM1, LL_HRTIM_TIMER_A|LL_HRTIM_TIMER_B|LL_HRTIM_TIMER_C);
	LL_HRTIM_EnableOutput(HRTIM1, LL_HRTIM_OUTPUT_TA1|LL_HRTIM_OUTPUT_TA2|LL_HRTIM_OUTPUT_TB1|LL_HRTIM_OUTPUT_TB2|LL_HRTIM_OUTPUT_TC1|LL_HRTIM_OUTPUT_TC2);

	LL_HRTIM_TIM_CounterEnable(HRTIM1, LL_HRTIM_TIMER_MASTER);
}



static void device_uart_error()
{
	if(device.errors & ERROR_UART)
	{
		HAL_Delay(100);

		__HAL_UART_DISABLE_IT(device.rs422.huart, UART_IT_IDLE | UART_IT_PE | UART_IT_ERR);

		HAL_UART_DMAStop(device.rs422.huart);

		__HAL_UART_CLEAR_FLAG(device.rs422.huart, UART_CLEAR_PEF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_OREF | UART_CLEAR_IDLEF);

		volatile uint32_t tmp = device.rs422.huart->Instance->ISR;
		tmp = device.rs422.huart->Instance->RDR;
		(void)tmp;

		HAL_UART_DeInit(device.rs422.huart);

		HAL_Delay(100);
		HAL_UART_Init(device.rs422.huart);

		HAL_UART_Receive_DMA(device.rs422.huart, (uint8_t*)&device.rs422.cr_buffer.buffer, device.rs422.cr_buffer.buffer_size);

		__HAL_UART_ENABLE_IT(device.rs422.huart, UART_IT_IDLE);

		device.errors &= ~ERROR_UART;
	}
}
