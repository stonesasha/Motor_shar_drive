#include "main.h"
#include "string.h"
#include "../Device/device.h"
#include "../RS422/Circular_buffer/circular_buffer.h"
#include "rs422.h"

extern devices device;




static void answer(rs422* rs422);

static uint8_t calculate_checksum(uint8_t* Message);
static void float_to_bytes(float value, uint8_t *buffer, uint32_t start_index);
static float bytes_to_float(uint8_t *buffer, uint32_t start_index);

static void rs422_transmit_try(rs422* rs422);

/*-------------------------base funcs---------------------------*/

static void rs422_handler(rs422* rs422)
{
	rs422->received_flag = 0;

    rs422->cr_buffer.ops->update(&rs422->cr_buffer, __HAL_DMA_GET_COUNTER(rs422->huart->hdmarx));

	for(int i=0; i < POCKET_SIZE; i++)
	{
		rs422->receive_buffer[i] = 0;
	}

	rs422->cr_buffer.ops->get_data(&rs422->cr_buffer, rs422->receive_buffer, rs422->cr_buffer.bytes_received);

	uint8_t header = rs422->receive_buffer[N_HEADER];
	if(header == POCHET_HEADER)
	{
		uint8_t received_command_len = rs422->cr_buffer.bytes_received;

		if(received_command_len == POCKET_SIZE)
		{
			if(rs422->receive_buffer[N_CRC] == rs422->ops->calculate_checksum(rs422->receive_buffer))
			{
				rs422->ops->answer(rs422);
				rs422->connect_flag	= 1;
				rs422->num_of_message++;
			}
		}
	}

}

static void answer(rs422* rs422)
{

	device.target_rotor_coordinat_enc = rs422->receive_buffer[N_DATA_START + 0]*0x100 + rs422->receive_buffer[N_DATA_START + 1];

	device.speed_limit				  = bytes_to_float(rs422->receive_buffer, N_DATA_START + 6);
	device.current_limit			  = bytes_to_float(rs422->receive_buffer, N_DATA_START + 14);
	device.vin_limit				  = bytes_to_float(rs422->receive_buffer, N_DATA_START + 22);
	device.temp_limit				  = bytes_to_float(rs422->receive_buffer, N_DATA_START + 30);

	uint8_t error = rs422->receive_buffer[N_DATA_START + 34];
	if(error & UPDATE_ERRORS)
	{
		error		 				  &= ~UPDATE_ERRORS;
		device.errors				  = error;
		device.last_target_rotor_coordinat_enc	= device.target_rotor_coordinat_enc + 200.0;
		device.new_pos_ready_flag = 1;
	}

	rs422->answer_buffer[N_HEADER] 		= POCHET_HEADER;

	uint16_t position = device.encoder.current_position;
	rs422->answer_buffer[N_DATA_START + 0] 	= position/0x100;
	rs422->answer_buffer[N_DATA_START + 1] 	= position%0x100;

	float speed = device.encoder.speed;
	float_to_bytes(speed, rs422->answer_buffer, N_DATA_START + 2);

	float speed_limit = device.speed_limit;
	float_to_bytes(speed_limit, rs422->answer_buffer, N_DATA_START + 6);

	float current = device.i_in;
	float_to_bytes(current, rs422->answer_buffer, N_DATA_START + 10);

	float current_limit = device.current_limit;
	float_to_bytes(current_limit, rs422->answer_buffer, N_DATA_START + 14);

	float voltage = device.v_in;
	float_to_bytes(voltage, rs422->answer_buffer, N_DATA_START + 18);

	float voltage_limit = device.vin_limit;
	float_to_bytes(voltage_limit, rs422->answer_buffer, N_DATA_START + 22);

	float temperature = device.motor.temperature;
	float_to_bytes(temperature, rs422->answer_buffer, N_DATA_START + 26);

	float temperature_limit = device.temp_limit;
	float_to_bytes(temperature_limit, rs422->answer_buffer, N_DATA_START + 30);

	rs422->answer_buffer[N_DATA_START + 34] 	= device.errors;

	rs422->answer_buffer[N_CRC] 	= calculate_checksum(rs422->answer_buffer);

	HAL_UART_Transmit_IT(rs422->huart, rs422->answer_buffer, POCKET_SIZE);
}

static void rs422_transmit_try(rs422* rs422)
{
	rs422->answer_buffer[N_HEADER] 		= POCHET_HEADER;

	uint16_t position = device.encoder.current_position;
	rs422->answer_buffer[N_DATA_START + 0] 	= position/0x100;
	rs422->answer_buffer[N_DATA_START + 1] 	= position%0x100;

	float speed = device.encoder.speed;
	float_to_bytes(speed, rs422->answer_buffer, N_DATA_START + 2);

	float speed_limit = device.speed_limit;
	float_to_bytes(speed_limit, rs422->answer_buffer, N_DATA_START + 6);

	float current = device.i_in;
	float_to_bytes(current, rs422->answer_buffer, N_DATA_START + 10);

	float current_limit = device.current_limit;
	float_to_bytes(current_limit, rs422->answer_buffer, N_DATA_START + 14);

	float voltage = device.v_in;
	float_to_bytes(voltage, rs422->answer_buffer, N_DATA_START + 18);

	float voltage_limit = device.vin_limit;
	float_to_bytes(voltage_limit, rs422->answer_buffer, N_DATA_START + 22);

	float temperature = device.motor.temperature;
	float_to_bytes(temperature, rs422->answer_buffer, N_DATA_START + 26);

	float temperature_limit = device.temp_limit;
	float_to_bytes(temperature_limit, rs422->answer_buffer, N_DATA_START + 30);

	rs422->answer_buffer[N_DATA_START + 34] 	= device.errors;

	rs422->answer_buffer[N_CRC] 	= calculate_checksum(rs422->answer_buffer);

	HAL_UART_Transmit_IT(rs422->huart, rs422->answer_buffer, POCKET_SIZE);
}

static uint8_t calculate_checksum(uint8_t* Message)
{
    uint8_t sum = 0;
    // Цикл до предпоследнего элемента
    for (int i = 1; i < (POCKET_SIZE - 1); i++)
    {
        sum += Message[i];
    }
    return sum;
}

/*filling the access structure*/
static const rs422_ops rs422_operations =
{
    .handler 						= rs422_handler,
	.answer 						= answer,

	.calculate_checksum 			= calculate_checksum,
	.transmit_try					= rs422_transmit_try,
};

void rs422_init(rs422* rs422, UART_HandleTypeDef *uart)
{
	rs422->num_of_message			= 0;
	rs422->connect_flag				= 0;
	rs422->received_flag 			= 0;
	rs422->num_of_received_command	= 0;
	rs422->previous_num_of_received_command	= 0;

	for(uint8_t i = 0; i < POCKET_SIZE; i++)
	{
		rs422->receive_buffer[i] 	= 0;
		rs422->answer_buffer[i]	 	= 0;
	}

	rs422->huart 					= uart;

	rs422->ops = &rs422_operations;

	circular_buffer_init(&rs422->cr_buffer);

	__HAL_UART_DISABLE_IT(rs422->huart, UART_IT_IDLE | UART_IT_RXNE | UART_IT_ERR);
	__HAL_UART_CLEAR_FLAG(rs422->huart, UART_CLEAR_IDLEF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_OREF);
	rs422->huart->Instance->CR3 |= USART_CR3_EIE;
	HAL_UART_Receive_DMA(rs422->huart, (uint8_t*)&rs422->cr_buffer.buffer, rs422->cr_buffer.buffer_size);
	__HAL_UART_ENABLE_IT(rs422->huart, UART_IT_IDLE);
}

static void float_to_bytes(float value, uint8_t *buffer, uint32_t start_index)
{
    uint32_t as_int;
    memcpy(&as_int, &value, sizeof(uint32_t));

    buffer[start_index]     = (as_int >> 24) & 0xFF;
    buffer[start_index + 1] = (as_int >> 16) & 0xFF;
    buffer[start_index + 2] = (as_int >> 8) & 0xFF;
    buffer[start_index + 3] = as_int & 0xFF;
}

static float bytes_to_float(uint8_t *buffer, uint32_t start_index)
{
    uint32_t as_int = 0;

    as_int |= ((uint32_t)buffer[start_index])     << 24;
    as_int |= ((uint32_t)buffer[start_index + 1]) << 16;
    as_int |= ((uint32_t)buffer[start_index + 2]) << 8;
    as_int |= ((uint32_t)buffer[start_index + 3]);

    float value;
    memcpy(&value, &as_int, sizeof(float));

    return value;
}
