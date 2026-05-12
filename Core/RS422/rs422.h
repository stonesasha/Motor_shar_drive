#pragma once

#include "stm32g4xx_hal.h"

#define  N_HEADER		0
#define  N_DATA_START	1
#define  N_CRC			36

#define  POCKET_SIZE 		(N_CRC+1) //pocket size
#define  POCHET_HEADER		0xAA

#include "../RS422/Circular_buffer/circular_buffer.h"

typedef struct rs422 rs422;

typedef struct rs422_ops
{
	void (*handler)(struct rs422*);

	void (*answer)(struct rs422*);
	void (*transmit_try)(struct rs422*);
	void (*answer_echo)(struct rs422*);

	void (*new_commands_received_check)(struct rs422*);
	//void (*answer_new_data_all)(struct pelcos*, uint8_t data1, uint8_t data2, uint8_t data3, uint8_t data4);

	//void (*answer_full_new)(struct pelcos*, uint8_t op_code, uint8_t data1, uint8_t data2, uint8_t data3, uint8_t data4);
	void (*float_to_bytes)(float value, uint8_t bytes[4]);
	void (*bytes_to_float)(const uint8_t bytes[8], volatile float *value);
	uint8_t (*calculate_checksum)(uint8_t*);
} rs422_ops;

typedef struct rs422
{
	const struct 	rs422_ops* 			ops;
					uint8_t 			received_flag;
					UART_HandleTypeDef* huart;

					uint32_t			num_of_received_command;
					uint32_t			previous_num_of_received_command;

					uint16_t 			dev_serial_number;

					uint8_t 			receive_buffer[255];

					uint8_t 			answer_buffer[255];

					circular_buffer 	cr_buffer;

					uint8_t 			connect_flag;

					uint32_t			num_of_message;
} rs422;

void rs422_init(rs422* rs422, UART_HandleTypeDef *uart);

#define	DEFFOLT_DEV_ARESS			0x97
#define	DEVICE_SERIAL_NUMBER		0x00
#define	DEVICE_UID					0x98
#define FIRMWARE_VERSION			0x26




