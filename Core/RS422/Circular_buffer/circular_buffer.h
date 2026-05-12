/*
 * circular_buffer.h
 *
 *  Created on: May 15, 2024
 *      Author: kucheryaviiai
 */
#pragma once

#include "stm32g4xx.h"
#include <stdint.h>

#ifndef CIRCULAR_BUFFER_CIRCULAR_BUFFER_H_
#define CIRCULAR_BUFFER_CIRCULAR_BUFFER_H_

#define BUFFER_LEN 255 //pelco buffer size

typedef struct circular_buffer circular_buffer;

typedef struct circular_buffer_ops
{
	void (*set_data)(struct circular_buffer*, uint8_t*, uint8_t);
	void (*get_data)(struct circular_buffer*, uint8_t*, uint8_t);
	void (*update)(struct circular_buffer*, uint8_t);
} circular_buffer_ops;

typedef struct circular_buffer
{
	volatile	uint32_t	buffer_size;
	volatile	uint8_t		buffer[BUFFER_LEN];
	volatile	uint32_t	head_pos;
	volatile	uint32_t	tail_pos;
	volatile	uint32_t	bytes_received;

	const struct circular_buffer_ops* ops;
} circular_buffer;

void circular_buffer_init(circular_buffer *c_buffer);

#endif /* CIRCULAR_BUFFER_CIRCULAR_BUFFER_H_ */
