/*
 * circular_buffer.c
 *
 *  Created on: May 15, 2024
 *      Author: kucheryaviiai
 */
#include "../../RS422/Circular_buffer/circular_buffer.h"

#include "main.h"
#include "string.h"

#include "../rs422.h"



/*��������� �������*/
static void pr_cb_get_data(circular_buffer *c_buffer, uint8_t* data, uint8_t quantity)
{
	for(int i=0; i<quantity; i++)
	{
		data[i] = c_buffer->buffer[(c_buffer->tail_pos+i)%c_buffer->buffer_size];
	}
}

static void pr_cb_set_data(circular_buffer *c_buffer, uint8_t* data, uint8_t quantity)
{
	for(int i=0; i<quantity; i++)
	{
		c_buffer->buffer[(c_buffer->tail_pos+i)%c_buffer->buffer_size] = data[i];
	}
	c_buffer->ops->update(c_buffer, quantity);
}

static void pr_cb_update(circular_buffer *c_buffer, uint8_t quantity)
{
    // ��������� ������� ������ � ������ � ������
    c_buffer->tail_pos = c_buffer->head_pos;
    c_buffer->head_pos = c_buffer->buffer_size - quantity;

    // ��������� ���������� �������� ����
    if (c_buffer->head_pos >= c_buffer->tail_pos)
    {
        c_buffer->bytes_received = c_buffer->head_pos - c_buffer->tail_pos;
    }
    else
    {
        c_buffer->bytes_received = (c_buffer->buffer_size - c_buffer->tail_pos) + c_buffer->head_pos;
    }
}

/*���������� ���������-�������*/
static const circular_buffer_ops cb_operations = {
    .set_data = pr_cb_set_data,
    .get_data = pr_cb_get_data,
    .update   = pr_cb_update
};


/*�������� �������*/
void circular_buffer_init(circular_buffer *c_buffer)
{
    // ������������� ����� ���������
    c_buffer->buffer_size = BUFFER_LEN;
    c_buffer->head_pos = 0;
    c_buffer->tail_pos = 0;
    c_buffer->bytes_received = 0;

    // ������������ �������
    c_buffer->ops = &cb_operations;
}
