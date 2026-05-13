// Flash_like_EEPROM.h
#pragma once
#include "stm32g4xx.h"

#define FLASH_ARRAY_SIZE     150
#define FLASH_START_ADDRESS  0x0803FA00

// ============ Адреса параметров во flash ============
typedef enum {
    // ----- Базовые параметры устройства (0-9) -----
    FLASH_TEMP_LIMIT 			= 0,
	FLASH_CURRENT_LIMIT 		= 1,
	FLASH_VIN_LIMIT 			= 2,

	FLASH_SPEED_LIMIT 			= 3,
	FLASH_ACCELERATION_POS_TIME = 4,
	FLASH_ACCELERATION_NEG_TIME = 5,

	FLASH_PID_K_P				= 6,
	FLASH_PID_K_I				= 7,
	FLASH_PID_K_D				= 8,
	FLASH_PID_K_I_LINIT			= 9,
	FLASH_PID_K_D_LIMIT			= 10,

    FLASH_PARAM_COUNT
} flash_param_addr_t;

// Типы данных для хранения во flash
#define FLASH_TYPE_FLOAT   1
#define FLASH_TYPE_UINT32  2
#define FLASH_TYPE_INT32   3
#define FLASH_TYPE_UINT16  4
#define FLASH_TYPE_INT16   5
#define FLASH_TYPE_UINT8   6
#define FLASH_TYPE_INT8    7

union float_int_uint
{
    uint32_t ui;
    int i;
    float f;
};

typedef struct
{
    union float_int_uint value;
    uint8_t type;
    uint32_t address;
} flash_bytes_t;

void write_settings(void);
void read_settings(void);
void first_write_settings(void);
