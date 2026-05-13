// Flash_like_EEPROM.c

#include "main.h"
#include <stdio.h>
#include "string.h"
#include "Flash_like_EEPROM.h"
#include "../Device/device.h"

flash_bytes_t bytes[FLASH_ARRAY_SIZE];
extern devices device;

// ============ ТАБЛИЦА ПАРАМЕТРОВ ============
typedef struct {
    flash_param_addr_t 	addr;
    uint8_t 			type;
    volatile void* 		target;
    uint32_t 			default_uint;
    float 				default_float;
} param_mapping_t;

static const param_mapping_t base_params[] = {
    {FLASH_TEMP_LIMIT, 					FLASH_TYPE_FLOAT, &device.temp_limit, 							0x00, 32.5f},
	{FLASH_CURRENT_LIMIT, 				FLASH_TYPE_FLOAT, &device.current_limit, 						0x00, 1.5f},
	{FLASH_VIN_LIMIT, 					FLASH_TYPE_FLOAT, &device.vin_limit, 							0x00, 45.0f},

	{FLASH_SPEED_LIMIT, 				FLASH_TYPE_FLOAT, &device.error_splitter.max_speed_rps, 		0x00, 2.0f},
	{FLASH_ACCELERATION_POS_TIME, 		FLASH_TYPE_FLOAT, &device.error_splitter.acceleration_pos_time, 0x00, 0.8f},
	{FLASH_ACCELERATION_NEG_TIME, 		FLASH_TYPE_FLOAT, &device.error_splitter.acceleration_neg_time, 0x00, 0.8f},

	{FLASH_PID_K_P, 					FLASH_TYPE_FLOAT, &device.pid.k_p,								0xFF, 10.0f},
	{FLASH_PID_K_I, 					FLASH_TYPE_FLOAT, &device.pid.k_i,								0x00, 1.0f},
	{FLASH_PID_K_D, 					FLASH_TYPE_FLOAT, &device.pid.k_d,								0x00, 0.001f},
	{FLASH_PID_K_I_LINIT, 				FLASH_TYPE_FLOAT, &device.pid.limits.integral_max, 				0x00, 0.2f},
	{FLASH_PID_K_D_LIMIT, 				FLASH_TYPE_FLOAT, &device.pid.limits.derivative_max, 			0x00, 0.05f},
};

// Для STM32G4 - разблокировка flash
void flash_unlock(void)
{
    if (FLASH->CR & FLASH_CR_LOCK)
    {
        FLASH->KEYR = 0x45670123;
        FLASH->KEYR = 0xCDEF89AB;
    }
}

// Блокировка flash
void flash_lock(void)
{
    FLASH->CR |= FLASH_CR_LOCK;
}

// Стирание страницы для STM32G4
void flash_erase(uint32_t pageAddress)
{
    flash_unlock();

    while (FLASH->SR & FLASH_SR_BSY);

    FLASH->SR |= (FLASH_SR_EOP | FLASH_SR_OPERR | FLASH_SR_PROGERR |
                  FLASH_SR_WRPERR | FLASH_SR_PGAERR | FLASH_SR_SIZERR |
                  FLASH_SR_PGSERR | FLASH_SR_MISERR | FLASH_SR_FASTERR);

    FLASH->CR |= FLASH_CR_PER;

    FLASH->CR &= ~FLASH_CR_PNB;
    uint32_t page_number = (pageAddress - FLASH_BASE) / FLASH_PAGE_SIZE;
    FLASH->CR |= (page_number << FLASH_CR_PNB_Pos);

    FLASH->CR |= FLASH_CR_STRT;

    while (FLASH->SR & FLASH_SR_BSY);

    FLASH->SR |= FLASH_SR_EOP;

    FLASH->CR &= ~FLASH_CR_PER;

    flash_lock();
}

// Запись 32-битного слова во flash
void flash_write_word(uint32_t address, uint32_t data)
{
    flash_unlock();

    while (FLASH->SR & FLASH_SR_BSY);

    FLASH->SR |= (FLASH_SR_EOP | FLASH_SR_OPERR | FLASH_SR_PROGERR |
                  FLASH_SR_WRPERR | FLASH_SR_PGAERR | FLASH_SR_SIZERR |
                  FLASH_SR_PGSERR | FLASH_SR_MISERR | FLASH_SR_FASTERR);

    // Включаем программирование
    FLASH->CR |= FLASH_CR_PG;

    // Для STM32G4 нужно убедиться, что адрес выровнен и используется правильный размер
    // Записываем 32-битное слово
    *(volatile uint32_t*)address = data;

    // Ожидание завершения операции (двойная проверка для надежности)
    while (FLASH->SR & FLASH_SR_BSY);

    // Проверка на ошибку программирования
    if (FLASH->SR & FLASH_SR_PROGERR)
    {
        FLASH->SR |= FLASH_SR_PROGERR;  // Очищаем флаг ошибки
    }

    FLASH->SR |= FLASH_SR_EOP;

    FLASH->CR &= ~FLASH_CR_PG;

    flash_lock();
}

uint32_t flash_read_word(uint32_t address)
{
    return (*(__IO uint32_t*)address);
}

void read_settings(void)
{
    // Читаем все данные из flash
    for (uint32_t i = 0; i < FLASH_ARRAY_SIZE; i++)
    {
        bytes[i].address = FLASH_START_ADDRESS + i * sizeof(uint32_t);
        bytes[i].value.ui = flash_read_word(FLASH_START_ADDRESS + i * sizeof(uint32_t));
    }

    // Устанавливаем параметры
    for (uint32_t i = 0; i < sizeof(base_params)/sizeof(base_params[0]); i++)
    {
        flash_param_addr_t addr = base_params[i].addr;
        bytes[addr].type = base_params[i].type;

        switch (base_params[i].type)
        {
            case FLASH_TYPE_UINT32:
                *(uint32_t*)base_params[i].target = bytes[addr].value.ui;
                break;
            case FLASH_TYPE_UINT16:
                *(uint16_t*)base_params[i].target = (uint16_t)bytes[addr].value.ui;
                break;
            case FLASH_TYPE_UINT8:
                *(uint8_t*)base_params[i].target = (uint8_t)bytes[addr].value.ui;
                break;
            case FLASH_TYPE_FLOAT:
                *(float*)base_params[i].target = bytes[addr].value.f;
                break;
            case FLASH_TYPE_INT32:
                *(int32_t*)base_params[i].target = (int32_t)bytes[addr].value.i;
                break;
            case FLASH_TYPE_INT16:
                *(int16_t*)base_params[i].target = (int16_t)bytes[addr].value.i;
                break;
            case FLASH_TYPE_INT8:
                *(int8_t*)base_params[i].target = (int8_t)bytes[addr].value.i;
                break;
        }
    }
}

void write_settings(void)
{
    // Сначала заполняем bytes из device по таблице
    for (uint32_t i = 0; i < sizeof(base_params) / sizeof(base_params[0]); i++)
    {
        flash_param_addr_t addr = base_params[i].addr;
        bytes[addr].type = base_params[i].type;

        switch (base_params[i].type)
        {
            case FLASH_TYPE_UINT32:
                bytes[addr].value.ui = *(uint32_t*)base_params[i].target;
                break;
            case FLASH_TYPE_UINT16:
                bytes[addr].value.ui = *(uint16_t*)base_params[i].target;
                break;
            case FLASH_TYPE_UINT8:
                bytes[addr].value.ui = *(uint8_t*)base_params[i].target;
                break;
            case FLASH_TYPE_INT32:
                bytes[addr].value.i = *(int32_t*)base_params[i].target;
                break;
            case FLASH_TYPE_INT16:
                bytes[addr].value.i = *(int16_t*)base_params[i].target;
                break;
            case FLASH_TYPE_INT8:
                bytes[addr].value.i = *(int8_t*)base_params[i].target;
                break;
            case FLASH_TYPE_FLOAT:
                bytes[addr].value.f = *(float*)base_params[i].target;
                break;
            default:
                bytes[addr].type = 0;
                break;
        }
    }

    // Стираем страницу
    flash_erase(FLASH_START_ADDRESS);

    // Записываем во flash
    for (uint8_t i = 0; i < FLASH_ARRAY_SIZE; i++)
    {
        if (bytes[i].type == 0) continue;

        flash_write_word(bytes[i].address, bytes[i].value.ui);

        // Небольшая задержка для надежности
        for (volatile int delay = 0; delay < 100; delay++);
    }
}

void first_write_settings(void)
{
    // Устанавливаем адреса для всех ячеек
    for (uint8_t i = 0; i < FLASH_ARRAY_SIZE; i++)
    {
        bytes[i].address = FLASH_START_ADDRESS + i * sizeof(uint32_t);
    }

    // Заполняем значениями по умолчанию из таблицы
    for (uint32_t i = 0; i < sizeof(base_params) / sizeof(base_params[0]); i++)
    {
        flash_param_addr_t addr = base_params[i].addr;
        bytes[addr].type = base_params[i].type;

        switch (base_params[i].type)
        {
            case FLASH_TYPE_UINT32:
                bytes[addr].value.ui = base_params[i].default_uint;
                break;
            case FLASH_TYPE_UINT16:
                bytes[addr].value.ui = (uint16_t)base_params[i].default_uint;
                break;
            case FLASH_TYPE_UINT8:
                bytes[addr].value.ui = (uint8_t)base_params[i].default_uint;
                break;
            case FLASH_TYPE_INT32:
                bytes[addr].value.i = (int32_t)base_params[i].default_uint;
                break;
            case FLASH_TYPE_INT16:
                bytes[addr].value.i = (int16_t)base_params[i].default_uint;
                break;
            case FLASH_TYPE_INT8:
                bytes[addr].value.i = (int8_t)base_params[i].default_uint;
                break;
            case FLASH_TYPE_FLOAT:
                bytes[addr].value.f = base_params[i].default_float;
                break;
            default:
                bytes[addr].type = 0;
                break;
        }
    }

    // Стираем страницу
    flash_erase(FLASH_START_ADDRESS);

    // Записываем во flash
    for (uint8_t i = 0; i < FLASH_ARRAY_SIZE; i++)
    {
        if (bytes[i].type == 0) continue;

        flash_write_word(bytes[i].address, bytes[i].value.ui);

        // Небольшая задержка для надежности
        for (volatile int delay = 0; delay < 100; delay++);
    }
}
