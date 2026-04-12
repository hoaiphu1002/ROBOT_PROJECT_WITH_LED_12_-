/*
 * H52CT.c
 *
 *  Created on: Apr 8, 2026
 *      Author: TRƯƠNG VŨ HOÀI PHÚ
 */

#ifndef INC_H52CT_C_
#define INC_H52CT_C_

#include "main.h"

// Cấu trúc dữ liệu Pin để quản lý trong code
typedef struct {
    uint16_t percentage; // % Pin
    uint16_t volt_raw;   // Điện áp thô (chia 10 sau)
    uint8_t is_valid;
} H52CT_Data_t;

// Khai báo hàm để file main.c hoặc can_receive.c gọi được
void H52CT_Read_And_Process(UART_HandleTypeDef *huart_modbus);

#endif
