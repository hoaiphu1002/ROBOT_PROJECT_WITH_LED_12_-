#include "H52CT.h"
#include <string.h>
#include <stdio.h>
#include "can_topic.h"

/* --- KHAI BÁO EXTERNAL --- */
extern void print_uart(char *str);
extern HAL_StatusTypeDef CAN_SendTopicData(uint16_t topic_id, uint8_t *data, uint8_t len);

/**
 * @brief Hàm tính CRC16 chuẩn Modbus RTU
 */
uint16_t Calculate_CRC16(uint8_t *buf, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t pos = 0; pos < len; pos++) {
        crc ^= (uint16_t)buf[pos];
        for (int i = 8; i != 0; i--) {
            if ((crc & 0x0001) != 0) {
                crc >>= 1;
                crc ^= 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/**
 * @brief Hàm in Hex ra Debug
 */
void debug_dump_hex(const char *prefix, uint8_t *data, uint16_t len) {
    char buf[128];
    char hex_str[64] = {0};
    for (int i = 0; i < len; i++) {
        sprintf(hex_str + strlen(hex_str), "%02X ", data[i]);
    }
    sprintf(buf, "%s %s\r\n", prefix, hex_str);
    print_uart(buf);
}

void H52CT_Read_And_Process(UART_HandleTypeDef *huart_modbus) {
    static uint8_t read_cycle = 0;
    uint8_t req[8];
    uint8_t res[8] = {0};
    uint8_t dummy;
    uint8_t canData[8];
    char debug_msg[128];

    // --- 1. CHUẨN BỊ LỆNH (Gán cứng CRC để loại trừ sai sót hàm tính) ---
    if (read_cycle == 0) {
        // Đọc Voltage (FC 04, Addr 0001) -> CRC: 60 0A
        uint8_t cmd_v[8] = {0x01, 0x04, 0x00, 0x01, 0x00, 0x01, 0x60, 0x0A};
        memcpy(req, cmd_v, 8);
    } else {
        // Đọc SOC (FC 04, Addr 0000) -> CRC: 31 CA
        uint8_t cmd_s[8] = {0x01, 0x04, 0x00, 0x00, 0x00, 0x01, 0x31, 0xCA};
        memcpy(req, cmd_s, 8);
    }

    // --- 2. DỌN DẸP BUFFER TRƯỚC KHI GỬI (Cực kỳ quan trọng) ---
    __HAL_UART_CLEAR_OREFLAG(huart_modbus); // Xóa lỗi tràn bộ đệm
    __HAL_UART_CLEAR_FEFLAG(huart_modbus);  // Xóa lỗi khung hình
    while (__HAL_UART_GET_FLAG(huart_modbus, UART_FLAG_RXNE)) {
        HAL_UART_Receive(huart_modbus, &dummy, 1, 1);
    }

    // --- 3. GỬI LỆNH ---
    debug_dump_hex(">> SEND:", req, 8);
    HAL_UART_Transmit(huart_modbus, req, 8, 100);

    // Chờ byte cuối cùng thoát khỏi dây hoàn toàn
    while(__HAL_UART_GET_FLAG(huart_modbus, UART_FLAG_TC) == RESET);

    // Nếu dùng module RS485 có chân DE/RE, hãy hạ chân DE xuống ở ĐÂY
    // HAL_GPIO_WritePin(RS485_DIR_GPIO_Port, RS485_DIR_Pin, GPIO_PIN_RESET);

    HAL_Delay(2); // Chỉ delay 2ms (đủ cho đồng hồ chuẩn bị, không quá lâu làm mất byte đầu)

    // --- 4. NHẬN PHẢN HỒI (7 Byte cho lệnh đọc 1 thanh ghi) ---
    HAL_StatusTypeDef status = HAL_UART_Receive(huart_modbus, res, 7, 500);

    if (status == HAL_OK) {
        debug_dump_hex("<< RECV:", res, 7);

        // Kiểm tra CRC của gói tin nhận được
        uint16_t crc_calc = Calculate_CRC16(res, 5); // Tính trên 5 byte đầu
        uint16_t crc_recv = (uint16_t)res[5] | ((uint16_t)res[6] << 8); // Byte 5 Low, Byte 6 High

        if (res[0] == 0x01 && crc_calc == crc_recv) {
            // Dữ liệu Modbus: res[3] là High, res[4] là Low
            uint16_t val_raw = (uint16_t)(res[3] << 8) | res[4];
            memset(canData, 0, 8);

            if (read_cycle == 0) {
                // Voltage (ví dụ nhận 125 = 12.5V)
                canData[2] = (uint8_t)(val_raw >> 8);
                canData[3] = (uint8_t)(val_raw & 0xFF);
                CAN_SendTopicData(0x016, canData, 8);
                sprintf(debug_msg, "[H52CT] Voltage: %u.%uV\r\n", val_raw/10, val_raw%10);
            } else {
                // SOC (Phần trăm pin)
                canData[6] = (uint8_t)(val_raw >> 8);
                canData[7] = (uint8_t)(val_raw & 0xFF);
                CAN_SendTopicData(TOPIC_ID_BATTERY, canData, 8);
                sprintf(debug_msg, "[H52CT] SOC: %u%%\r\n", val_raw);
            }
            print_uart(debug_msg);
        } else {
            print_uart("[H52CT] Checksum Error!\r\n");
        }
    } else if (status == HAL_TIMEOUT) {
        print_uart("[H52CT] Timeout: Meter not responding\r\n");
    } else {
        sprintf(debug_msg, "[H52CT] UART Error Code: %ld\r\n", huart_modbus->ErrorCode);
        print_uart(debug_msg);
    }

    read_cycle = (read_cycle + 1) % 2;
    HAL_Delay(500); // Khoảng cách giữa các lần polling
}
