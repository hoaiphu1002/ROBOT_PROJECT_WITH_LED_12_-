/*
 * can_treceive.c
 *
 *  Created on: Jul 11, 2025
 *      Author: TRƯƠNG VŨ HOÀI PHÚ
 */
#include "can_receive.h"
#include "stm32f4xx_hal_uart.h"
#include "main.h"
#include "RC522.h"
#include "string.h"
#include <stdio.h>
#include <stdbool.h>
#include "MQ135.h"
#include "liquidcrystal_i2c.h"
#include "BNO055_STM32.h"
#include "display.h"
#include "rfid.h"
#include "can_topic.h"
#include "ultrasonic_sensor.h"
#include "BN055_IT.h"
#include "can_send_noblocking.h"
#include "led_control.h"
//khai báo mở rộng, không định nghĩa lại
extern UART_HandleTypeDef huart1;
extern CAN_HandleTypeDef hcan1;
extern CAN_TxHeaderTypeDef TxHeader;
extern CAN_RxHeaderTypeDef RxHeader;
extern uint32_t TxMailbox;
extern uint8_t txData[8];
extern uint8_t rxData[8];
extern MQ135_HandleTypeDef mq135;

extern volatile uint32_t can_tx_count ;
extern volatile uint32_t can_rx_count ;




#define ENABLE_DEBUG_CAN 0  // bật = 1 nếu muốn in gói CAN qua UART

// Các biến toàn cục cần có
static uint32_t imu_reset_time = 0;
static uint8_t imu_recover_fail_count = 0;
static uint8_t imu_warmup_done = 0;   // 🔹 cờ warm-up
static uint32_t imu_warmup_start = 0;

extern volatile uint8_t bno055_need_reset;
extern volatile uint8_t BNO055_I2C_Done;
extern volatile uint8_t BNO055_I2C_Error;

void BNO055_CheckAndRecover(void)
{
    if (bno055_need_reset) {
        if (HAL_GetTick() - imu_reset_time > 5000) {  // tránh reset liên tục
            imu_reset_time = HAL_GetTick();
//            printf("⚠️ IMU recover attempt...\r\n");

            // 1. Reset I2C bus
            I2C_ManualBusRecovery();

            // 2. Reset IMU
            SaveIMUOffsetBeforeReset();
            ResetBNO055();
            ApplyIMUOffsetAfterReset();

            // 3. Đợi SYS_STATUS = 5 (Fusion Algorithm Running)
            uint8_t sys_status = 0;
            uint32_t start = HAL_GetTick();
            do {
                BNO055_IT_Read(P_BNO055, SYS_STATUS_ADDR, &sys_status, 1);
                HAL_Delay(20);
            } while (sys_status != 5 && (HAL_GetTick() - start < 2000));

            if (sys_status == 5) {
                imu_recover_fail_count = 0;
                bno055_need_reset = 0;
                imu_warmup_done = 0;                  // 🔹 reset lại warm-up
                imu_warmup_start = HAL_GetTick();     // bắt đầu đếm warm-up
                printf("✅ IMU recovered, entering warm-up phase\r\n");
            } else {
                imu_recover_fail_count++;
                printf("❌ IMU recover failed (%d)\r\n", imu_recover_fail_count);

                if (imu_recover_fail_count >= 3) {
                    printf("🚨 Too many IMU failures → system reset\r\n");
                    NVIC_SystemReset();
                }
            }

            // Clear cờ lỗi I2C
            BNO055_I2C_Error = 0;
            BNO055_I2C_Done  = 0;
        }
    }

    // --- Sau khi reset, bỏ qua dữ liệu vài trăm ms ---
    if (!imu_warmup_done && (HAL_GetTick() - imu_warmup_start > 2000)) {
        imu_warmup_done = 1;
        printf("✅ IMU warm-up finished, data should be valid now\r\n");
    }
}



bool BNO055_IsStable(void)
{
    return (HAL_GetTick() - imu_reset_time > 1000);  // chờ 1 giây
}


void CAN_Loopback_Test(void)
{
	  uint8_t tmp[8] = { 0x3F, 0xFF, 0x80, 0x77, 0, 0, 0, 0 };
	      memcpy(txData, tmp, sizeof(tmp));
    if (CAN_SendNonBlocking(&hcan1, &TxHeader, txData, &TxMailbox) != HAL_OK) {
        HAL_UART_Transmit(&huart1, (uint8_t*)"TX FAIL\r\n", 9, HAL_MAX_DELAY);
        return;
    } else {
        HAL_UART_Transmit(&huart1, (uint8_t*)"TX OK\r\n", 7, HAL_MAX_DELAY);
    }

    HAL_Delay(50);  // Cho frame vào FIFO

HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &RxHeader, rxData);

        char buf[64];
        sprintf(buf, "\nRX OK: ID=0x%03X DLC=%lu DATA=%02X %02X %02X %02X %02X %02X %02X %02X\r\n",
                (unsigned int)RxHeader.StdId,
                RxHeader.DLC,
                rxData[0], rxData[1], rxData[2], rxData[3],rxData[4],rxData[5],rxData[6],rxData[7]);
        HAL_UART_Transmit(&huart1, (uint8_t*)buf, strlen(buf), HAL_MAX_DELAY);
}


HAL_StatusTypeDef CAN_SendString(uint16_t stdId, const char *str)
{
    CAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0};
    uint32_t TxMailbox;
    size_t len = strlen(str);
    if (len > 8) len = 8;
    memcpy(TxData, str, len);

    TxHeader.StdId = stdId;
    TxHeader.IDE = CAN_ID_STD;
    TxHeader.RTR = CAN_RTR_DATA;

    TxHeader.DLC = len;
    TxHeader.TransmitGlobalTime = DISABLE;

    HAL_StatusTypeDef status = CAN_SendNonBlocking(&hcan1, &TxHeader, TxData, &TxMailbox);

    if (status != HAL_OK) {
        char err[] = "CAN FRAME SEND FAIL\r\n";
        HAL_UART_Transmit(&huart1, (uint8_t*)err, strlen(err), HAL_MAX_DELAY);
    }

    return status;
}
HAL_StatusTypeDef CAN_SendTopicData(uint16_t topic_id, uint8_t *data, uint8_t len)
{
    uint32_t TxMailbox;
    HAL_StatusTypeDef status = HAL_ERROR;
    uint32_t start = HAL_GetTick();
    const uint32_t timeout_ms = 3;   // retry tối đa 3ms
    static uint8_t can_recover_fail_count = 0;

    if (len > 8) len = 8;

    TxHeader.StdId = topic_id;
    TxHeader.IDE = CAN_ID_STD;
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.DLC = len;
    TxHeader.TransmitGlobalTime = DISABLE;

    // --- Retry loop ---
    do {
        if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0) {
            status = HAL_CAN_AddTxMessage(&hcan1, &TxHeader, data, &TxMailbox);
            if (status == HAL_OK) {
                return HAL_OK;  // gửi thành công
            }
        }
    } while ((HAL_GetTick() - start) < timeout_ms);

    // --- Nếu tới đây nghĩa là lỗi ---
    printf("⚠️ CAN TX failed (topic 0x%03X)\r\n", topic_id);

    // 1. Abort tất cả mailbox
    HAL_CAN_AbortTxRequest(&hcan1, 0x7);

    // 2. Thử restart CAN
    HAL_CAN_Stop(&hcan1);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1,
        CAN_IT_ERROR_WARNING |
        CAN_IT_ERROR_PASSIVE |
        CAN_IT_BUSOFF |
        CAN_IT_LAST_ERROR_CODE |
        CAN_IT_ERROR);

    // 3. Nếu lỗi lặp lại quá nhiều -> reset hệ thống
    if (++can_recover_fail_count >= 5) {
        printf("🚨 Too many CAN failures → System reset\r\n");
        NVIC_SystemReset();
    }

    return HAL_TIMEOUT;
}


extern MQ135_HandleTypeDef mq135;
extern uint8_t currentUID[UID_LEN];  // từ rfid.c
extern uint32_t debug_timer;
extern uint32_t imu_timer;
extern volatile uint8_t timer10ms_flag ;

extern volatile uint8_t CAN_SEND_ALL;
extern volatile uint8_t CAN_SEND_US01 ;


void Send_All_SensorData_CAN(void)
{
    // ✅ 1. CHỈ GỬI KHI MASTER RA LỆNH (ID = 0x020)


    // ✅ 2. GỬI IMU
    if (BNO055_IsStable() && imu_warmup_done) {
//        BNO055_SendEulerCAN();
        BNO055_SendQuaternionCAN();
        BNO055_SendGyroCAN();
//    	BNO055_SendYaw_quaternion();

    }

    // ✅ 3. GỬI SIÊU ÂM
    US01_SendAllDistances_CAN();       // Gửi qua CAN
//    uint8_t signal = 0x00;
//    uint32_t Truoc2 = US01_GetDistance(0);
//    uint32_t Truoc1 = US01_GetDistance(2);
//    uint32_t Trai   = US01_GetDistance(1);
//    uint32_t Phai   = US01_GetDistance(3);
//    // Kiểm tra các vùng
//    bool Truoc_OK  = (Truoc1 < 30 && Truoc1 != 0) || (Truoc2 < 30 && Truoc2 != 0);
//    bool HaiBen_OK = (Trai   < 25 && Trai   != 0) || (Phai   < 25 && Phai   != 0);
//    bool BaBen_OK  = Truoc_OK && HaiBen_OK;
//    bool TatCa_OK  = (Truoc1 < 25 && Truoc1 != 0) &&
//                     (Truoc2 < 25 && Truoc2 != 0) &&
//                     (Trai   < 20 && Trai   != 0) &&
//                     (Phai   < 20 && Phai   != 0);
//
//    // Xác định giá trị gửi
//    if (TatCa_OK) {
//        signal = 0x03;
//    } else if (BaBen_OK) {
//        signal = 0x02;
//    } else if (Truoc_OK) {
//        signal = 0x01;
//    } else {
//        signal = 0x00; // Ra khỏi 3 trường hợp trên
//    }
//
//    // Luôn gửi giá trị hiện tại nhưng không để LED bị treo nếu CAN lỗi
//    uint8_t data[8] = {0};
//    data[0] = signal;
//    if (HAL_CAN_GetState(&hcan1) == HAL_CAN_STATE_READY ||
//        HAL_CAN_GetState(&hcan1) == HAL_CAN_STATE_LISTENING)
//    {
//        if (CAN_SendTopicData(TOPIC_ID_SENSOR, data, 8) != HAL_OK) {
//            // Bỏ qua lỗi CAN, LED vẫn hoạt động
//        }
//    }

}

void SEND_ALL (void){
if (CAN_SEND_ALL == 0)
    return;

CAN_SEND_ALL = 0;  // reset cờ ngay khi bắt đầu xử lý
 Send_All_SensorData_CAN();
}
