/*
 * BNO055.c
 *
 *  Created on: Mar 6, 2024
 *      Author: TRƯƠNG VŨ HOÀI PHÚ
 *
 *  (based on user's original file) :contentReference[oaicite:0]{index=0}
 */
#include "BNO055_STM32.h"
#include <string.h>
#include <stdio.h>
#include "can_topic.h"
#include "math.h"
#include "BN055_IT.h"


// Nếu prototype 2 wrapper đã có trong header thì các dòng extern dưới đây là dư nhưng vẫn an toàn.
extern HAL_StatusTypeDef BNO055_IT_Read (uint8_t devAddr, uint8_t regAddr, uint8_t *pData, uint16_t len);
extern HAL_StatusTypeDef BNO055_IT_Write(uint8_t devAddr, uint8_t regAddr, uint8_t *pData, uint16_t len);

// --- Giữ offset Euler để khôi phục góc sau reset ---
static BNO055_EulerFloat_t imu_offset = {0};
extern volatile uint8_t BNO055_I2C_Error ;
/* --- Vùng Flash để lưu calibration (cuối bộ nhớ) --- */
#define FLASH_CALIB_ADDR  0x080E0000U  // Ví dụ: cuối Flash của STM32F407 (sector 11)

/* --- Prototype nội bộ --- */
static bool Flash_Calib_Valid(void);
static void Save_Calibration_To_Flash(const BNO055_Offsets_t *calib);
static void Load_Calibration_From_Flash(BNO055_Offsets_t *calib);
// --- Calibration mặc định, đã hiệu chỉnh sẵn ---
//static const BNO055_Offsets_t default_calib = {
//    22,   // accel_offset_x
//    -18,  // accel_offset_y
//    -35,  // accel_offset_z
//    186,  // mag_offset_x
//    161,  // mag_offset_y
//    -337, // mag_offset_z
//    -2,   // gyro_offset_x
//    1,    // gyro_offset_y
//    -1,   // gyro_offset_z
//    1000, // accel_radius
//    376   // mag_radius
//};

static const BNO055_Offsets_t default_calib = {
    0, 0, 0,
    180, 150, -350,
    -2, 1, 0,
    1000, 400
};

//CÁC BƯỚC:
//
//1. Khởi tạo cảm biến(Init – BNO055_Init)

//- Set mode về CONFIG_MODE → để cho phép cấu hình.
//- Chuyển sang Page 1, cấu hình : Dải đo gia tốc(SET_Accel_Range()).
//- Chuyển về Page 0.
//- Chọn nguồn xung nhịp(Clock Source – nội bộ hay ngoài).
//- Cấu hình lại trục(remap trục).Chọn đơn vị đo(m / s², độ, ...).
//- Cài đặt chế độ nguồn(normal / low - power).
//- Đặt mode hoạt động chính(VD : NDOF).
//- Sau bước này, cảm biến bắt đầu hoạt động và sẵn sàng cung cấp dữ liệu.

//2. ĐỌC DỮ LIỆU (READ_DATA)

//Dựa vào loại sensor được yêu cầu(GYRO, ACCEL, EULER, QUATERNION, ...), hàm sẽ :
//Gửi lệnh I2C_Mem_Read để đọc đúng địa chỉ thanh ghi dữ liệu(6 hoặc 8 byte).
//Chuyển dữ liệu uint8_t → int16_t → float đúng theo scaling.
//Ví dụ :
//Gia tốc : RAW / 100.0
//Gyro : RAW / 16.0
//Quaternion : RAW / (1 << 14)

//3.  Kiểm tra trạng thái hệ thống (CHECK_STATUS)
//Đọc các thanh ghi :
//ST_RESULT_ADDR: kiểm tra self - test.
//SYS_STATUS_ADDR : hệ thống đã sẵn sàng chưa.
//SYS_ERR_ADDR : có lỗi hệ thống không.

//4. Đặt mode hoạt động(Set_Operation_Mode())
//Chuyển đổi giữa các chế độ hoạt động :
//NDOF → full sensor fusion(9 DOF)
//IMU, COMPASS, MAG_ONLY, ...
//Phải đặt về CONFIG_MODE trước khi đổi mode.

//5. Hiệu chuẩn cảm biến(Calibrate_BNO055())
//Đặt chế độ hoạt động.
//Hướng dẫn người dùng đặt thiết bị đúng cách.
//Đợi từng thành phần đạt mức calib == 3:
//Gyro, Accel, Mag, System.
//Ghi hoặc đọc lại offset nếu cần.

//6. Ghi và đọc offset(calib dữ liệu)
//getSensorOffsets() → đọc 22 byte offset.
//setSensorOffsets() → ghi 22 byte offset vào cảm biến.
//Giúp giữ lại hiệu chuẩn giữa các lần tắt / mở nguồn.

//7. Các tiện ích khác
//SelectPage() → chuyển giữa Page 0 & Page 1.
//ResetBNO055() → phần mềm reset cảm biến.
//SetPowerMODE() → đổi giữa normal / low power / suspend.

/*!
 *   @brief  Gets the latest system status info
 *
 *   @param  BNO_status_t structure that contains status information
 *           STresult, SYSError and SYSStatus
 *
 *   @retval None
 */
void Check_Status(BNO_Status_t *result){  
	//Kiểm tra và xử lý trạng thái
	//Đọc các thanh ghi:
		//ST_RESULT_ADDR: Kết quả tự kiểm tra
		// SYS_STATUS_ADDR : Trạng thái hệ thống
		//SYS_ERR_ADDR : Mã lỗi hệ thống
	HAL_StatusTypeDef status;
	uint8_t value;

	  /* Self Test Results
	     1 = test passed, 0 = test failed

	     Bit 0 = Accelerometer self test
	     Bit 1 = Magnetometer self test
	     Bit 2 = Gyroscope self test
	     Bit 3 = MCU self test
	     0x0F = all good!
	   */
	status = BNO055_IT_Read(P_BNO055, ST_RESULT_ADDR, &value, 1);
	if (status != HAL_OK) {
	    printf("I2C Read Error: ST_RESULT_ADDR\n");
	}
	HAL_Delay(50);
	result->STresult = value;
	value=0;

	  /* System Status (see section 4.3.58)
	     0 = Idle
	     1 = System Error
	     2 = Initializing Peripherals
	     3 = System Iniitalization
	     4 = Executing Self-Test
	     5 = Sensor fusio algorithm running
	     6 = System running without fusion algorithms
	   */
	status = BNO055_IT_Read(P_BNO055, SYS_STATUS_ADDR, &value, 1);
	if (status != HAL_OK) {
	    printf("I2C Read Error: SYS_STATUS_ADDR\n");
	}
	HAL_Delay(50);
	result->SYSStatus = value;
	value=0;
	  /* System Error (see section 4.3.59)
	     0 = No error
	     1 = Peripheral initialization error
	     2 = System initialization error
	     3 = Self test result failed
	     4 = Register map value out of range
	     5 = Register map address out of range
	     6 = Register map write error
	     7 = BNO low power mode not available for selected operation mode
	     8 = Accelerometer power mode not available
	     9 = Fusion algorithm configuration error
	     A = Sensor configuration error
	   */
	status = BNO055_IT_Read(P_BNO055, SYS_ERR_ADDR, &value, 1);
	if (status != HAL_OK) {
	    printf("I2C Read Error: SYS_ERR_ADDR\n");
	}
	HAL_Delay(50);
	result->SYSError = value;
}

/*!
 *   @brief  Changes register page
 *
 *   @param  Page number
 *   		Possible Arguments
 * 			[PAGE_0
 * 			 PAGE_1]
 *
 * 	 @retval None
 */
void SelectPage(uint8_t page){  //BNO055 có 2 page thanh ghi: PAGE 0 và PAGE 1 → Chuyển qua lại giữa chúng.

	if(BNO055_IT_Write(P_BNO055, PAGE_ID_ADDR, &page, 1) != HAL_OK){
		printf("Register page replacement could not be set\n");
	}
	HAL_Delay(50);
}

/**
  * @brief  Software Reset to BNO055
  *
  * @param  None
  *
  * @retval None
  */
void ResetBNO055(void)
{
    uint8_t chip_id = 0;
    uint32_t start;

    printf("🔄 Reinitializing BNO055 (no full reset)...\n");

    // 1️⃣ Đọc thử CHIP_ID để đảm bảo IMU đang phản hồi
    start = HAL_GetTick();
    do {
        if (BNO055_IT_Read(P_BNO055, CHIP_ID_ADDR, &chip_id, 1) == HAL_OK && chip_id == BNO055_ID) {
            break;
        }
        HAL_Delay(10);
    } while (HAL_GetTick() - start < 500);

    if (chip_id != BNO055_ID) {
        // Nếu không phản hồi → reset phần cứng (phòng trường hợp IMU treo thật)
        printf("⚠️ IMU không phản hồi → thử soft-reset SYS_TRIGGER=0x20\n");
        uint8_t reset_cmd = 0x20;
        BNO055_IT_Write(P_BNO055, SYS_TRIGGER_ADDR, &reset_cmd, 1);
        HAL_Delay(700);

        // Đọc lại chip ID
        start = HAL_GetTick();
        do {
            BNO055_IT_Read(P_BNO055, CHIP_ID_ADDR, &chip_id, 1);
            HAL_Delay(10);
        } while (chip_id != BNO055_ID && (HAL_GetTick() - start < 2000));

        if (chip_id != BNO055_ID) {
            printf("❌ ResetBNO055: Chip ID không hợp lệ sau reset!\n");
            return;
        }
    }

    // 2️⃣ Re-init lại cấu hình mà KHÔNG reset quaternion
    BNO055_Init();
    printf("✅ BNO055 reinitialized (no yaw reset)\n");

    // 3️⃣ Đợi fusion sẵn sàng
    uint8_t sys_status = 0;
    start = HAL_GetTick();
    do {
        BNO055_IT_Read(P_BNO055, SYS_STATUS_ADDR, &sys_status, 1);
        HAL_Delay(50);
    } while (sys_status != 5 && (HAL_GetTick() - start < 2000));

    if (sys_status == 5)
        printf("✅ Fusion algorithm running\n");
    else
        printf("⚠️ SYS_STATUS=%d (sensor chưa sẵn sàng)\n", sys_status);
}



/*!
 *   @brief  Reads various data measured by BNO055
 *
 *   @param  Register base address of the data to be read
 * 			Possible arguments
 * 			[SENSOR_ACCEL
 *			 SENSOR_GYRO
 * 			 SENSOR_MAG
 *			 SENSOR_EULER
 *			 SENSOR_LINACC
 *			 SENSOR_GRAVITY
 *			 SENSOR_QUATERNION]
 *
 *   @retval Structure containing the values ​​of the read data
 */
void I2C_ManualBusRecovery(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    // 1. Tắt I2C peripheral (dùng I2C3)
    HAL_I2C_DeInit(&bno_i2c);

    // 2. Bật clock cho GPIOA, GPIOC
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    // 3. Cấu hình SCL (PA8) và SDA (PC9) làm output open-drain
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;

    // PA8 = SCL
    GPIO_InitStruct.Pin = GPIO_PIN_8;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // PC9 = SDA
    GPIO_InitStruct.Pin = GPIO_PIN_9;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    // 4. Phát 9 xung clock trên SCL để giải phóng SDA
    for (int i = 0; i < 9; i++) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET); // SCL high
        HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET); // SCL low
        HAL_Delay(1);
    }

    // 5. Phát STOP condition giả: SDA low -> SCL high -> SDA high
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_RESET); // SDA low
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);   // SCL high
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9, GPIO_PIN_SET);   // SDA high
    HAL_Delay(1);

    // 6. Trả lại GPIO cho peripheral I2C3
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Alternate = GPIO_AF4_I2C3;
    GPIO_InitStruct.Pin       = GPIO_PIN_8; // PA8 (SCL)
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_9; // PC9 (SDA)
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    // 7. Bật lại I2C3
    HAL_I2C_Init(&bno_i2c);

    printf("🔄 I2C3 bus recovered (PA8-SCL, PC9-SDA)\r\n");
}



extern volatile uint8_t bno055_need_reset;
static uint8_t imu_read_fail_count = 0;


void ReadData(BNO055_Sensors_t *sensorData, BNO055_Sensor_Type sensors)
{
    uint8_t buffer[8];

    if (sensors & SENSOR_GRAVITY) {
        if (BNO055_IT_Read(P_BNO055, BNO_GRAVITY, buffer, 6) == HAL_OK) {
            sensorData->Gravity.X = (int16_t)((buffer[1] << 8) | buffer[0]) / 100.0f;
            sensorData->Gravity.Y = (int16_t)((buffer[3] << 8) | buffer[2]) / 100.0f;
            sensorData->Gravity.Z = (int16_t)((buffer[5] << 8) | buffer[4]) / 100.0f;
        }
    }

    if (sensors & SENSOR_QUATERNION) {
        if (BNO055_IT_Read(P_BNO055, BNO_QUATERNION, buffer, 8) == HAL_OK) {
            sensorData->Quaternion.W = (int16_t)((buffer[1] << 8) | buffer[0]) / (1 << 14);
            sensorData->Quaternion.X = (int16_t)((buffer[3] << 8) | buffer[2]) / (1 << 14);
            sensorData->Quaternion.Y = (int16_t)((buffer[5] << 8) | buffer[4]) / (1 << 14);
            sensorData->Quaternion.Z = (int16_t)((buffer[7] << 8) | buffer[6]) / (1 << 14);
        }
    }

    if (sensors & SENSOR_LINACC) {
        if (BNO055_IT_Read(P_BNO055, BNO_LINACC, buffer, 6) == HAL_OK) {
            sensorData->LineerAcc.X = (int16_t)((buffer[1] << 8) | buffer[0]) / 100.0f;
            sensorData->LineerAcc.Y = (int16_t)((buffer[3] << 8) | buffer[2]) / 100.0f;
            sensorData->LineerAcc.Z = (int16_t)((buffer[5] << 8) | buffer[4]) / 100.0f;
        }
    }

    if (sensors & SENSOR_GYRO) {
        if (BNO055_IT_Read(P_BNO055, BNO_GYRO, buffer, 6) == HAL_OK) {
            sensorData->Gyro.X = (int16_t)((buffer[1] << 8) | buffer[0]) / 16.0f;
            sensorData->Gyro.Y = (int16_t)((buffer[3] << 8) | buffer[2]) / 16.0f;
            sensorData->Gyro.Z = (int16_t)((buffer[5] << 8) | buffer[4]) / 16.0f;
        }
    }

    if (sensors & SENSOR_ACCEL) {
        if (BNO055_IT_Read(P_BNO055, BNO_ACCEL, buffer, 6) == HAL_OK) {
            sensorData->Accel.X = (int16_t)((buffer[1] << 8) | buffer[0]) / 100.0f;
            sensorData->Accel.Y = (int16_t)((buffer[3] << 8) | buffer[2]) / 100.0f;
            sensorData->Accel.Z = (int16_t)((buffer[5] << 8) | buffer[4]) / 100.0f;
        }
    }

    if (sensors & SENSOR_MAG) {
        if (BNO055_IT_Read(P_BNO055, BNO_MAG, buffer, 6) == HAL_OK) {
            sensorData->Magneto.X = (int16_t)((buffer[1] << 8) | buffer[0]) / 16.0f;
            sensorData->Magneto.Y = (int16_t)((buffer[3] << 8) | buffer[2]) / 16.0f;
            sensorData->Magneto.Z = (int16_t)((buffer[5] << 8) | buffer[4]) / 16.0f;
        }
    }

    if (sensors & SENSOR_EULER) {
        if (BNO055_IT_Read(P_BNO055, BNO_EULER, buffer, 6) == HAL_OK) {
            sensorData->Euler.X = (int16_t)((buffer[1] << 8) | buffer[0]) / 16.0f; // yaw
            sensorData->Euler.Y = (int16_t)((buffer[3] << 8) | buffer[2]) / 16.0f; // pitch
            sensorData->Euler.Z = (int16_t)((buffer[5] << 8) | buffer[4]) / 16.0f; // roll
        }
        else {
            if (++imu_read_fail_count >= 3) {
                bno055_need_reset = 1;
                imu_read_fail_count = 0;
            }
    }
}
}



/*!
 *  @brief  Puts the chip in the specified operating mode
 *  @param  Operation modes
 *          Mode Values;
 *           [CONFIG_MODE
 *            ACC_ONLY
 *            MAG_ONLY
 *            GYR_ONLY
 *            ACC_MAG
 *            ACC_GYRO
 *            MAG_GYRO
 *            AMG
 *            IMU
 *            COMPASS
 *            M4G
 *            NDOF_FMC_OFF
 *            NDOF]
 *
 *  @retval None
 */
void Set_Operation_Mode(Op_Modes_t Mode){ //Đặt chế độ hoạt động (e.g. NDOF, IMU, CONFIG_MODE...)

	SelectPage(PAGE_0);
	if(BNO055_IT_Write(P_BNO055, OPR_MODE_ADDR, &Mode, 1) != HAL_OK){
		printf("Operation mode could not be set!\n");
	}
	else printf("Operation mode switching succeeded.\n");

	if(Mode == CONFIG_MODE) HAL_Delay(19);
	else HAL_Delay(9);
}

/*!
 *  @brief  Set the power mode of BNO055
 *  @param  power modes
 *          possible values
 *           [BNO055_NORMAL_MODE
 *            BNO055_LOWPOWER_MODE
 *            BNO055_SUSPEND_MODE]
 *
 *  @retval None
 */
void SetPowerMODE(uint8_t BNO055_){ //Cấu hình power mode: Normal, Low-power, Suspend.

	if(BNO055_IT_Write(P_BNO055, PWR_MODE_ADDR, &BNO055_, 1) != HAL_OK)
	{
		printf("Power mode could not be set!\n");
	}
	else
	{
		printf("Power mode switching succeeded.\n");
	}
	HAL_Delay(50);
}

/*!
 *  @brief  Selects the chip's clock source
 *  @param  Source
 *          possible values
 *           [CLOCK_EXTERNAL
 *            CLOCK_INTERNAL]
 *
 *  @retval None
 */
void Clock_Source(uint8_t source) { //Chọn xung clock nội/ngoại.

	//7th bit: External Crystal=1; Internal Crystal=0
	BNO055_IT_Write(P_BNO055, SYS_TRIGGER_ADDR, &source, 1);
}

/*!
 *  @brief  Changes the chip's axis signs and remap
 *  @param  remapcode and signcode
 *         	Default Parameters:[DEFAULT_AXIS_REMAP(0x24), DEFAULT_AXIS_SIGN(0x00)]
 *
 *  @retval None
 */
void BNO055_Axis(uint8_t remap, uint8_t sign){ // Chuyển đổi trục (Axis remap)

	//Gán lại trục X–Y–Z hoặc đảo dấu (khi lắp cảm biến không đúng hướng).
	//Ví dụ : nếu gắn nghiêng 90°, có thể đổi trục để kết quả đúng.

	BNO055_IT_Write(P_BNO055, AXIS_MAP_CONFIG_ADDR, &remap, 1);
	HAL_Delay(20);
	BNO055_IT_Write(P_BNO055, AXIS_MAP_SIGN_ADDR, &sign, 1);
	HAL_Delay(100);
}

/*!
 *  @brief  Sets the accelerometer range
 *  @param  range
 *          possible values
 *           [Range_2G
 *            Range_4G
 *            Range_8G
 *            Range_16G]
 *
 *  @retval None
 */
void SET_Accel_Range(uint8_t range){

	BNO055_IT_Write(P_BNO055, ACC_CONFIG_ADDR, &range, 1);
	HAL_Delay(100);
}

/**
  * @brief  Initialization of BNO055
  *
  * @param  Init argument to a BNO055_Init_t structure that contains
  *         the configuration information for the BNO055 device.
  *
  * @retval None
  */


/**
 * @brief Áp dụng dữ liệu hiệu chuẩn (offset) cho BNO055 để giữ yaw tuyệt đối khi bật lại nguồn.
 *
 * @param offsets  Cấu trúc chứa 11 giá trị offset (Accel, Mag, Gyro, Radius)
 */
void BNO055_ApplyCalibration(const BNO055_Offsets_t *offsets)
{
    uint8_t calib_data[22];

    // ---- 1️⃣ Chuyển struct sang mảng 22 byte (little-endian) ----
    calib_data[0]  = (uint8_t)(offsets->accel_offset_x & 0xFF);
    calib_data[1]  = (uint8_t)((offsets->accel_offset_x >> 8) & 0xFF);
    calib_data[2]  = (uint8_t)(offsets->accel_offset_y & 0xFF);
    calib_data[3]  = (uint8_t)((offsets->accel_offset_y >> 8) & 0xFF);
    calib_data[4]  = (uint8_t)(offsets->accel_offset_z & 0xFF);
    calib_data[5]  = (uint8_t)((offsets->accel_offset_z >> 8) & 0xFF);

    calib_data[6]  = (uint8_t)(offsets->mag_offset_x & 0xFF);
    calib_data[7]  = (uint8_t)((offsets->mag_offset_x >> 8) & 0xFF);
    calib_data[8]  = (uint8_t)(offsets->mag_offset_y & 0xFF);
    calib_data[9]  = (uint8_t)((offsets->mag_offset_y >> 8) & 0xFF);
    calib_data[10] = (uint8_t)(offsets->mag_offset_z & 0xFF);
    calib_data[11] = (uint8_t)((offsets->mag_offset_z >> 8) & 0xFF);

    calib_data[12] = (uint8_t)(offsets->gyro_offset_x & 0xFF);
    calib_data[13] = (uint8_t)((offsets->gyro_offset_x >> 8) & 0xFF);
    calib_data[14] = (uint8_t)(offsets->gyro_offset_y & 0xFF);
    calib_data[15] = (uint8_t)((offsets->gyro_offset_y >> 8) & 0xFF);
    calib_data[16] = (uint8_t)(offsets->gyro_offset_z & 0xFF);
    calib_data[17] = (uint8_t)((offsets->gyro_offset_z >> 8) & 0xFF);

    calib_data[18] = (uint8_t)(offsets->accel_radius & 0xFF);
    calib_data[19] = (uint8_t)((offsets->accel_radius >> 8) & 0xFF);
    calib_data[20] = (uint8_t)(offsets->mag_radius & 0xFF);
    calib_data[21] = (uint8_t)((offsets->mag_radius >> 8) & 0xFF);

    // ---- 2️⃣ Kiểm tra chip sẵn sàng ----
    uint8_t chip_id = 0;
    do {
        HAL_I2C_Mem_Read(&bno_i2c, P_BNO055, CHIP_ID_ADDR, 1, &chip_id, 1, 10);
        HAL_Delay(10);
    } while (chip_id != BNO055_ID);

    // ---- 3️⃣ Vào CONFIG_MODE ----
    Set_Operation_Mode(CONFIG_MODE);
    HAL_Delay(25);

    // ---- 4️⃣ Ghi toàn bộ 22 byte offset ----
    if (HAL_I2C_Mem_Write(&bno_i2c, P_BNO055, ACC_OFFSET_X_LSB_ADDR, 1, calib_data, sizeof(calib_data), 100) != HAL_OK)
    {
        printf("⚠️ Lỗi ghi calibration offset vào IMU!\r\n");
        return;
    }
    HAL_Delay(25);

    // ---- 5️⃣ Cấu hình lại Power Mode, Units ----
    uint8_t pwr_mode = BNO055_NORMAL_MODE;
    HAL_I2C_Mem_Write(&bno_i2c, P_BNO055, PWR_MODE_ADDR, 1, &pwr_mode, 1, 100);
    HAL_Delay(10);

    uint8_t unit_sel = UNIT_ORI_WINDOWS | UNIT_TEMP_CELCIUS | UNIT_EUL_DEG | UNIT_GYRO_DPS | UNIT_ACC_MS2;
    HAL_I2C_Mem_Write(&bno_i2c, P_BNO055, UNIT_SEL_ADDR, 1, &unit_sel, 1, 100);
    HAL_Delay(10);

    // ---- 6️⃣ Trở lại NDOF ----
    uint8_t ndof = NDOF;
    HAL_I2C_Mem_Write(&bno_i2c, P_BNO055, OPR_MODE_ADDR, 1, &ndof, 1, 100);
    HAL_Delay(700);

    printf("✅ Calibration offsets applied (Yaw giữ ổn định sau reset)\r\n");
}

void BNO055_SetAccelConfig(uint8_t range, uint8_t bandwidth, uint8_t pwr)
{
    uint8_t value = (range & 0x03) | (bandwidth & 0x1C) | (pwr & 0x03);
    BNO055_IT_Write(P_BNO055, ACC_CONFIG_ADDR, &value, 1);
}


void BNO055_SetGyroConfig(uint8_t range, uint8_t bandwidth, uint8_t pwr)
{
    uint8_t cfg0 = (range & 0x07) | (bandwidth & 0xF8);
    uint8_t cfg1 = pwr;

    BNO055_IT_Write(P_BNO055, GYRO_CONFIG_0_ADDR, &cfg0, 1);
    BNO055_IT_Write(P_BNO055, GYRO_CONFIG_1_ADDR, &cfg1, 1);
}


void BNO055_Init(void){  //Khởi tạo toàn bộ cảm biến
	// Gồm các bước:

	//Vào chế độ cấu hình
	//Đặt page = 1, cấu hình dải gia tốc
	//Đặt page = 0, chọn clock, map trục, chọn đơn vị(m / s² hay g…)
	//Đặt chế độ nguồn
	//Đặt chế độ hoạt động chính(ví dụ NDOF)
    BNO055_Init_t Init;

    Init.Unit_Sel     = UNIT_ORI_WINDOWS | UNIT_TEMP_CELCIUS | UNIT_EUL_DEG | UNIT_GYRO_DPS | UNIT_ACC_MS2;
    Init.Axis         = DEFAULT_AXIS_REMAP;
    Init.Axis_sign    = DEFAULT_AXIS_SIGN;
    Init.Mode         = BNO055_NORMAL_MODE;
    Init.OP_Modes     = NDOF;
    Init.Clock_Source = CLOCK_EXTERNAL;
    Init.ACC_Range    = Range_2G;

	//Set operation mode to config_mode for initialize all register
	Set_Operation_Mode(CONFIG_MODE); // cấu hình
	HAL_Delay(50);
	/*
	 * Set register page number to 1
	 * Configure Accelerometer range
	 */
	SelectPage(PAGE_1);
	SET_Accel_Range(Init.ACC_Range);
	BNO055_SetAccelConfig(Range_4G, ACC_BW_125HZ, ACC_PM_NORMAL);
	BNO055_SetGyroConfig(GYR_RANGE_125DPS, GYR_BW_32HZ, GYR_PM_NORMAL);
	HAL_Delay(50);

	//Set register page number to 0
	SelectPage(PAGE_0);
	HAL_Delay(50);

	//Read clock status. If status=0 then it is free to configure the clock source
	uint8_t status;
	BNO055_IT_Read(P_BNO055, SYS_CLK_STATUS_ADDR, &status, 1);
	HAL_Delay(50);
	//Checking if the status bit is 0
	if(status == 0)
	{
		//Changing clock source
		Clock_Source(Init.Clock_Source);
		HAL_Delay(100);
	}

	//Configure axis remapping and signing
	BNO055_Axis(Init.Axis, Init.Axis_sign);
	HAL_Delay(100);

	//Configure data output format and the measurement unit
	BNO055_IT_Write(P_BNO055, UNIT_SEL_ADDR, &Init.Unit_Sel, 1);
	HAL_Delay(100);

	//Set power mode
	SetPowerMODE(Init.Mode);
	HAL_Delay(100);

	//Set operation mode
	Set_Operation_Mode(Init.OP_Modes);
	HAL_Delay(100);

	printf("BNO055 Initialization process is done!\n");
}



/**
  * @brief  Gets calibration status of accel, gyro, mag and system
  *
  * @param  None
  *
  * @retval Calib_status_t structure that contains
  *         the calibration status of accel, gyro, mag and system.
  */
void getCalibration(Calib_status_t *calib) { // Hiệu chuẩn (calibration)

	//Đọc thanh ghi CALIB_STAT_ADDR(1 byte) : Trích xuất tình trạng hiệu chuẩn(0–3) của từng sensor.
	//Calibrate_BNO055()
	//	Hướng dẫn người dùng thực hiện hiệu chuẩn từng phần(Gyro → Accel → Mag → System).
	//In ra trạng thái khi đủ 3 / 3 (fully calibrated).

    uint8_t calData;

    // Read calibration status register using I2C
    HAL_StatusTypeDef status = BNO055_IT_Read(P_BNO055, CALIB_STAT_ADDR, &calData, 1);

    // Check if read was successful
    if (status == HAL_OK) {

        // Extract calibration status values
        calib->System = (calData >> 6) & 0x03;
        calib->Gyro   = (calData >> 4) & 0x03;
        calib->Acc    = (calData >> 2) & 0x03;
        calib->MAG    =  calData       & 0x03;

    } else {
        printf("Failed to read calibration status register.\n");
    }
}

/**
  * @brief  Gets sensor offsets
  *
  * @param  22 byte long buffer to hold offset data
  *
  * @retval None
  *
  */
void getSensorOffsets(uint8_t *calibData) { //Ghi & đọc thông số offset

        // Save the current mode
        uint8_t lastMode = getCurrentMode();

        // Switch to CONFIG mode
        Set_Operation_Mode(CONFIG_MODE); // Vào CONFIG_MODE, đọc 22 bytes offset data từ cảm biến.
        printf("Switched to CONFIG mode.\n");

        // Read the offset registers
        BNO055_IT_Read(P_BNO055, ACC_OFFSET_X_LSB_ADDR, calibData, 22); // Viết lại 22 bytes offset vào thanh ghi offset.
        printf("Calibration data obtained.\n");

        // Restore the previous mode
        Set_Operation_Mode(lastMode);
        printf("Restored to previous mode.\n");
}

/**
  * @brief  Sets sensor offsets
  *
  * @param  22 byte long buffer containing offset data
  *
  * @retval None
  *
  */
void setSensorOffsets(const uint8_t *calibData) {
    uint8_t lastMode = getCurrentMode();

    // Switch to CONFIG mode
    Set_Operation_Mode(CONFIG_MODE);
    printf("Switched to CONFIG mode.\n");

    // Write calibration data to the sensor's offset registers using memory write
    BNO055_IT_Write(P_BNO055, ACC_OFFSET_X_LSB_ADDR, (uint8_t *)calibData, 22);
    printf("Wrote calibration data to sensor's offset registers.\n");

    // Restore the previous mode
    Set_Operation_Mode(lastMode);
    printf("Restored to previous mode.\n");
}

/**
  * @brief  Checks the calibration status of the sensor
  *
  * @param  None
  *
  * @retval True of False
  *
  */
bool isFullyCalibrated(void) { //Dựa vào getCurrentMode() để xác định xem cần kiểm tra calibration loại nào (e.g. chỉ Accel, hay Acc+Gyro…)
    Calib_status_t calib ={0};
    getCalibration(&calib);

    switch (getCurrentMode()) {
        case ACC_ONLY:
            return (calib.Acc == 3);
        case MAG_ONLY:
            return (calib.MAG == 3);
        case GYRO_ONLY:
        case M4G: /* No magnetometer calibration required. */
            return (calib.Gyro == 3);
        case ACC_MAG:
        case COMPASS:
            return (calib.Acc == 3 && calib.MAG == 3);
        case ACC_GYRO:
        case IMU:
            return (calib.Acc == 3 && calib.Gyro == 3);
        case MAG_GYRO:
            return (calib.MAG == 3 && calib.Gyro == 3);
        default:
            return (calib.System == 3 && calib.Gyro == 3 && calib.Acc == 3 && calib.MAG == 3);
    }
}

/**
  * @brief  Gets the current operating mode of the chip
  *
  * @param  None
  *
  * @retval Operating mode
  *
  */
Op_Modes_t getCurrentMode(void) { //Trả về chế độ hiện tại của cảm biến.

	Op_Modes_t mode;
	BNO055_IT_Read(P_BNO055, OPR_MODE_ADDR, (uint8_t*)&mode, 1);
    return mode;
}

/**
  * @brief  Calibrates BNO055
  *
  * @param  None
  *
  * @retval None
  *
  */
bool Calibrate_BNO055(void) {

	Calib_status_t calib={0};
    printf("Calibrating BNO055 sensor...\n");

    // Set operation mode to FUSION_MODE or appropriate mode for calibration
    Set_Operation_Mode(NDOF);
    HAL_Delay(100);
    // Gyroscope calibration
    printf("Calibrating gyroscope...\n");
    printf("Place the device in a single stable position\n");
    HAL_Delay(1000);  // Simulated gyroscope calibration time

    do {
        getCalibration(&calib);
        HAL_Delay(500);
	} while (calib.Gyro !=3);
    printf("Gyroscope calibration complete.\n");

    // Accelerometer calibration
    printf("Calibrating accelerometer...\n");
    printf("Place the device in 6 different stable positions\n");
    for (int i = 0; i < 6; i++) {
        printf("Position %d\n", i + 1);
        HAL_Delay(1500);  // Simulated accelerometer calibration time
    }

    do {
        getCalibration(&calib);
        HAL_Delay(500);
	} while (calib.Acc !=3);
    printf("Accelerometer calibration complete.\n");

    // Magnetometer calibration
    printf("Calibrating magnetometer...\n");
    printf("Make some random movements\n");
    HAL_Delay(1000);  // Simulated gyroscope calibration time

    do {
        getCalibration(&calib);
        HAL_Delay(500);
	} while (calib.MAG !=3);
    printf("Magnetometer calibration complete.\n");

    // System calibration
    printf("Calibrating system...\n");
    printf("Keep the device stationary until system calibration reaches level 3\n");
    do {
        getCalibration(&calib);
        HAL_Delay(500);
	} while (calib.System !=3);
    HAL_Delay(500);

    // Check calibration status
    while(!isFullyCalibrated()) HAL_Delay(500);
    printf("Sensor is fully calibrated.\n");

    printf("System: %d      Gyro: %d       Accel: %d       MAG: %d\n",calib.System,calib.Gyro , calib.Acc, calib.MAG);
    if(isFullyCalibrated()) return true;
    else return false;
}

BNO055_EulerRaw_t BNO055_ReadEulerRaw(void)
{
	BNO055_EulerRaw_t raw = {0};
	uint8_t buffer[6];

	BNO055_IT_Read(P_BNO055, BNO_EULER, buffer, 6);

	raw.Yaw   = (int16_t)((buffer[1] << 8) | buffer[0]);
	raw.Roll  = (int16_t)((buffer[3] << 8) | buffer[2]);
	raw.Pitch = (int16_t)((buffer[5] << 8) | buffer[4]);

	return raw;
}
BNO055_EulerFloat_t BNO055_ReadEulerFloat(void)
{

	BNO055_EulerRaw_t raw = BNO055_ReadEulerRaw();
	BNO055_EulerFloat_t angle;

	angle.Yaw   = raw.Yaw / 16.0f;
	angle.Roll  = raw.Roll / 16.0f;
	angle.Pitch = raw.Pitch / 16.0f;

	return angle;
}

BNO055_QuaternionFloat_t BNO055_ReadQuaternion(void)
{
    BNO055_QuaternionFloat_t q = {0, 0, 0, 0};
    uint8_t buffer[8];

    // Đọc 8 byte quaternion từ BNO055
    if (BNO055_IT_Read(P_BNO055, BNO_QUATERNION, buffer, 8) == HAL_OK)
    {
        q.W = (int16_t)((buffer[1] << 8) | buffer[0]) / (float)(1 << 14);
        q.X = (int16_t)((buffer[3] << 8) | buffer[2]) / (float)(1 << 14);
        q.Y = (int16_t)((buffer[5] << 8) | buffer[4]) / (float)(1 << 14);
        q.Z = (int16_t)((buffer[7] << 8) | buffer[6]) / (float)(1 << 14);
    }

    return q;
}

extern UART_HandleTypeDef huart1;
extern CAN_HandleTypeDef hcan1;

HAL_StatusTypeDef CAN_SendTopicData(uint16_t topic_id, uint8_t *data, uint8_t len);
void BNO055_PrintEulerRaw(void)
{
    BNO055_EulerRaw_t raw = BNO055_ReadEulerRaw();

    // Đổi sang độ: raw = int16_t, đơn vị là 1/16 độ
    float rawYaw   = raw.Yaw   / 16.0f;
    float rawPitch = raw.Pitch / 16.0f;
    float rawRoll  = raw.Roll  / 16.0f;

    char msg[128];
    sprintf(msg,
        "RAW Angle: Roll=%.2f°, Pitch=%.2f°, Yaw=%.2f° (raw hex: R=0x%04X, P=0x%04X, Y=0x%04X)\r\n",
        rawRoll, rawPitch, rawYaw,
        (uint16_t)raw.Roll, (uint16_t)raw.Pitch, (uint16_t)raw.Yaw);

    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
}
float BNO055_GetAdaptiveYaw(void)
{
    static float last_yaw = 0;
    static float filtered_yaw = 0;
    static float bias_correction = 0;

    float raw_yaw = BNO055_ReadEulerFloat().Yaw;
    float delta = raw_yaw - last_yaw;

    // --- 1️⃣ Giữ góc liên tục (unwrap 360°)
    if (delta > 180) delta -= 360;
    if (delta < -180) delta += 360;

    // --- 2️⃣ Nếu góc thay đổi nhỏ (<0.3°), tăng trọng số để phản ứng nhanh hơn
    float alpha;
    if (fabs(delta) < 0.5f)
        alpha = 0.5f;  // phản ứng nhanh hơn khi thay đổi nhỏ
    else
        alpha = 0.1f;  // lọc mượt khi quay nhanh

    // --- 3️⃣ Lọc trơn thích ứng
    filtered_yaw = filtered_yaw + alpha * delta;

    // --- 4️⃣ Bù bias drift nhẹ (tự hiệu chỉnh)
    if (fabs(delta) < 0.1f)
        bias_correction *= 0.99f;  // từ từ triệt tiêu drift
    else
        bias_correction += delta * 0.001f;

    filtered_yaw -= bias_correction;

    last_yaw = raw_yaw;
    return filtered_yaw;
}
void BNO055_SendEulerCAN(void)
{
//	static int16_t last_yaw = 0;
//	int16_t delta=0;
    BNO055_EulerFloat_t e = BNO055_ReadEulerCorrected();
    int16_t roll  = (int16_t)(e.Roll  * 100);
    int16_t pitch = (int16_t)(e.Pitch * 100);
    int16_t yaw   = (int16_t)(e.Yaw   * 100);
//    delta=yaw -last_yaw;
//    // Lọc nhiễu nhỏ: chỉ cập nhật nếu delta đủ lớn
//       if (abs(delta) < 1)   // 5 = 0.05° (vì *100)
//           yaw = last_yaw;   // giữ nguyên nếu thay đổi quá nhỏ
//       else
//           last_yaw = yaw;   // cập nhật góc mới
    uint8_t data[8] = {
        (uint8_t)((roll  >> 8) & 0xFF),  (uint8_t)(roll  & 0xFF),
        (uint8_t)((pitch >> 8) & 0xFF),  (uint8_t)(pitch & 0xFF),
        (uint8_t)((yaw   >> 8) & 0xFF),  (uint8_t)(yaw   & 0xFF),
        0x00, 0x00
    };
    CAN_SendTopicData(TOPIC_ID_IMU_EULER, data, 8);
}
void BNO055_SendYaw_quaternion(void)
{
    static float prev_yaw_deg = 0.0f;
    uint8_t buf[8] = {0};

    // 1. Đọc Euler gốc để giữ roll + pitch (như cũ)
    BNO055_EulerFloat_t e = BNO055_ReadEulerFloat();   // hoặc BNO055_ReadEulerCorrected() nếu bạn còn dùng

    // 2. Tính yaw từ quaternion (chính xác tuyệt đối, không lệch chậm)
    uint8_t qbuf[8];
    if (BNO055_IT_Read(P_BNO055, BNO_QUATERNION, qbuf, 8) == HAL_OK)
    {
        int16_t qw = (int16_t)(qbuf[1] << 8 | qbuf[0]);
        int16_t qx = (int16_t)(qbuf[3] << 8 | qbuf[2]);
        int16_t qy = (int16_t)(qbuf[5] << 8 | qbuf[4]);
        int16_t qz = (int16_t)(qbuf[7] << 8 | qbuf[6]);

        float w = qw / 16384.0f;
        float x = qx / 16384.0f;
        float y = qy / 16384.0f;
        float z = qz / 16384.0f;

        float yaw_rad = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
        float yaw_deg = yaw_rad * 180.0f / M_PI;

        // Jump detection
        float delta = fabsf(yaw_deg - prev_yaw_deg);
        if (delta > 180.0f) delta = 360.0f - delta;
        if (delta > 25.0f) goto send_old_yaw;   // nếu nhảy → dùng Euler cũ để an toàn
        prev_yaw_deg = yaw_deg;

        e.Yaw = yaw_deg;   // thay yaw Euler bằng yaw từ quaternion
    }

send_old_yaw:
    // 3. Gửi đúng format cũ: roll (0-1), pitch (2-3), yaw (4-5)
    int16_t roll  = (int16_t)(e.Roll  * 100.0f);
    int16_t pitch = (int16_t)(e.Pitch * 100.0f);
    int16_t yaw   = (int16_t)(e.Yaw   * 100.0f);   // yaw giờ là từ quaternion

    buf[0] = roll  & 0xFF;
    buf[1] = (roll  >> 8) & 0xFF;
    buf[2] = pitch & 0xFF;
    buf[3] = (pitch >> 8) & 0xFF;
    buf[4] = yaw   & 0xFF;
    buf[5] = (yaw   >> 8) & 0xFF;
    buf[6] = 0;
    buf[7] = 0;

    CAN_SendTopicData(TOPIC_ID_IMU_EULER, buf, 8);   // hoặc 0x012
}
	void BNO055_SendQuaternionCAN(void)
	{
		BNO055_QuaternionFloat_t q = BNO055_ReadQuaternion();

		// Chuyển float -> int16 với scale 10000
		int16_t qw = (int16_t)(q.W * 10000);
		int16_t qx = (int16_t)(q.X * 10000);
		int16_t qy = (int16_t)(q.Y * 10000);
		int16_t qz = (int16_t)(q.Z * 10000);

		// Gói dữ liệu 8 byte
		uint8_t data[8] = {
			(uint8_t)((qw >> 8) & 0xFF),  (uint8_t)(qw & 0xFF),
			(uint8_t)((qx >> 8) & 0xFF),  (uint8_t)(qx & 0xFF),
			(uint8_t)((qy >> 8) & 0xFF),  (uint8_t)(qy & 0xFF),
			(uint8_t)((qz >> 8) & 0xFF),  (uint8_t)(qz & 0xFF)
		};

		// Gửi lên CAN
		CAN_SendTopicData(TOPIC_ID_IMU_QUATERNION, data, 8);
	}



	void BNO055_SendGyroCAN(void)
	{
	    BNO055_Sensors_t sensorData;
	    ReadData(&sensorData, SENSOR_GYRO);

	    // Scale đúng chuẩn BNO055: LSB = 1/16 °/s
	    int16_t gyro_x = (int16_t)(sensorData.Gyro.X * 16.0f);
	    int16_t gyro_y = (int16_t)(sensorData.Gyro.Y * 16.0f);
	    int16_t gyro_z = (int16_t)(sensorData.Gyro.Z * 16.0f);

	    // Đóng gói 8 byte: Big Endian
	    uint8_t data[8] = {
	        (uint8_t)((gyro_x >> 8) & 0xFF), (uint8_t)(gyro_x & 0xFF),
	        (uint8_t)((gyro_y >> 8) & 0xFF), (uint8_t)(gyro_y & 0xFF),
	        (uint8_t)((gyro_z >> 8) & 0xFF), (uint8_t)(gyro_z & 0xFF),
	        0x00, 0x00 // reserved để mở rộng trong tương lai
	    };

	    CAN_SendTopicData(TOPIC_ID_IMU_Gyro, data, 8);

	    // Debug UART
	    char msg[128];
	    sprintf(msg, "Gyro: X=%.2f°/s, Y=%.2f°/s, Z=%.2f°/s\r\n",
	            sensorData.Gyro.X, sensorData.Gyro.Y, sensorData.Gyro.Z);
	    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
	}

void BNO055_PrintEulerDebug(void)
{
    BNO055_Sensors_t sensorData;
    ReadData(&sensorData, SENSOR_EULER);

    float roll  = sensorData.Euler.Z;
    float pitch = sensorData.Euler.Y;
    float yaw   = sensorData.Euler.X;

//    if (yaw > 180.0f)
//        yaw -= 360.0f;
//    else if (yaw < -180.0f)
//        yaw += 360.0f;

    char msg[128];
    sprintf(msg, "DEBUG: Roll=%.2f°, Pitch=%.2f°, Yaw=%.2f°\r\n", roll, pitch, yaw);
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
}


static BNO055_EulerFloat_t imu_offset;
static BNO055_EulerFloat_t imu_prev_angle; // 🔹 lưu Euler trước reset
static uint8_t imu_offset_valid = 0;
volatile uint8_t imu_data_valid = 1;


void SaveIMUOffsetBeforeReset(void)
{
    if (!imu_data_valid) {
        printf("⚠️ Skip saving offset: IMU data not valid\r\n");
        return;
    }

    imu_prev_angle = BNO055_ReadEulerFloat(); // lưu lại góc hiện tại
    imu_offset_valid = 0;                     // offset chưa tính lại
    printf("💾 Saved IMU angle before reset: Y=%.2f P=%.2f R=%.2f\r\n",
           imu_prev_angle.Yaw, imu_prev_angle.Pitch, imu_prev_angle.Roll);
}

/**
  * @brief Sau reset: tính offset để duy trì góc cũ
  */
void ApplyIMUOffsetAfterReset(void)
{
    if (!imu_data_valid) return;

    BNO055_EulerFloat_t new_val = BNO055_ReadEulerFloat();

    imu_offset.Yaw   = imu_prev_angle.Yaw   - new_val.Yaw;
    imu_offset.Pitch = imu_prev_angle.Pitch - new_val.Pitch;
    imu_offset.Roll  = imu_prev_angle.Roll  - new_val.Roll;

    imu_offset_valid = 1;
    imu_data_valid   = 1;

    printf("✅ Applied IMU offset: Y=%.2f P=%.2f R=%.2f\r\n",
           imu_offset.Yaw, imu_offset.Pitch, imu_offset.Roll);
}

/**
  * @brief Đọc Euler đã bù offset
  */
BNO055_EulerFloat_t BNO055_ReadEulerCorrected(void)
{
    BNO055_EulerFloat_t angle = BNO055_ReadEulerFloat();

    if (imu_offset_valid) {
        angle.Yaw   += imu_offset.Yaw;

        angle.Pitch += imu_offset.Pitch;
        angle.Roll  += imu_offset.Roll;

//            if (BNO055_I2C_Error || bno055_need_reset) {
//                imu_data_valid = 0;
//                printf("⚠️ IMU data invalid, skipping update\r\n");
//            }
    }



    return angle;
}
static bool Flash_Calib_Valid(void)
{
    uint32_t *ptr = (uint32_t *)FLASH_CALIB_ADDR;
    return (*ptr != 0xFFFFFFFF);
}

static void Save_Calibration_To_Flash(const BNO055_Offsets_t *calib)
{
    HAL_FLASH_Unlock();

    // Xóa sector chứa calibration
    FLASH_Erase_Sector(FLASH_SECTOR_11, VOLTAGE_RANGE_3);

    // Ghi từng word (32 bit)
    const uint32_t *src = (const uint32_t *)calib;
    for (uint32_t i = 0; i < sizeof(BNO055_Offsets_t) / 4; i++) {
        HAL_FLASH_Program(TYPEPROGRAM_WORD, FLASH_CALIB_ADDR + i * 4, src[i]);
    }

    HAL_FLASH_Lock();
}

static void Load_Calibration_From_Flash(BNO055_Offsets_t *calib)
{
    memcpy(calib, (void *)FLASH_CALIB_ADDR, sizeof(BNO055_Offsets_t));
}
