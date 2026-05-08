#include "ist8310.h"
#include <string.h>
#include "i2c.h"
#include "usbd_cdc_if.h"
#include "FreeRTOS.h"
#include "task.h"

static ist8310_data_t	ist8310_data;
float mag_offset[3] = {0.0f, 0.0f, 0.0f}; // 硬铁校准：零偏
float mag_scale[3] = {1.0f, 1.0f, 1.0f};  // 软铁校准：比例

void IST8310_INIT(void) {
	
    memset(&ist8310_data, 0, sizeof(ist8310_data_t));

    ist8310_data.meg_error = IST8310_NO_ERROR;
    ist8310_data.meg_error |= VerifyMegId(&ist8310_data.chip_id);
	while(ist8310_data.meg_error != IST8310_NO_ERROR){
		usb_printf("Ist8310 faid to init !\r\n");
	}

    // 基础配置
    // 不使能中断，直接读取
    WriteSingleDataFromIST8310(IST8310_CNTL2_ADDR, IST8310_STAT2_NONE_ALL);
    // 平均采样四次
    WriteSingleDataFromIST8310(IST8310_AVGCNTL_ADDR, IST8310_AVGCNTL_FOURTH);
    // 200Hz的输出频率
    WriteSingleDataFromIST8310(IST8310_CNTL1_ADDR, IST8310_CNTL1_CONTINUE);
	
	// 校准
//	ist8310_get_offset();
}

uint8_t ReadSingleDataFromIST8310(uint8_t addr) {
    uint8_t data;
    HAL_I2C_Mem_Read(&hi2c2, (IST8310_I2C_ADDR << 1), addr, I2C_MEMADD_SIZE_8BIT, &data, 1, 10);
    return data;
}

void WriteSingleDataFromIST8310(uint8_t addr, uint8_t data) {
    HAL_I2C_Mem_Write(&hi2c2, (IST8310_I2C_ADDR << 1), addr, I2C_MEMADD_SIZE_8BIT, &data, 1, 10);
}

void ReadMultiDataFromIST8310(uint8_t addr, uint8_t* data, uint8_t len) {
    HAL_I2C_Mem_Read(&hi2c2, (IST8310_I2C_ADDR << 1), addr, I2C_MEMADD_SIZE_8BIT, data, len, 10);
}

void WriteMultiDataFromIST8310(uint8_t addr, uint8_t* data, uint8_t len) {
    HAL_I2C_Mem_Write(&hi2c2, (IST8310_I2C_ADDR << 1), addr, I2C_MEMADD_SIZE_8BIT, data, len, 10);
}

void ReadIST8310Data(void) {
    uint8_t buf[6];
    int16_t temp_ist8310_data = 0;
    ReadMultiDataFromIST8310(IST8310_DATA_XL_ADDR, buf, 6);
    temp_ist8310_data = (int16_t)((buf[1] << 8) | buf[0]);
    ist8310_data.meg_data.x = MAG_SEN * temp_ist8310_data;
    temp_ist8310_data = (int16_t)((buf[3] << 8) | buf[2]);
    ist8310_data.meg_data.y = MAG_SEN * temp_ist8310_data;
    temp_ist8310_data = (int16_t)((buf[5] << 8) | buf[4]);
    ist8310_data.meg_data.z = MAG_SEN * temp_ist8310_data;
}

ist8310_error_e VerifyMegId(uint8_t* id) {
    *id = ReadSingleDataFromIST8310(IST8310_CHIP_ID_ADDR);
    if (*id != IST8310_CHIP_ID_VAL) {
        return MEG_ID_ERROR;
    } else {
        return IST8310_NO_ERROR;
    }
}

void ist8310_get_offset(void) {
    float min_x = 1000.0f, max_x = -1000.0f;
    float min_y = 1000.0f, max_y = -1000.0f;
    float min_z = 1000.0f, max_z = -1000.0f;
    float mx_raw, my_raw, mz_raw;
    
    usb_printf("Start Mag Calibration in 3s... Rotate the drone!\r\n");
    vTaskDelay(3000);

    // 采集 1000 个点，约 10-20 秒
    // 在这段时间内，你需要把飞机在空中 360度 任意翻滚、旋转，覆盖所有角度
    for(int i=0; i<1000; i++) {
        ReadIST8310Data();
        mx_raw = ist8310_data.meg_data.x; // 使用原始物理值
        my_raw = ist8310_data.meg_data.y;
        mz_raw = ist8310_data.meg_data.z;

        if(mx_raw < min_x) min_x = mx_raw;
        if(mx_raw > max_x) max_x = mx_raw;
        if(my_raw < min_y) min_y = my_raw;
        if(my_raw > max_y) max_y = my_raw;
        if(mz_raw < min_z) min_z = mz_raw;
        if(mz_raw > max_z) max_z = mz_raw;
        
        vTaskDelay(20); // 50Hz 采样
    }

    // 计算中值作为零偏
    mag_offset[0] = (min_x + max_x) / 2.0f;
    mag_offset[1] = (min_y + max_y) / 2.0f;
    mag_offset[2] = (min_z + max_z) / 2.0f;
}

void ist8310_get_calibrated_data(float *mx, float *my, float *mz) {
    // 1. 读取原始数据
    ReadIST8310Data(); 
    
    // 2. 获取物理值 (uT)
    float raw_x = ist8310_data.meg_data.x;
    float raw_y = ist8310_data.meg_data.y;
    float raw_z = ist8310_data.meg_data.z;

    // 3. 应用校准 (先减零偏，再乘比例)
    // 注意：这里是对物理坐标轴的校准
    float calib_x = (raw_x - mag_offset[0]) * mag_scale[0];
    float calib_y = (raw_y - mag_offset[1]) * mag_scale[1];
    float calib_z = (raw_z - mag_offset[2]) * mag_scale[2];

    *mx = calib_x;
    *my = -calib_y;
    *mz = -calib_z;
}

