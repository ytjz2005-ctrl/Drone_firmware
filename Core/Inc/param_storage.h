#ifndef _PARAM_STORAGE_H_
#define _PARAM_STORAGE_H_

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

extern uint8_t need_calibration;

// 校准数据结构体（确保结构体大小为32字节对齐）
typedef struct __attribute__((packed, aligned(4))) {
    uint32_t magic;                 // 魔数，用于验证数据有效性
    float gyro_offset[3];           // 陀螺仪零偏
    float acc_offset[3];            // 加速度计零偏
    float mag_offset[3];            // 磁力计零偏
    uint32_t checksum;              // 校验和
} imu_calib_data_t;

// 魔数定义
#define CALIB_MAGIC_NUMBER 0x4D554943  // "MUIC"的十六进制表示
#define CALIB_DATA_ADDR    0x08180000  // Flash存储地址

// 函数声明
void imu_calib_init(void);
void imu_calib_save_to_flash(void);
bool imu_calib_load_from_flash(void);
void imu_calib_perform_calibration(void);
bool imu_calib_need_calibration(void);

#endif

