#include "param_storage.h"
#include "stmflash.h"
#include "icm42688_hal.h"
#include "ist8310.h"
#include "usbd_cdc_if.h"
#include "FreeRTOS.h"
#include "task.h"

#define FLASH_WRITE_WORDS(data_size) ((data_size) / 4 + (((data_size) % 4) ? 1 : 0))

// 外部变量声明
extern float gyro_offset[3];
extern float acc_offset[3];
extern float mag_offset[3];

// 标志位，可通过配置或其它方式设置
uint8_t need_calibration = 0;

/**
 * @brief 计算校验和
 */
static uint32_t calculate_checksum(const imu_calib_data_t *data) {
    const uint8_t *bytes = (const uint8_t *)data;
    uint32_t sum = 0;
    
    // 计算除校验和字段外的所有字节和
    for (size_t i = 0; i < offsetof(imu_calib_data_t, checksum); i++) {
        sum += bytes[i];
    }
    
    return sum;
}

/**
 * @brief 验证校准数据是否有效
 */
static bool is_calib_data_valid(const imu_calib_data_t *data) {
    // 检查魔数
    if (data->magic != CALIB_MAGIC_NUMBER) {
        return false;
    }
    
    // 检查校验和
    uint32_t calc_checksum = calculate_checksum(data);
    if (data->checksum != calc_checksum) {
        return false;
    }
    
    return true;
}

/**
 * @brief 保存校准数据到Flash
 */
void imu_calib_save_to_flash(void) {
    imu_calib_data_t calib_data;
    
    // 初始化整个结构体为0，确保未使用部分为确定值
    memset(&calib_data, 0, sizeof(imu_calib_data_t));
    
    // 设置魔数
    calib_data.magic = CALIB_MAGIC_NUMBER;
    
    // 复制校准数据
    for (int i = 0; i < 3; i++) {
        calib_data.gyro_offset[i] = gyro_offset[i];
        calib_data.acc_offset[i] = acc_offset[i];
        calib_data.mag_offset[i] = mag_offset[i];
    }
    
    // 计算校验和
    calib_data.checksum = calculate_checksum(&calib_data);
    
    usb_printf("Saving to flash...\r\n");
    usb_printf("Data size: %lu bytes, Words: %lu\r\n", 
               sizeof(calib_data), sizeof(calib_data) / 4);
    
    // 关键：计算实际需要写入的32位字数，确保是8的倍数（因为32字节=8个字）
    uint32_t data_size = sizeof(imu_calib_data_t);
    uint32_t write_words = FLASH_WRITE_WORDS(data_size);
    
    usb_printf("Will write %lu words (aligned)\r\n", write_words);
    
    // 保存到Flash
    stmflash_write(CALIB_DATA_ADDR, (uint32_t *)&calib_data, write_words);
    
    usb_printf("Calibration data saved to flash.\r\n");
    
    // 验证保存的数据
    if (imu_calib_load_from_flash()) {
        usb_printf("Calibration data verified successfully.\r\n");
    } else {
        usb_printf("Warning: Saved calibration data verification failed.\r\n");
    }
}

/**
 * @brief 从Flash加载校准数据
 * @return true: 加载成功，false: 加载失败
 */
bool imu_calib_load_from_flash(void) {
    imu_calib_data_t calib_data;
    uint32_t data_size = sizeof(imu_calib_data_t);
    uint32_t read_words = FLASH_WRITE_WORDS(data_size);
    
    // 从Flash读取数据
    stmflash_read(CALIB_DATA_ADDR, (uint32_t *)&calib_data, read_words);
    
    // 验证数据
    if (!is_calib_data_valid(&calib_data)) {
        usb_printf("Invalid calibration data in flash.\r\n");
        return false;
    }
    
    // 复制到全局变量
    for (int i = 0; i < 3; i++) {
        gyro_offset[i] = calib_data.gyro_offset[i];
        acc_offset[i] = calib_data.acc_offset[i];
        mag_offset[i] = calib_data.mag_offset[i];
    }
    
    usb_printf("Calibration data loaded from flash.\r\n");
    
    // 打印加载的校准值
    usb_printf("Gyro offset: %.6f, %.6f, %.6f\r\n", 
               gyro_offset[0], gyro_offset[1], gyro_offset[2]);
    usb_printf("Acc offset: %.6f, %.6f, %.6f\r\n", 
               acc_offset[0], acc_offset[1], acc_offset[2]);
    usb_printf("Mag offset: %.6f, %.6f, %.6f\r\n", 
               mag_offset[0], mag_offset[1], mag_offset[2]);
    
    return true;
}

/**
 * @brief 判断是否需要校准
 */
bool imu_calib_need_calibration(void) {
    // 如果标志位为1，需要校准
    if (need_calibration) {
        return true;
    }
    
    // 尝试加载Flash数据，如果失败也需要校准
    return !imu_calib_load_from_flash();
}

/**
 * @brief 执行校准流程
 */
void imu_calib_perform_calibration(void) {
    usb_printf("Starting IMU calibration...\r\n");
    
    // 执行ICM42688校准
    usb_printf("Calibrating ICM42688 (gyro & acc)...\r\n");
    icm42688_get_offset();
    
    // 执行IST8310校准
    usb_printf("Calibrating IST8310 (mag)...\r\n");
    ist8310_get_offset();
    
    usb_printf("Calibration completed.\r\n");
    
    // 打印校准结果
    usb_printf("Gyro calibration results: %.6f, %.6f, %.6f\r\n", 
               gyro_offset[0], gyro_offset[1], gyro_offset[2]);
    usb_printf("Acc calibration results: %.6f, %.6f, %.6f\r\n", 
               acc_offset[0], acc_offset[1], acc_offset[2]);
    usb_printf("Mag calibration results: %.6f, %.6f, %.6f\r\n", 
               mag_offset[0], mag_offset[1], mag_offset[2]);
    
    // 保存到Flash
    imu_calib_save_to_flash();
    
    // 清除校准标志
    need_calibration = 0;
}

/**
 * @brief       使能STM32H7的L1-Cache, 同时开启D cache的强制透写
 * @param       无
 * @retval      无
 */
void sys_cache_enable(void)
{
    SCB_EnableICache();     /* 使能I-Cache,函数在core_cm7.h里面定义 */
    SCB_EnableDCache();     /* 使能D-Cache,函数在core_cm7.h里面定义 */
    SCB->CACR |= 1 << 2;    /* 强制D-Cache透写,如不开启透写,实际使用中可能遇到各种问题 */
}

/**
 * @brief 初始化校准系统
 */
void imu_calib_init(void) {
    // 检查是否需要校准
    if (imu_calib_need_calibration()) {
        usb_printf("Calibration needed. Please place the device on a flat surface.\r\n");
        usb_printf("Waiting 5 seconds before starting calibration...\r\n");
        
		sys_cache_enable();			/* 打开L1-Cache */
		
        vTaskDelay(5000);
        
        // 执行校准
        imu_calib_perform_calibration();
    } else {
        usb_printf("Using saved calibration data.\r\n");
    }
}

