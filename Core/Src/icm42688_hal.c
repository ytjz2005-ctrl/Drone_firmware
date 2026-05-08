/**
 * @file      icm42688_hal.c
 * @brief     ICM42688传感器硬件抽象层实现
 * @author    J.Yutao
 * @version   1.0.0
 * @date      2026-02-08
 * @note      ICM42688传感器硬件抽象层实现
 */

#include "icm42688_hal.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "usbd_cdc_if.h"
#include "ahrs_hal.h"

// CS引脚控制
#define ICM2_CS_PIN      GPIO_PIN_11
#define ICM2_CS_PORT     GPIOE

// 全局变量
icm42688_axis_data_t icm42688_gyro;     /**< 三轴陀螺仪数据 */
icm42688_axis_data_t icm42688_acc;      /**< 三轴加速度计数据 */
icm42688_axis_data_t icm42688_gyro_lpf; /**< 滤波后的三轴陀螺仪数据 */
icm42688_axis_data_t icm42688_acc_lpf; 	/**< 滤波后的三轴加速度计数据 */
float icm42688_transition_factor[2];    /**< 转换系数 */
float gyro_offset[3];					/**< 陀螺仪零偏误差 */
float acc_offset[3];					/**< 加速度计零偏误差 */
static pt1_filter_t gyro_lpf[3];        /**< X, Y, Z 三轴的滤波器状态 */
static pt1_filter_t acc_lpf[3];

extern SPI_HandleTypeDef hspi1;
extern SPI_HandleTypeDef hspi4;

// 传感器配置
static icm42688_config_t *p_config = NULL;

// 硬件接口
static icm42688_comm_t *p_comm = NULL;
static icm42688_system_t *p_system = NULL;

// -------------------------------------------------------------
// PT1 滤波器算法
// -------------------------------------------------------------
void pt1_filter_init(pt1_filter_t *filter, float sample_rate, float cutoff_hz) {
    float rc = 1.0f / (2.0f * AHRS_PI * cutoff_hz);
    float dt = 1.0f / sample_rate;
    
    filter->alpha = dt / (dt + rc);
    filter->state = 0.0f;
    filter->cutoff_hz = cutoff_hz;
}

float pt1_filter_apply(pt1_filter_t *filter, float input) {
    // 滤波公式: out = prev + alpha * (in - prev)
    filter->state = filter->state + filter->alpha * (input - filter->state);
    return filter->state;
}

void icm42688_lpf_init(float sample_rate, float gyro_cutoff, float acc_cutoff) {
    pt1_filter_init(&gyro_lpf[0], sample_rate, gyro_cutoff); // X
    pt1_filter_init(&gyro_lpf[1], sample_rate, gyro_cutoff); // Y
    pt1_filter_init(&gyro_lpf[2], sample_rate, gyro_cutoff); // Z
	
    pt1_filter_init(&acc_lpf[0], sample_rate, acc_cutoff); // X
    pt1_filter_init(&acc_lpf[1], sample_rate, acc_cutoff); // Y
    pt1_filter_init(&acc_lpf[2], sample_rate, acc_cutoff); // Z
}

void hal_delay_ms(uint16_t ms) {
    vTaskDelay(ms);
}
/* IMU2---------------------------------------------------------- */
static void icm2_cs_low(void) {
    HAL_GPIO_WritePin(ICM2_CS_PORT, ICM2_CS_PIN, GPIO_PIN_RESET);
}

static void icm2_cs_high(void) {
    HAL_GPIO_WritePin(ICM2_CS_PORT, ICM2_CS_PIN, GPIO_PIN_SET);
}

void spi2_init(void) {
    // CubeMX已初始化SPI，这里只需确保CS引脚正确配置
    __HAL_SPI_ENABLE(&hspi4);
}

uint8_t spi2_read_reg(uint8_t reg) {
    uint8_t tx_data[2], rx_data[2];
    tx_data[0] = reg | 0x80; // 读命令，bit7=1
    tx_data[1] = 0x00;
    
    icm2_cs_low();
    HAL_SPI_TransmitReceive(&hspi4, tx_data, rx_data, 2, HAL_MAX_DELAY);
    icm2_cs_high();
    
    return rx_data[1];
}

void spi2_write_reg(uint8_t reg, uint8_t value) {
    uint8_t tx_data[2];
    tx_data[0] = reg & 0x7F; // 写命令，bit7=0
    tx_data[1] = value;
    
    icm2_cs_low();
    HAL_SPI_Transmit(&hspi4, tx_data, 2, HAL_MAX_DELAY);
    icm2_cs_high();
}

void spi2_read_regs(uint8_t reg, uint8_t *data, uint8_t len) {
    uint8_t tx_buffer = reg | 0x80;
    
    icm2_cs_low();
    HAL_SPI_Transmit(&hspi4, &tx_buffer, 1, HAL_MAX_DELAY);
    HAL_SPI_Receive(&hspi4, data, len, HAL_MAX_DELAY);
    icm2_cs_high();
}

// ICM42688通信接口
icm42688_comm_t icm2_comm = {
    .init = spi2_init,
    .read_reg = spi2_read_reg,
    .write_reg = spi2_write_reg,
    .read_regs = spi2_read_regs
};

// ICM42688系统接口
icm42688_system_t icm2_system = {
    .delay_ms = hal_delay_ms
};

// ICM42688配置
icm42688_config_t icm2_config = {
    .interface_type = ICM42688_INTERFACE_SPI,
    .acc_sample = ICM42688_ACC_SAMPLE_SGN_8G,
    .gyro_sample = ICM42688_GYRO_SAMPLE_SGN_500DPS,
    .sample_rate = ICM42688_SAMPLE_RATE_500
};
/* ----------------------------------------------------------IMU2 */

/**
 * @brief      初始化ICM42688 HAL层
 * @param      comm    通信接口
 * @param      system  系统接口
 * @param      config  ICM42688配置
 */
void icm42688_hal_init(icm42688_comm_t *comm, icm42688_system_t *system, icm42688_config_t *config) {
    p_comm = comm;
    p_system = system;
    p_config = config;
}

/**
 * @brief      根据加速度量程设置转换系数
 * @param      range  加速度量程
 */
static void set_acc_transition_factor(icm42688_acc_sample_t range) {
    switch(range) {
        case ICM42688_ACC_SAMPLE_SGN_2G:
            icm42688_transition_factor[0] = 2.0f / 32768.0f;
            break;
        case ICM42688_ACC_SAMPLE_SGN_4G:
            icm42688_transition_factor[0] = 4.0f / 32768.0f;
            break;
        case ICM42688_ACC_SAMPLE_SGN_8G:
            icm42688_transition_factor[0] = 8.0f / 32768.0f;
            break;
        case ICM42688_ACC_SAMPLE_SGN_16G:
            icm42688_transition_factor[0] = 16.0f / 32768.0f;
            break;
        default:
            icm42688_transition_factor[0] = 8.0f / 32768.0f;
            break;
    }
}

/**
 * @brief      根据陀螺仪量程设置转换系数
 * @param      range  陀螺仪量程
 */
static void set_gyro_transition_factor(icm42688_gyro_sample_t range) {
    switch(range) {
        case ICM42688_GYRO_SAMPLE_SGN_15_125DPS:
            icm42688_transition_factor[1] = 15.125f / 32768.0f;
            break;
        case ICM42688_GYRO_SAMPLE_SGN_31_25DPS:
            icm42688_transition_factor[1] = 31.25f / 32768.0f;
            break;
        case ICM42688_GYRO_SAMPLE_SGN_62_5DPS:
            icm42688_transition_factor[1] = 62.5f / 32768.0f;
            break;
        case ICM42688_GYRO_SAMPLE_SGN_125DPS:
            icm42688_transition_factor[1] = 125.0f / 32768.0f;
            break;
        case ICM42688_GYRO_SAMPLE_SGN_250DPS:
            icm42688_transition_factor[1] = 250.0f / 32768.0f;
            break;
        case ICM42688_GYRO_SAMPLE_SGN_500DPS:
            icm42688_transition_factor[1] = 500.0f / 32768.0f;
            break;
        case ICM42688_GYRO_SAMPLE_SGN_1000DPS:
            icm42688_transition_factor[1] = 1000.0f / 32768.0f;
            break;
        case ICM42688_GYRO_SAMPLE_SGN_2000DPS:
            icm42688_transition_factor[1] = 2000.0f / 32768.0f;
            break;
        default:
            icm42688_transition_factor[1] = 2000.0f / 32768.0f;
            break;
    }
}

/**
 * @brief      配置采样速率
 * @param      rate  采样速率
 */
static void set_sample_rate(icm42688_sample_rate_t rate) {
    uint8_t odr_conf = 0x00;
    
    switch(rate) {
        case ICM42688_SAMPLE_RATE_8000:
            odr_conf = 0x03;
            break;
        case ICM42688_SAMPLE_RATE_4000:
            odr_conf = 0x04;
            break;
        case ICM42688_SAMPLE_RATE_2000:
            odr_conf = 0x05;
            break;
        case ICM42688_SAMPLE_RATE_1000:
            odr_conf = 0x06;
            break;
        case ICM42688_SAMPLE_RATE_500:
            odr_conf = 0x0F;
            break;
        case ICM42688_SAMPLE_RATE_200:
            odr_conf = 0x07;
            break;
        case ICM42688_SAMPLE_RATE_100:
            odr_conf = 0x08;
            break;
        case ICM42688_SAMPLE_RATE_50:
            odr_conf = 0x09;
            break;
        case ICM42688_SAMPLE_RATE_25:
            odr_conf = 0x0A;
            break;
        case ICM42688_SAMPLE_RATE_12_5:
            odr_conf = 0x0B;
            break;
        default:
            odr_conf = 0x06; // 默认1000Hz
            break;
    }
    
    // 设置采样率
    p_comm->write_reg(ICM42688_ACCEL_CONFIG0, odr_conf | (p_config->acc_sample << 5));
    p_comm->write_reg(ICM42688_GYRO_CONFIG0, odr_conf | (p_config->gyro_sample << 5));
}

/**
 * @brief      初始化ICM42688
 * @return     初始化结果，0表示成功，非0表示失败
 */
uint8_t icm42688_init(void) {
    uint8_t id = 0;
    
    // 检查接口是否初始化
    if(p_comm == NULL || p_system == NULL || p_config == NULL) {
        return 1;
    }
    
    // 初始化通信接口
    p_comm->init();
    
    // 延时等待传感器上电稳定
    p_system->delay_ms(20);
    
    // 读取设备ID
    id = p_comm->read_reg(ICM42688_WHO_AM_I);
    if(id != ICM42688_ID) {
        return 2;  // ID不匹配
    }
    
    // 复位并等待
    p_comm->write_reg(ICM42688_DEVICE_CONFIG, 0x01);  // 软复位
    p_system->delay_ms(50);
    
    // 唤醒传感器
    p_comm->write_reg(ICM42688_PWR_MGMT0, 0x0F);  // 使能加速度计和陀螺仪
    p_system->delay_ms(1);
    
    // 设置量程和转换系数
    set_acc_transition_factor(p_config->acc_sample);
    set_gyro_transition_factor(p_config->gyro_sample);
    
    // 设置采样速率
    set_sample_rate(p_config->sample_rate);
    
    // 设置低通滤波器
    p_comm->write_reg(ICM42688_GYRO_CONFIG1, 0x02);   // 低通滤波器带宽配置
    p_comm->write_reg(ICM42688_ACCEL_CONFIG1, 0x02);
    
    // 等待传感器稳定
    p_system->delay_ms(10);
    
    return 0;  // 初始化成功
}

/**
 * @brief      初始化IMU2
 */
void icm2_init(void) {
	icm42688_hal_init(&icm2_comm, &icm2_system, &icm2_config);
	while(icm42688_init() != 0){
		usb_printf("ICM2 faild to init, it's okay to try again.\r\n");
	}
	icm42688_lpf_init(500.0f, 90.0f, 90.0f);// 截止频率: 90Hz
	// 校准
//	icm42688_get_offset();
}

/**
 * @brief      获取加速度计数据
 */
void icm42688_get_acc(void) {
    uint8_t buffer[6];
    
    // 检查接口是否初始化
    if(p_comm == NULL) {
        return;
    }
    
    // 读取加速度数据
    p_comm->read_regs(ICM42688_ACCEL_DATA_X1, buffer, 6);
    
    // 合成16位有符号数
    icm42688_acc.x = (int16_t)((buffer[2] << 8) | buffer[3]) - acc_offset[0];
    icm42688_acc.y = (int16_t)((buffer[0] << 8) | buffer[1]) - acc_offset[1];// Roll 180°
    icm42688_acc.z = -(int16_t)((buffer[4] << 8) | buffer[5]) - acc_offset[2];// Roll 180°
	
    // 低通滤波
    // 滤波器状态会自动保存，只需传入新数据
    icm42688_acc_lpf.x = pt1_filter_apply(&acc_lpf[0], (float)icm42688_acc.x);
    icm42688_acc_lpf.y = pt1_filter_apply(&acc_lpf[1], (float)icm42688_acc.y);
    icm42688_acc_lpf.z = pt1_filter_apply(&acc_lpf[2], (float)icm42688_acc.z);
}

/**
 * @brief      获取陀螺仪数据
 */
void icm42688_get_gyro(void) {
    uint8_t buffer[6];
    
    // 检查接口是否初始化
    if(p_comm == NULL) {
        return;
    }
    
    // 读取陀螺仪数据
    p_comm->read_regs(ICM42688_GYRO_DATA_X1, buffer, 6);
    
    // 合成16位有符号数
    icm42688_gyro.x = (int16_t)((buffer[2] << 8) | buffer[3]) - gyro_offset[0];
    icm42688_gyro.y = (int16_t)((buffer[0] << 8) | buffer[1]) - gyro_offset[1];// Roll 180°
    icm42688_gyro.z = -(int16_t)((buffer[4] << 8) | buffer[5]) - gyro_offset[2];// Roll 180°
	
    // 低通滤波
    // 滤波器状态会自动保存，只需传入新数据
    icm42688_gyro_lpf.x = pt1_filter_apply(&gyro_lpf[0], (float)icm42688_gyro.x);
    icm42688_gyro_lpf.y = pt1_filter_apply(&gyro_lpf[1], (float)icm42688_gyro.y);
    icm42688_gyro_lpf.z = pt1_filter_apply(&gyro_lpf[2], (float)icm42688_gyro.z);
}

/**
 * @brief      获取陀螺仪零偏数据
 */
void icm42688_get_offset(void) {
	/* 判断是否为静止状态 */
	float g_x, g_y, g_z;
	uint8_t state_check = 30;// 检测30次
	while(state_check --)
	{	
		p_system->delay_ms(20);
		do{
			/* 获取陀螺仪数据 */
			icm42688_get_gyro();
			p_system->delay_ms(10);
			
			g_x = icm42688_gyro_transition(icm42688_gyro.x) * AHRS_PI / 180.0f; // 转为弧度制
			g_y = icm42688_gyro_transition(icm42688_gyro.y) * AHRS_PI / 180.0f;
			g_z = icm42688_gyro_transition(icm42688_gyro.z) * AHRS_PI / 180.0f;
			
			usb_printf("Please place horizontally.\r\n");
		}while(
				g_x < -2.0f || g_x > 2.0f
			||	g_y < -2.0f || g_y > 2.0f
			||	g_z < -2.0f || g_z > 2.0f
		);
	}
	/* 等待数秒后取误差平均值 */
	float buffer[6]; 
	for(uint16_t i = 0; i < 400; i++){
		/* 获取陀螺仪和加速度计数据 */
		icm42688_get_gyro();	icm42688_get_acc();
		p_system->delay_ms(10);
		/* 稳定一段时间后开始采集数据 */
		if(i >= 100){
			buffer[0] += icm42688_gyro_transition(icm42688_gyro.x) * AHRS_PI / 180.0f; // 转为弧度制
			buffer[1] += icm42688_gyro_transition(icm42688_gyro.y) * AHRS_PI / 180.0f;
			buffer[2] += icm42688_gyro_transition(icm42688_gyro.z) * AHRS_PI / 180.0f;
			
			buffer[3] += icm42688_acc_transition(icm42688_acc.x);
			buffer[4] += icm42688_acc_transition(icm42688_acc.y);
			buffer[5] += icm42688_acc_transition(icm42688_acc.z) - (1.0f);
		}
	}
	gyro_offset[0] = buffer[0] / (400 - 100);
	gyro_offset[1] = buffer[1] / (400 - 100);
	gyro_offset[2] = buffer[2] / (400 - 100);
	
	acc_offset[0] = buffer[3] / (400 - 100);
	acc_offset[1] = buffer[4] / (400 - 100);
	acc_offset[2] = buffer[5] / (400 - 100);
}

/**
 * @brief      将加速度计数据转换为实际物理值
 * @param      acc_value  加速度计原始值
 * @return     加速度物理值，单位g
 */
float icm42688_acc_transition(int16_t acc_value) {
    return (float)acc_value * icm42688_transition_factor[0];
}

/**
 * @brief      将陀螺仪数据转换为实际物理值
 * @param      gyro_value  陀螺仪原始值
 * @return     角速度物理值，单位dps
 */
float icm42688_gyro_transition(int16_t gyro_value) {
    return (float)gyro_value * icm42688_transition_factor[1];
} 

/**
 * @brief      获取ID信息
 */
void test_read_id(void) {
    uint8_t id = 0;
    
    // 1. 使能CS（拉低）
    HAL_GPIO_WritePin(ICM2_CS_PORT, ICM2_CS_PIN, GPIO_PIN_RESET);
    
    // 2. 发送读取命令（寄存器地址 | 0x80）
    uint8_t tx_data = ICM42688_WHO_AM_I | 0x80;
    uint8_t rx_data[2] = {0};
    
    HAL_SPI_TransmitReceive(&hspi4, &tx_data, rx_data, 2, HAL_MAX_DELAY);
    
    // 3. 失能CS（拉高）
    HAL_GPIO_WritePin(ICM2_CS_PORT, ICM2_CS_PIN, GPIO_PIN_SET);
    
    // 4. 获取ID值
    id = rx_data[1];
    
	while(1){
		usb_printf("ICM42688 ID: 0x%02X\r\n", id);
	}
   
}
