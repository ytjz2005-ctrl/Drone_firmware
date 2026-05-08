/**
 * @file      ahrs_hal.c
 * @brief     姿态解算算法硬件抽象层实现
 * @author    AzureHalcyon
 * @version   1.0.0
 * @date      2025-03-28
 * @note      ICM42688姿态解算，部分代码参考了lisn3188的代码,以及官方提供的示例。
 */

#include "ahrs_hal.h"
#include "icm42688_hal.h"
#include "tim.h"
#include "FreeRTOS.h"
#include "task.h"

//显示格式
// #define EulerAngle

// 为不同轴设置不同的PI参数
#define KP_ROLL     1.8f    /**< Roll轴比例增益 */
#define KP_PITCH    1.8f   /**< Pitch轴比例增益 */
#define KP_YAW      0.15f    /**< Yaw轴比例增益（通常要小一些）*/

#define KI_ROLL     0.005f  /**< Roll轴积分增益 */
#define KI_PITCH    0.0055f  /**< Pitch轴积分增益 */
#define KI_YAW      0.002f  /**< Yaw轴积分增益（通常要小一些）*/

// 死区参数
#define GYRO_DEADBAND     0.01f   /**< 陀螺仪死区（弧度/秒）*/
#define ERROR_DEADBAND    0.0050f /**< 误差死区 */

// 积分限幅，防止积分饱和
#define INT_LIMIT 0.1f          /**< 基础积分限幅值 */
#define INT_LIMIT_FACTOR 0.5f   /**< 动态限幅系数 */

#define US_TO_S  1000000.0f    // 微秒到秒的转换系数
#define HALF_PERIOD_SCALE 2.0f // 半周期系数

// 初始快速收敛参数
#define INITIAL_CONVERGENCE_COUNT 500  // 前500次计算使用高增益 (假设100Hz，约5秒)
#define KP_INITIAL_HIGH           10.0f // 初始超高增益 (正常值的几十倍)

// 添加计数器变量
static uint16_t startup_counter = 0;

// 四元数和积分误差
static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
static float exInt = 0.0f, eyInt = 0.0f, ezInt = 0.0f;
quaternion_t current = {
	.q0 = 1.0f,	.q1 = 0.0f, .q2 = 0.0f, .q3 = 0.0f,
};

// 姿态角数据
ahrs_vector_float_t north, west;  /**< 罗盘方向参考向量 */
ahrs_euler_angle_t attitude;      /**< 姿态角度 */

// 姿态角度补偿
static float pitch_offset = 0.0f;
static float roll_offset = 0.0f;

// 定时器和系统接口
static ahrs_timer_t *p_timer = NULL; //NULL的作用是防止未初始化时使用
static ahrs_system_t *p_system = NULL;

/* Config-------------------------------------------------- */
// 延时函数（使用HAL库）
void _hal_delay_ms(uint16_t ms) {
    vTaskDelay(ms);
}

// 定时器接口（用于AHRS的时间测量）
uint32_t hal_get_time_us(void) {
    return	__HAL_TIM_GET_COUNTER(&htim1);
}

void timer_init(void) {
    // 初始化定时器（CubeMX配置为1MHz）
    HAL_TIM_Base_Start(&htim1);
}

void timer_start(void) {
    __HAL_TIM_SET_COUNTER(&htim1, 0);
}

// AHRS定时器接口
ahrs_timer_t ahrs_timer = {
    .get_time_us = hal_get_time_us,
    .init = timer_init,
    .start = timer_start
};

// AHRS系统接口
ahrs_system_t ahrs_system = {
    .delay_ms = _hal_delay_ms
};
/* --------------------------------------------------Config */

// 时间相关变量
static uint32_t lastTime = 0;

/**
 * @brief      快速平方根倒数
 * @param      x    输入值
 * @return     平方根倒数
 */
static float invSqrt(float x) {
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long*)&y;
    i = 0x5f3759df - (i>>1);
    y = *(float*)&i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}

/**
 * @brief      限制误差积分项
 * @param      value  待限制的积分值
 * @param      limit  限制值
 * @param      gx      x轴角速度(弧度制)
 * @param      gy      y轴角速度(弧度制)
 * @param      gz      z轴角速度(弧度制)
 */
static float limitIntegral(float value, float limit, float gx, float gy, float gz)
{
    // 根据角速度大小动态调整限幅值
    float dynamic_limit = limit + fabsf(gx + gy + gz) * INT_LIMIT_FACTOR;
    return fminf(fmaxf(value, -dynamic_limit), dynamic_limit);
}

/**
 * @brief      应用死区
 * @param      value     输入值
 * @param      deadband  死区范围
 * @return     应用死区后的值
 */
static float applyDeadband(float value, float deadband) {
    if(fabs(value) <= deadband) {
        return 0.0f;
    }
    return value;
}

/**
 * @brief      初始化姿态解算HAL层
 * @param      timer   定时器接口
 * @param      system  系统接口
 */
void ahrs_hal_init(ahrs_timer_t *timer, ahrs_system_t *system) {
    p_timer = timer;
    p_system = system;
}

/**
 * @brief      姿态解算算法（改进版）
 * @param      gx        x轴角速度(弧度制)
 * @param      gy        y轴角速度(弧度制)
 * @param      gz        z轴角速度(弧度制)
 * @param      ax        x轴加速度
 * @param      ay        y轴加速度
 * @param      az        z轴加速度
 * @param      mx        x轴磁力计数据(如果不使用磁力计则传入0)
 * @param      my        y轴磁力计数据(如果不使用磁力计则传入0)
 * @param      mz        z轴磁力计数据(如果不使用磁力计则传入0)
 */
void ahrs_update(float gx, float gy, float gz, float ax, float ay, float az, float mx, float my, float mz) {
    float norm;
    float vx, vy, vz;
    float ex, ey, ez, halfT;
    float tempq0, tempq1, tempq2, tempq3;
    uint32_t currentTime;

    float hx, hy, hz;
    float bx, bz;
    float wx, wy, wz;
	float mag_ex, mag_ey, mag_ez;
	
    float current_kp_roll = KP_ROLL;
    float current_kp_pitch = KP_PITCH;
    float current_kp_yaw = KP_YAW;	
	
    // 检查硬件接口是否初始化
    if(p_timer == NULL) return;
    
    // 应用陀螺仪死区
    gx = applyDeadband(gx, GYRO_DEADBAND);
    gy = applyDeadband(gy, GYRO_DEADBAND);
    gz = applyDeadband(gz, GYRO_DEADBAND);
	
    // 计算中间值
    float q0q0 = q0*q0;
    float q0q1 = q0*q1;
    float q0q2 = q0*q2;
    float q0q3 = q0*q3;
    float q1q1 = q1*q1;
    float q1q2 = q1*q2;
    float q1q3 = q1*q3;
    float q2q2 = q2*q2;   
    float q2q3 = q2*q3;
    float q3q3 = q3*q3;
    
    // 判断加速度是否有效
    if((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f)) return;
    
    // 获取时间间隔
    currentTime = p_timer->get_time_us();
    // 初始化第一次运行
    if(lastTime == 0) {
        lastTime = currentTime;
        return;
    }
    // 计算时间差 (delta_time)
    float delta_time_us;
    
    if(currentTime < lastTime) {
        // 处理16位定时器溢出 (0xFFFF = 65535)
        // 逻辑: (最大值 - 上次时间) + 当前时间 + 1
        delta_time_us = (float)(65535 - lastTime + currentTime + 1);
    } else {
        // 正常情况
        delta_time_us = (float)(currentTime - lastTime);
    }

    // 更新 lastTime
    lastTime = currentTime;

    // 计算半周期 (halfT)
    // 这里的 US_TO_S 是 1000000.0f
    halfT = delta_time_us / (US_TO_S * 2.0f); // 这里为了代码清晰，去掉了 HALF_PERIOD_SCALE 宏，直接乘2
    
    // 加速度计归一化
    norm = invSqrt(ax*ax + ay*ay + az*az);       
    ax = ax * norm;
    ay = ay * norm;
    az = az * norm;
    
    // 如果磁力计数据有效
    if(!((mx == 0.0f) && (my == 0.0f) && (mz == 0.0f))) {
        // 1. 磁力计归一化
        norm = invSqrt(mx*mx + my*my + mz*mz);
        mx = mx * norm;
        my = my * norm;
        mz = mz * norm;
        
        // 2. 将机体坐标系的磁力计测量值 (mx, my, mz) 旋转到地球坐标系得到 (hx, hy, hz)
        // 使用当前四元数进行旋转
        hx = 2.0f * mx * (0.5f - q2q2 - q3q3) + 2.0f * my * (q1q2 - q0q3) + 2.0f * mz * (q1q3 + q0q2);
        hy = 2.0f * mx * (q1q2 + q0q3) + 2.0f * my * (0.5f - q1q1 - q3q3) + 2.0f * mz * (q2q3 - q0q1);
        hz = 2.0f * mx * (q1q3 - q0q2) + 2.0f * my * (q2q3 + q0q1) + 2.0f * mz * (0.5f - q1q1 - q2q2);
        
        // 3. 计算地球坐标系下的参考磁场矢量 b (bx, 0, bz)
        // 这一步是为了消除磁倾角的影响，这是Mahony算法的核心
        // 地球坐标系中，假设磁场仅在X轴(北)和Z轴(地)上有分量，Y轴(东)分量假设为0
        bx = sqrtf(hx * hx + hy * hy);
        bz = hz;
        
        // 4. 将参考磁场矢量 b 从地球坐标系 旋转回 机体坐标系 得到 (wx, wy, wz)
        // 这是理论上磁力计应该读到的值
        wx = 2.0f * bx * (0.5f - q2q2 - q3q3) + 2.0f * bz * (q1q3 - q0q2);
        wy = 2.0f * bx * (q1q2 - q0q3) + 2.0f * bz * (q0q1 + q2q3);
        wz = 2.0f * bx * (q0q2 + q1q3) + 2.0f * bz * (0.5f - q1q1 - q2q2);
        
        // 5. 计算磁力计误差 (机体坐标系下的叉积: measured x estimated)
        // 得到的 mag_ex, mag_ey, mag_ez 是直接用于修正陀螺仪的误差项
        mag_ex = (my * wz - mz * wy);
        mag_ey = (mz * wx - mx * wz);
        mag_ez = (mx * wy - my * wx);
        
    } else {
        mag_ex = 0.0f;
        mag_ey = 0.0f;
        mag_ez = 0.0f;
    }

	// 判断是否处于启动阶段
    if (startup_counter < INITIAL_CONVERGENCE_COUNT) {
        startup_counter++;
        
        // 使用超高增益，使姿态迅速对齐
        current_kp_roll = KP_INITIAL_HIGH;
        current_kp_pitch = KP_INITIAL_HIGH;
        current_kp_yaw = KP_INITIAL_HIGH;
        
        // 2. 解决 180 度死锁问题 (机头朝南上电问题)
        // 计算测量磁场(m)与估计磁场(w)的点积
        // wx, wy, wz 是之前计算出来的 "将参考磁场转到机体系" 的向量
        // 如果点积接近 -1，说明方向完全相反
        float dot_mag = mx * wx + my * wy + mz * wz;
        
        // 如果处于启动阶段，且磁场方向相反 (cos(150度) ≈ -0.86)
        if (dot_mag < -0.8f) {
            // 人为给 Yaw 轴注入一个巨大的误差，强制四元数旋转
            // 只要给一个非零值，高增益就会立刻把它拉偏，从而脱离死点
            mag_ez += 1.0f; 
        }
    }	
	
    // 根据当前四元数计算出重力([0, 0, 1]^T)在机体系下的分量 
    vx = 2*(q1q3 - q0q2);
    vy = 2*(q0q1 + q2q3);
    vz = q0q0 - q1q1 - q2q2 + q3q3;
    
    // 计算参考方向
    north.x = 1 - 2*(q3q3 + q2q2);
    north.y = 2*(-q0*q3 + q1*q2);
    north.z = 2*(q0*q2 - q1*q3);
    
    west.x = 2*(q0*q3 + q1*q2);
    west.y = 1 - 2*(q3q3 + q1q1);
    west.z = 2*(-q0*q1 + q2*q3);
    
    // 计算误差，估计重力方向和测量重力方向的叉积
    ex = (ay*vz - az*vy) + mag_ex * current_kp_yaw; // 通常磁力计主要修正Yaw，但也影响Roll/Pitch
    ey = (az*vx - ax*vz) + mag_ey * current_kp_yaw;
    ez = (ax*vy - ay*vx) + mag_ez * current_kp_yaw; 
    
    // 应用误差死区 (启动阶段可以暂时忽略死区，为了更灵敏)
    if(startup_counter >= INITIAL_CONVERGENCE_COUNT) {
        ex = applyDeadband(ex, ERROR_DEADBAND);
        ey = applyDeadband(ey, ERROR_DEADBAND);
        ez = applyDeadband(ez, ERROR_DEADBAND);
    }
    
    // PI控制器
    if(ex != 0.0f) {
        exInt = exInt + ex * KI_ROLL * halfT;
        exInt = limitIntegral(exInt, INT_LIMIT, gx, gy, gz);
        // 使用动态 KP
        gx = gx + current_kp_roll * ex + exInt;
    }
    
    if(ey != 0.0f) {
        eyInt = eyInt + ey * KI_PITCH * halfT;
        eyInt = limitIntegral(eyInt, INT_LIMIT, gx, gy, gz);
        // 使用动态 KP
        gy = gy + current_kp_pitch * ey + eyInt;
    }
    
    if(ez != 0.0f) {
        ezInt = ezInt + ez * KI_YAW * halfT;
        ezInt = limitIntegral(ezInt, INT_LIMIT, gx, gy, gz);
        // 使用动态 KP
        gz = gz + current_kp_yaw * ez + ezInt;
    }
    
    // 四元数微分方程
    tempq0 = q0 + (-q1*gx - q2*gy - q3*gz)*halfT;
    tempq1 = q1 + (q0*gx + q2*gz - q3*gy)*halfT;
    tempq2 = q2 + (q0*gy - q1*gz + q3*gx)*halfT;
    tempq3 = q3 + (q0*gz + q1*gy - q2*gx)*halfT;  
    
    // 四元数归一化
    norm = invSqrt(tempq0*tempq0 + tempq1*tempq1 + tempq2*tempq2 + tempq3*tempq3);
    q0 = tempq0 * norm;
    q1 = tempq1 * norm;
    q2 = tempq2 * norm;
    q3 = tempq3 * norm;

	current.q0 = q0;	current.q1 = q1;	current.q2 = q2;	current.q3 = q3;
	
    #ifdef EulerAngle
    
    // 计算欧拉角
    attitude.yaw   = -atan2(2 * q1 * q2 + 2 * q0 * q3, -2 * q2*q2 - 2 * q3 * q3 + 1) * 180/AHRS_PI;
    attitude.pitch = -asin(-2 * q1 * q3 + 2 * q0 * q2) * 180/AHRS_PI - pitch_offset;
    attitude.roll  = atan2(2 * q2 * q3 + 2 * q0 * q1, -2 * q1 * q1 - 2 * q2 * q2 + 1) * 180/AHRS_PI - roll_offset;
    
    // 调整yaw角范围
    if(attitude.yaw < 0) attitude.yaw += 360.0f;
    
    #endif
}

/**
 * @brief      姿态解算算法参数重置
 */
void ahrs_reset_parameters(void) {
    // 重置四元数
    q0 = 1.0f;
    q1 = 0.0f;
    q2 = 0.0f;
    q3 = 0.0f;
    
    // 清零误差积分
    exInt = 0.0f;
    eyInt = 0.0f;
    ezInt = 0.0f;
	
	// 重置计数器
	startup_counter = 0;
}

/**
 * @brief      AHRS初始化
 */
void ahrs_init(void) {
    // 检查硬件接口是否初始化
    if(p_timer == NULL) return;
    
    // 初始化定时器
    p_timer->init();
    p_timer->start();
    
    // 重置参数
    ahrs_reset_parameters();
    
    // 初始化参考向量
    north.x = 0.0f;
    north.y = 0.0f;
    north.z = 1.0f;
    
    west.x = 1.0f;
    west.y = 0.0f;
    west.z = 0.0f;
    
    // 重置时间戳
    lastTime = 0;
}

/**
 * @brief      获取姿态角度
 * @param      euler_angle  欧拉角结构体指针
 */
void ahrs_get_attitude(ahrs_euler_angle_t *euler_angle) {
    if(euler_angle == NULL)
        return;
        
    euler_angle->roll = attitude.roll;
    euler_angle->pitch = attitude.pitch;
    euler_angle->yaw = attitude.yaw;
}

/**
 * @brief      初始化姿态补偿参数
 */
void ahrs_init_attitude_offset(void) {
    float roll_sum = 0.0f;
    float pitch_sum = 0.0f;
    const uint16_t samples = 100;
    
    // 检查硬件接口是否初始化
    if(p_system == NULL) return;
    
    // 先稳定一段时间
    for(uint16_t i = 0; i < 100; i++) {
        p_system->delay_ms(5);
    }
    
    // 重置算法参数，确保校准从干净状态开始
    ahrs_reset_parameters();
    
    // 读取多次数据求平均
    for(uint16_t i = 0; i < samples; i++) {
        p_system->delay_ms(5);
        roll_sum += attitude.roll;
        pitch_sum += attitude.pitch;
    }
    
    // 计算偏移量
    roll_offset = roll_sum / samples;
    pitch_offset = pitch_sum / samples;
    
    // 重新计算当前姿态
    attitude.roll -= roll_offset;
    attitude.pitch -= pitch_offset;
} 

/**
 * @brief      AHRS初始化
 */
void AHRS_INIT(void) {
	ahrs_hal_init(&ahrs_timer, &ahrs_system);
	ahrs_init();
//	ahrs_init_attitude_offset();
}

