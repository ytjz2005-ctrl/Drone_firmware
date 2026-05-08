#ifndef __CONTROLLER_H
#define __CONTROLLER_H

#include "ahrs_hal.h"
#include <stdint.h>
#include <math.h>
#include <string.h>

// --- 参数配置 ---
#define RC_MIN 174      	// 遥控器最小值
#define RC_MAX 1811      	// 遥控器最大值
#define RC_MID 992      	// 中位
#define RC_DEADBAND 20   	// 遥控器死区

#define MAX_BANK_ANGLE  45.0f   // 最大倾斜角度 (度)
#define MAX_YAW_RATE    200.0f  // 最大偏航角速度 (度/秒)
#define DT              0.001f  // 控制循环周期(秒)，例如500Hz就是0.002

// 角度转弧度系数
#define DEG2RAD (3.1415926f / 180.0f)
#define RAD2DEG (180.0f / 3.1415926f)

#define ARM_THRESHOLD 997 			// 解锁通道阈值
#define RC_THROTTLE_MIN_CHECK 300 	// 解锁时的油门安全阈值 (防止高油门解锁)

// PID 参数结构体
typedef struct {
    float kp;
    float ki;
    float kd;
    float max_out;      // 输出限幅
    float max_i;        // 积分限幅
    
    // D项低通滤波参数
    float d_lpf_hz;     // D项低通截止频率 (Hz)，设为0则不滤波
    float prev_derivative; // 上一次滤波后的微分值 (用于迭代)	
	
    // 运行时状态
    float integral;     // 积分累加值
    float prev_error;   // 上一次误差
} pid_t;

// 传感器/状态数据 (Task2 -> Task4)
typedef struct {
    float q0, q1, q2, q3; // 当前姿态四元数
    float gx, gy, gz;     // 当前角速度 (rad/s)
} FlightState_t;

// 目标设定点数据 (Task3 -> Task4)
typedef struct {
    float q0, q1, q2, q3;	// 目标姿态四元数
	float throttle;         // 归一化油门 [0.0, 1.0]
	uint8_t is_armed;		// 解锁状态：1=解锁，0=上锁
} FlightSetpoint_t;

typedef struct {
    quaternion_t target_quat;   // 目标四元数 (由 Task3 计算)
    float target_yaw_angle;     // 偏航角积分值
    float error_angle[3];       // 误差角度 [Roll, Pitch, Yaw]
	uint8_t is_armed;			// 解锁状态：1=解锁，0=上锁
	
    // PID 控制器
    pid_t pid_angle_roll;
    pid_t pid_angle_pitch;
    pid_t pid_angle_yaw;
    
    pid_t pid_rate_roll;
    pid_t pid_rate_pitch;
    pid_t pid_rate_yaw;
    
    // 电机输出 (假设 PWM 1000-2000 或 DShot 数字)
    uint16_t motor_out[4]; 
} flight_control_t;

extern flight_control_t fc_state;

void calculate_setpoint(uint16_t *ch);
void calculate_attitude_error(const FlightState_t *state, const FlightSetpoint_t *setpoint);
void reset_setpoint_to_current(quaternion_t *current_quat);
void pid_reset(pid_t *pid);
void fc_init_pids(void);
void control_loop(const FlightState_t *current, const FlightSetpoint_t *setpoint);
void motor_set_all(void);

#endif

