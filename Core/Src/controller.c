#include "controller.h"
#include "tim.h"
#include "usbd_cdc_if.h"
#include "dshot.h"

#define PWM_OR_DSHOT	1	// 0: PWM	1: DSHOT

// 全局变量
flight_control_t fc_state;

/**
 * @brief 从四元数提取 Yaw 偏航角 (ZYX顺序)
 * @return 偏航角 (弧度) -PI ~ PI
 */
float get_yaw_from_quaternion(quaternion_t *q) {
    // Yaw = atan2(2(q0*q3 + q1*q2), 1 - 2(q2*q2 + q3*q3))
    float siny_cosp = 2.0f * (q->q0 * q->q3 + q->q1 * q->q2);
    float cosy_cosp = 1.0f - 2.0f * (q->q2 * q->q2 + q->q3 * q->q3);
    return atan2f(siny_cosp, cosy_cosp);
}

/**
 * @brief 将欧拉角转换为四元数 (ZYX顺序: Yaw -> Pitch -> Roll)
 */
void euler_to_quaternion(float roll, float pitch, float yaw, quaternion_t *q) {
    float cr = cosf(roll * 0.5f);
    float sr = sinf(roll * 0.5f);
    float cp = cosf(pitch * 0.5f);
    float sp = sinf(pitch * 0.5f);
    float cy = cosf(yaw * 0.5f);
    float sy = sinf(yaw * 0.5f);

    q->q0 = cr * cp * cy + sr * sp * sy;
    q->q1 = sr * cp * cy - cr * sp * sy;
    q->q2 = cr * sp * cy + sr * cp * sy;
    q->q3 = cr * cp * sy - sr * sp * cy;
}

/**
 * @brief 辅助函数：处理死区并归一化到 [-1, 1]
 */
float apply_rc_deadband_and_scale(uint16_t rc_val) {
    if (rc_val > (RC_MID + RC_DEADBAND)) {
        return (float)(rc_val - (RC_MID + RC_DEADBAND)) / (float)(RC_MAX - (RC_MID + RC_DEADBAND));
    } else if (rc_val < (RC_MID - RC_DEADBAND)) {
        return (float)(rc_val - (RC_MID - RC_DEADBAND)) / (float)((RC_MID - RC_DEADBAND) - RC_MIN);
    }
    return 0.0f;
}

/**
 * @brief 重置目标姿态与当前姿态一致 (对齐航向，归零水平)
 * @param current_quat 当前姿态四元数
 */
void reset_setpoint_to_current(quaternion_t *current_quat) {
    // 1. 反解出当前的实际 Yaw 角
    float current_yaw = get_yaw_from_quaternion(current_quat);
    
    // 2. 将全局积分项重置为当前 Yaw
    fc_state.target_yaw_angle = current_yaw;
    
    // 3. 重新生成目标四元数
    // 目标：Roll=0, Pitch=0 (水平), Yaw=当前朝向
    euler_to_quaternion(0.0f, 0.0f, fc_state.target_yaw_angle, &fc_state.target_quat);
    
    // 4. (可选) 这里应该清空 PID 控制器的积分项 (I_term)，防止历史误差累积
    // pid_reset(&pid_roll);
    // pid_reset(&pid_pitch);
    // pid_reset(&pid_yaw);
}

/**
 * @brief 计算目标四元数
 * @param ch 遥控器通道数组指针
 */
void calculate_setpoint(uint16_t *ch) {
    // 1. 安全检查：如果遥控器没连上，或者数据全是0，直接返回，防止积分漂移
    if (ch[3] == 0) {
        return; 
    }	
	
    // 2. 获取归一化杆量 [-1.0 到 1.0]
    // 注意：根据实际安装方向，可能需要对某些通道取反
    float roll_stick  = apply_rc_deadband_and_scale(ch[0]);// 取反
    float pitch_stick = apply_rc_deadband_and_scale(ch[1]);
    float yaw_stick   = -apply_rc_deadband_and_scale(ch[3]);// 取反

    // 3. 计算目标 Roll 和 Pitch 角度 (绝对角度控制)
    float target_roll  = roll_stick * MAX_BANK_ANGLE * DEG2RAD;
    float target_pitch = pitch_stick * MAX_BANK_ANGLE * DEG2RAD;

    // 4. 计算目标 Yaw 角度 (角速度积分控制)
    // 只有当飞机解锁时才积分，这里简化处理
    float yaw_rate_command = yaw_stick * MAX_YAW_RATE * DEG2RAD;
    fc_state.target_yaw_angle += yaw_rate_command * DT;

    // 限制Yaw在 -PI 到 PI 之间 (可选，四元数其实不care，但为了调试方便)
    if (fc_state.target_yaw_angle > 3.14159f) fc_state.target_yaw_angle -= 2.0f * 3.14159f;
    if (fc_state.target_yaw_angle < -3.14159f) fc_state.target_yaw_angle += 2.0f * 3.14159f;

    // 5. 构建目标四元数
    euler_to_quaternion(target_roll, target_pitch, fc_state.target_yaw_angle, &fc_state.target_quat);
}

/**
 * @brief 计算姿态误差
 * @param state    当前飞行状态 (包含当前四元数) - 来自 Task2 的队列副本
 * @param setpoint 目标飞行状态 (包含目标四元数) - 来自 Task3 的队列副本
 */
void calculate_attitude_error(const FlightState_t *state, const FlightSetpoint_t *setpoint) {
    
    // 1. 获取当前姿态的共轭 (Inverse)
    // q_inv = [q0, -q1, -q2, -q3]
    float c_q0 = state->q0;
    float c_q1 = -state->q1;
    float c_q2 = -state->q2;
    float c_q3 = -state->q3;

    // 2. 获取目标姿态
    float t_q0 = setpoint->q0;
    float t_q1 = setpoint->q1;
    float t_q2 = setpoint->q2;
    float t_q3 = setpoint->q3;

    // 3. 四元数乘法: error_q = current_inv * target
    // 我们需要计算的是“机体坐标系”下的误差旋转
    // 计算结果的虚部 (Vector part) 对应旋转轴 * sin(angle/2)
    
    // Error Quaternion X component (对应 Roll 轴误差)
    float error_q1 = c_q0 * t_q1 + c_q1 * t_q0 + c_q2 * t_q3 - c_q3 * t_q2;

    // Error Quaternion Y component (对应 Pitch 轴误差)
    float error_q2 = c_q0 * t_q2 - c_q1 * t_q3 + c_q2 * t_q0 + c_q3 * t_q1;

    // Error Quaternion Z component (对应 Yaw 轴误差)
    float error_q3 = c_q0 * t_q3 + c_q1 * t_q2 - c_q2 * t_q1 + c_q3 * t_q0;

    // 4. 转换回“误差角度” (Error Angle)
    // 这里的 error_q1, q2, q3 等于 sin(angle/2) * axis
    // 对于小角度，sin(x) ≈ x。所以 angle ≈ 2 * q_component
    // 这里的 2.0f 系数非常重要，它将四元数虚部转化为实际的弧度误差
    
    fc_state.error_angle[0] = 2.0f * error_q1; // Roll Error (Radians)
    fc_state.error_angle[1] = 2.0f * error_q2; // Pitch Error (Radians)
    fc_state.error_angle[2] = 2.0f * error_q3; // Yaw Error (Radians)
    
    // 注意：计算结果仍然存入全局 fc_state.error_angle 中
    // 因为这通常是 PID 控制器的输入，而 PID 计算是在本任务(Task4)内接着进行的
    // 所以这里写入全局变量是安全的 (因为只有 Task4 写，Task4 读)
}

// 电机布局为标准 X 型
// M2(CW)   ^   M1(CCW)
//      \   |   /
//       \  |  /
//        \ | /
//         \|/
// M3(CCW) / \   M4(CW)
//        /   \
//       /     \


void pid_init(pid_t *pid, float kp, float ki, float kd, float max_out, float max_i, float d_lpf_hz) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->max_out = max_out;
    pid->max_i = max_i;
    pid->d_lpf_hz = d_lpf_hz; // 设置截止频率
    
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev_derivative = 0.0f;
}

void pid_reset(pid_t *pid) {
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
	pid->prev_derivative = 0.0f; // 重置微分历史
}

void fc_init_pids(void) {
    // 参数需要根据实际飞机调整，这里是经验值
    
    // --- 角度环 (外环) ---
    // 输入：角度误差 (rad) -> 输出：期望角速度 (rad/s)
    // 外环通常只用 P，为了消除稳态误差可用少量 I，但通常不需要 D
    pid_init(&fc_state.pid_angle_roll,  6.0f, 0.0f, 0.0f, 200.0f * DEG2RAD, 0.0f, 0.0f);
    pid_init(&fc_state.pid_angle_pitch, 6.0f, 0.0f, 0.0f, 200.0f * DEG2RAD, 0.0f, 0.0f);
    pid_init(&fc_state.pid_angle_yaw,   4.0f, 0.0f, 0.0f, 200.0f * DEG2RAD, 0.0f, 0.0f);

    // --- 角速度环 (内环) ---
    // 输入：角速度误差 (rad/s) -> 输出：油门调整量 (归一化或PWM值)
    // 注意：这里的 PID 参数高度依赖动力系统推重比和惯量
	float d_lpf = 80.0f;// 截止频率（Hz）
	
    pid_init(&fc_state.pid_rate_roll,  0.05f, 0.00f, 0.001f, 1.0f, 0.3f, d_lpf);
    pid_init(&fc_state.pid_rate_pitch, 0.05f, 0.00f, 0.001f, 1.0f, 0.3f, d_lpf);
    pid_init(&fc_state.pid_rate_yaw,   0.03f, 0.00f, 0.000f, 1.0f, 0.3f, d_lpf);
}

// 标准位置式 PID 计算
float pid_calculate(pid_t *pid, float error, float dt) {
    float p_term, i_term, d_term;

    // P
    p_term = pid->kp * error;

    // I
    pid->integral += error * dt;
    // 积分限幅 (Anti-windup)
    if (pid->integral > pid->max_i) pid->integral = pid->max_i;
    else if (pid->integral < -pid->max_i) pid->integral = -pid->max_i;
    i_term = pid->ki * pid->integral;

    // D
    // 计算原始微分 (差分)
    float derivative_raw = (error - pid->prev_error) / dt;
    // 低通滤波
    // 滤波公式: out = prev_out + alpha * (input - prev_out)
    // alpha = dt / (dt + RC), RC = 1 / (2 * pi * fc)
    if (pid->d_lpf_hz > 0.0f) {
        float rc = 1.0f / (2.0f * 3.14159265f * pid->d_lpf_hz);
        float alpha = dt / (dt + rc);
        
        // 限制 alpha 在 0-1 之间 (虽然数学上通常成立，但在 dt 异常时保护)
        if (alpha > 1.0f) alpha = 1.0f;
        
        pid->prev_derivative = pid->prev_derivative + alpha * (derivative_raw - pid->prev_derivative);
    } else {
        // 如果未设置频率，则不过滤
        pid->prev_derivative = derivative_raw;
    }
    d_term = pid->kd * pid->prev_derivative;
    pid->prev_error = error;

    float output = p_term + i_term + d_term;

    // 总输出限幅
    if (output > pid->max_out) output = pid->max_out;
    else if (output < -pid->max_out) output = -pid->max_out;

    return output;
}

/**
 * @brief 核心控制循环 (在 Task4 中调用)
 * @param current 来自传感器的状态
 * @param setpoint 来自遥控器的目标
 */
void control_loop(const FlightState_t *current, const FlightSetpoint_t *setpoint) {
    
    // 安全检查
    if (setpoint->is_armed == 0) {
        // 上锁状态：重置PID积分，关闭电机
        pid_reset(&fc_state.pid_angle_roll);
        pid_reset(&fc_state.pid_angle_pitch);
        pid_reset(&fc_state.pid_angle_yaw);
        pid_reset(&fc_state.pid_rate_roll);
        pid_reset(&fc_state.pid_rate_pitch);
        pid_reset(&fc_state.pid_rate_yaw);
        
        #if (PWM_OR_DSHOT == 0)
            // PWM 模式：1000us 是最低位
            fc_state.motor_out[0] = 1000;
            fc_state.motor_out[1] = 1000;
            fc_state.motor_out[2] = 1000;
            fc_state.motor_out[3] = 1000;
        #else
            // DShot 模式：0 是 Disarmed 命令
            fc_state.motor_out[0] = 0;
            fc_state.motor_out[1] = 0;
            fc_state.motor_out[2] = 0;
            fc_state.motor_out[3] = 0;
        #endif
        return;
    }

    // --- 1. 外环 (角度控制) ---
    // 目标：基于 error_angle 计算期望的角速度 (Target Rate)
    // fc_state.error_angle 已经在 calculate_attitude_error 中计算好了
    
    float target_rate_roll  = pid_calculate(&fc_state.pid_angle_roll,  fc_state.error_angle[0], DT);
    float target_rate_pitch = pid_calculate(&fc_state.pid_angle_pitch, fc_state.error_angle[1], DT);
    float target_rate_yaw   = pid_calculate(&fc_state.pid_angle_yaw,   fc_state.error_angle[2], DT);

    // --- 2. 内环 (角速度控制) ---
    // 目标：计算 PID 输出用于混合控制
    // 误差 = 期望角速度 - 实际角速度 (传感器数据)
    
    float rate_error_roll  = target_rate_roll  - current->gx;
    float rate_error_pitch = target_rate_pitch - current->gy;
    float rate_error_yaw   = target_rate_yaw   - current->gz;

    // 如果油门非常小（例如刚解锁在地面），停止积分累加防止“积分饱和(I-term Windup)”
    // 导致飞机起飞瞬间侧翻
    if (setpoint->throttle < 0.05f) {
        fc_state.pid_rate_roll.integral = 0.0f;
        fc_state.pid_rate_pitch.integral = 0.0f;
        fc_state.pid_rate_yaw.integral = 0.0f;
    }

    float out_roll  = pid_calculate(&fc_state.pid_rate_roll,  rate_error_roll,  DT);
    float out_pitch = pid_calculate(&fc_state.pid_rate_pitch, rate_error_pitch, DT);
    float out_yaw   = pid_calculate(&fc_state.pid_rate_yaw,   rate_error_yaw,   DT);

    // --- 3. 电机混控 (Motor Mixing) ---
    // 将 PID 输出 [Roll, Pitch, Yaw] + Throttle 映射到 4 个电机
    // 归一化油门 0.0-1.0，电机 PWM 1000-2000
    
    float throttle_base = setpoint->throttle; 

    // 混控公式 (Standard X)
    // 符号说明：
    // Roll:  +为向右滚，需要左侧电机增，右侧减
    // Pitch: +为抬头，  需要前侧电机增，后侧减
    // Yaw:   +为右偏(CW)，需要CCW电机增(反扭矩)，CW电机减
    
    // 根据具体机架和电机转向，这里的符号可能需要调整！
    // 假设：
    // M1(右前, CCW), M2(左前, CW), M3(左后, CCW), M4(右后, CW)
    // 此定义为 Betaflight 常见定义
    float m1 = throttle_base - out_roll - out_pitch - out_yaw; // Front Right
    float m2 = throttle_base + out_roll - out_pitch + out_yaw; // Front Left
    float m3 = throttle_base + out_roll + out_pitch - out_yaw; // Rear Left
    float m4 = throttle_base - out_roll + out_pitch + out_yaw; // Rear Right
	
	// 油门量单独测试
//    float m1 = throttle_base; // Front Right
//    float m2 = throttle_base; // Front Left
//    float m3 = throttle_base; // Rear Left
//    float m4 = throttle_base; // Rear Right

    // --- 4. 转换为 PWM 并限幅 ---
	uint16_t dshot_val = 0;
	uint16_t idle_dshot = 100; 	// 怠速设为 5.0% 对应的数值 (约 100) 防止停转
    float motor_vals[4] = {m1, m2, m3, m4};
    
    for(int i=0; i<4; i++) {
		#if	(PWM_OR_DSHOT == 0)
        // 限制在 [0.05, 1.0] 之间，保留 5% 怠速防止停转
        if (motor_vals[i] < 0.05f) motor_vals[i] = 0.05f; 
        if (motor_vals[i] > 1.0f)  motor_vals[i] = 1.0f;
        
        // 转换为 PWM (1000 - 2000)
        fc_state.motor_out[i] = (uint16_t)(1000 + motor_vals[i] * 1000);
		
		#else
        if (motor_debug.enabled) {
            dshot_val = motor_debug.motor_val[i];
        }
		else {
			// 映射 [0, 1] -> [Idle, 2047]
			dshot_val = (uint16_t)(idle_dshot + motor_vals[i] * (2047 - idle_dshot));
			
			if (dshot_val > 2047) dshot_val = 2047;
			if (dshot_val < 48) dshot_val = 48; // 保持最小转速
		}
		
        // 更新全局数组，供 dshot_write_all 使用
        fc_state.motor_out[i] = dshot_val;
		#endif
    }
    
    // 在这里调用 HAL 库设置电机 PWM
    // set_motor_pwm(fc_state.motor_out);
}

void motor_set_all(void) {
    #if	(PWM_OR_DSHOT == 0)
	// PWM模式下需要将计数时钟分频（一般设为1MHz）
	// 并更具电调的频率设置对应的ARR值（一般为（1MHz / 400Hz）2500 - 1）
	// 另外初次使用时需对电调进行校准（该功能尚未实现）
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, fc_state.motor_out[0]);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, fc_state.motor_out[1]);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, fc_state.motor_out[2]);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, fc_state.motor_out[3]);
	#else
	
	dshot_write(fc_state.motor_out);
	
	#endif
}

