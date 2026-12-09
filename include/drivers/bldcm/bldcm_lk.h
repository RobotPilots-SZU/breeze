#ifndef __BREEZE_DRIVERS_BLDCM_LK_H__
#define __BREEZE_DRIVERS_BLDCM_LK_H__

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 0xC0 反馈的控制参数原始值。每个回复只更新其对应参数。 */
typedef struct motor_lk_control_param {
	uint8_t control_parameter_id;
	int16_t angle_pid_kp;
	int16_t angle_pid_ki;
	int16_t angle_pid_kd;
	int16_t speed_pid_kp;
	int16_t speed_pid_ki;
	int16_t speed_pid_kd;
	int16_t current_pid_kp;
	int16_t current_pid_ki;
	int16_t current_pid_kd;
	int16_t torque_limit;
	int32_t speed_limit; ///< 电机速度上限，0.01 °/s/LSB。
	int32_t angle_limit; ///< 电机角度上限，0.01°/LSB。
	int32_t current_ramp;
	int32_t speed_ramp; ///< 速度斜率，1 °/s²/LSB。
} motor_lk_control_param_t;

/** @brief 0x90 反馈的校正计数、原始计数和编码器零偏。 */
typedef struct motor_lk_encoder {
	uint16_t encoder;
	uint16_t encoder_raw;
	uint16_t encoder_offset;
} motor_lk_encoder_t;

/** @brief 单电机模式的参数及角度回复缓存，可由 CAN 回调异步更新。 */
typedef struct motor_lk_single_data {
	motor_lk_control_param_t control_param;
	motor_lk_encoder_t encoder_data;
	int64_t motor_angle;        ///< 0x92 多圈角度，0.01°/LSB，顺时针为正。
	uint32_t single_turn_angle; ///< 0x94 单圈角度，0.01°/LSB，以编码器零点为基准。
} motor_lk_single_data_t;

/**
 * @brief 取得由接收回调异步更新的单电机缓存指针。
 * @param dev 已初始化的瓴控电机设备。
 * @return 单电机缓存指针，广播模式返回 NULL。
 */
const motor_lk_single_data_t *motor_lk_get_single_data(const struct device *dev);
int motor_lk_can_heartbeat_probe(const struct device *dev);

/** Cache a raw LK broadcast current command in protocol units (MG/MF/MH only). */
int motor_lk_set_current_raw(const struct device *dev, int16_t current);

/* 参数写入 RAM，掉电丢失。返回值为 CAN 发送提交结果。 */
int motor_lk_writeparam_anglepid(const struct device *dev, int16_t angle_kp, int16_t angle_ki,
				int16_t angle_kd);
int motor_lk_writeparam_speedpid(const struct device *dev, int16_t speed_kp, int16_t speed_ki,
				int16_t speed_kd);
int motor_lk_writeparam_currentpid(const struct device *dev, int16_t current_kp, int16_t current_ki,
				  int16_t current_kd);
int motor_lk_writeparam_torquelimit(const struct device *dev, int16_t torque_limit);
int motor_lk_writeparam_speedlimit(const struct device *dev, int32_t speed_limit);
int motor_lk_writeparam_anglelimit(const struct device *dev, int32_t angle_limit);
int motor_lk_writeparam_currentramp(const struct device *dev, int32_t current_ramp);
int motor_lk_writeparam_speedramp(const struct device *dev, int32_t speed_ramp);

/* 以下控制命令更新周期发送缓冲区。单电机角度和速度使用输出轴的 ° 和 °/s。 */
int motor_lk_single_open_loop_control(const struct device *dev, int16_t power_control); /* MS */
int motor_lk_single_torque_control(const struct device *dev, int16_t iq_control); /* MG/MF/MH */
int motor_lk_single_speed_control(const struct device *dev, float target_speed_control,
				  int16_t iq_control);
void motor_lk_single_multi_turn_position_control_1(const struct device *dev, float target_angle);
void motor_lk_single_multi_turn_position_control_2(const struct device *dev, float target_angle,
						  float target_max_speed);
void motor_lk_single_single_turn_position_control_1(const struct device *dev, bool spin_direction,
						   float target_angle);
void motor_lk_single_single_turn_position_control_2(const struct device *dev, bool spin_direction,
						   float target_angle, float target_max_speed);
void motor_lk_single_incremental_position_control_1(const struct device *dev,
						   float target_angle_increment);
void motor_lk_single_incremental_position_control_2(const struct device *dev,
						   float target_angle_increment, float target_max_speed);

int motor_lk_multi_speed_control(const struct device *dev, float target_speed_value);
/* 角度参数以输出轴的 0.01° 为单位，驱动乘以减速比后按协议范围限幅。 */
int motor_lk_multi_position_control(const struct device *dev, float target_angle_value);
int motor_lk_multi_mixed_control(const struct device *dev, uint16_t motor_command);

#ifdef __cplusplus
}
#endif

#endif /* __BREEZE_DRIVERS_BLDCM_LK_H__ */
