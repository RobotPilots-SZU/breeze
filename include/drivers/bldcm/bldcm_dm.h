#ifndef __BREEZE_DRIVERS_BLDCM_DM_H__
#define __BREEZE_DRIVERS_BLDCM_DM_H__

#include <stdint.h>
#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MOTOR_DM_TYPE_UNKNOWN,
    MOTOR_DM_TYPE_DM43,
    MOTOR_DM_TYPE_DM60,
    MOTOR_DM_TYPE_DM80,
    MOTOR_DM_TYPE_DM100,
} motor_dm_type_t;

typedef enum {
    MOTOR_DM_MODE_MULTI_TORQUE, ///< 多电机扭矩模式
    MOTOR_DM_MODE_MIT, ///< MIT模式
    MOTOR_DM_MODE_POSITION_SPEED, ///< 位置-速度模式 (位置模式)
    MOTOR_DM_MODE_SPEED, ///< 速度模式
} motor_dm_mode_t;

/**
 * @brief 达妙电机寄存器读
 * @param dev 电机设备指针
 * @param register_address 寄存器地址
 *
 */
int motor_dm_read_register(const struct device *dev, uint8_t register_address);
/**
 * @brief 达妙电机保存寄存器值
 * @param dev 电机设备指针
 * @param register_address 寄存器地址
 *
 */
int motor_dm_write_register(const struct device *dev, uint8_t register_address, uint32_t data);
/* 将寄存器数据保存到非易失性存储。 */
int motor_dm_store(const struct device *dev, uint8_t register_address);
/* 将当前位置保存为零点。 */
int motor_dm_save_zero_pos(const struct device *dev);

/* 更新对应控制模式的周期发送缓冲区，位置和速度使用电机端的 rad 和 rad/s。 */
void motor_dm_encode_mit_command(const struct device *dev, float pos, float vel,
                                float position_kp, float position_kd, float torque);
/* vel 为梯形速度曲线的最高速度。 */
void motor_dm_position_velocity_control(const struct device *dev, float pos, float vel);
void motor_dm_velocity_control(const struct device *dev, float vel);

#ifdef __cplusplus
}
#endif

#endif /* __BREEZE_DRIVERS_BLDCM_DM_H__ */
