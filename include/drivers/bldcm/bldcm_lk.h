#ifndef __BREEZE_DRIVERS_BLDCM_LK_H__
#define __BREEZE_DRIVERS_BLDCM_LK_H__

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>
#include "bldcm.h"
#ifdef __cplusplus
extern "C"
{
#endif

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
	int32_t speed_limit;
	int32_t angle_limit;
	int32_t current_ramp;
	int32_t speed_ramp;
} motor_lk_control_param_t;

typedef struct motor_lk_encoder {
	uint16_t encoder;
	uint16_t encoder_raw;
	uint16_t encoder_offset;
} motor_lk_encoder_t;

typedef struct motor_lk_single_data {
	motor_lk_control_param_t control_param;
	motor_lk_encoder_t encoder_data;
    int64_t motor_angle;                 // 累计电机角度，单位0.01°/LSB
    uint32_t single_turn_angle;               // 单圈电机角度值，数值范围0~36000*减速比-1，单位0.01°/LSB
} motor_lk_single_data_t;

typedef const motor_lk_single_data_t *(*motor_lk_get_single_data)(const struct device *dev);

typedef int (*motor_lk_wparam_anglepid)(const struct device *dev, int16_t angle_kp, int16_t angle_ki, int16_t angle_kd);

typedef int (*motor_lk_wparam_speedpid)(const struct device *dev, int16_t speed_kp, int16_t speed_ki, int16_t speed_kd);

typedef int (*motor_lk_wparam_currentpid)(const struct device *dev, int16_t current_kp, int16_t current_ki, int16_t current_kd);

typedef int (*motor_lk_wparam_torquelimit)(const struct device *dev, int16_t torque_limit);

typedef int (*motor_lk_wparam_speedlimit)(const struct device *dev, int32_t speed_limit);

typedef int (*motor_lk_wparam_anglelimit)(const struct device *dev, int32_t angle_limit);

typedef int (*motor_lk_wparam_currentramp)(const struct device *dev, int32_t current_ramp);

typedef int (*motor_lk_wparam_speedramp)(const struct device *dev, int32_t speed_ramp);

/**
 * @brief 开环控制，仅在MS上可用
 *
 * @param power_control
 * @param frame
 * @param config
 * @return int
 */
typedef int (*motor_lk_single_openloop_control)(const struct device *dev, int16_t power_control);


/**
 * @brief 单电机的转矩闭环控制命令，仅在MF，MH，MG上可用，
 *        对应的MF电机实际转矩电流是-16.5A~16.5A，MG电机实际转矩电流是-33A~33A
 *
 * @param iq_control
 * @param frame
 * @return int
 */
typedef int (*motor_lk_single_closedloop_control)(const struct device *dev, int16_t iq_control);

/**
 * @brief 速度闭环控制，带有力矩限制，speed_control受上位机限制，反馈和读取电机状态2一致(仅命令字节data[0]不同)
 *
 * @param speed_control
 * @param iq_control
 * @param frame
 * @return int
 */
typedef int (*motor_lk_single_speedctrl)(const struct device *dev, double target_speed_control, int16_t iq_control);

/**
 * @brief 多圈位置闭环控制命令1，对应实际位置为0.01degree/LSB,也就是36000代表360°
 *        受上位机的速度，位置等最大值限制。反馈和读取电机状态2一致(仅命令字节data[0]不同)
 * @param angle_control
 * @param frame
 * @return int
 */
typedef int (*motor_lk_single_mulposctrl1)(const struct device *dev, double target_angle);

/**
 * @brief 多圈位置闭环控制命令2，带有速度限制，对应实际位置为0.01degree/LSB,也就是36000代表360°，
 *        最大转速对应实际转速1dps/LSB,也就是360代表360dps
 *        受上位机的速度，位置等最大值限制。反馈和读取电机状态2一致(仅命令字节data[0]不同)
 *
 * @param angle_control
 * @param max_speed
 * @param frame
 * @return int
 */
typedef int (*motor_lk_single_mulposctrl2)(const struct device *dev, double target_angle, double target_max_speed);

/*
 * @brief 单圈位置闭环控制命令1，对应实际位置为0.01degree/LSB,也就是36000代表360°，带有转向参数。
 *
 * @param spin_direction
 * @param angle_control
 * @param frame
 * @return int
 */
typedef int (*motor_lk_single_sigposctrl1)(const struct device *dev, bool spin_direction, double target_angle);

/**
 * @brief 单圈位置闭环控制命令2，对应实际位置为0.01degree/LSB,也就是36000代表360°，带有转向参数和速度限制。
 *
 * @param spin_direction
 * @param angle_control
 * @param max_speed
 * @param frame
 * @return int
 */
typedef int (*motor_lk_single_sigposctrl2)(const struct device *dev, bool spin_direction, double target_angle, double target_max_speed);

/**
 * @brief 增量位置闭环控制命令1，对应实际增量位置为0.01degree/LSB,也就是36000代表360°
 *
 * @param angle_increment
 * @param frame
 * @return int
 */
typedef int (*motor_lk_single_increposctrl1)(const struct device *dev, double target_angle_increment);

/**
 * @brief 增量位置闭环控制命令2，对应实际增量位置为0.01degree/LSB,也就是36000代表360°，带有速度限制
 *
 * @param angle_increment
 * @param max_speed
 * @param frame
 * @return int
 */
typedef int (*motor_lk_single_increposctrl2)(const struct device *dev, double target_angle_increment, double target_max_speed);

/**
 * @brief 多电机的速度控制命令，speed_value的范围是-32768 ~ 32767dps，分辨率是1dps/LSB
 * 
 * @param dev 
 * @param speed_value 
 * @return int 
 */
typedef int (*motor_lk_multi_speedctrl)(const struct device *dev, double target_speed_value);

/**
 * @brief 多电机的位置控制命令，angle_value的范围是-32768 ~ 32767dps，分辨率是0.01degree/LSB，也就是36000代表360°，
 * 
 * @param dev 
 * @param angle_value 
 * @return int 
 */
typedef int (*motor_lk_multi_positctrl)(const struct device *dev, double target_angle_value);

/**
 * @brief 多电机下的混合命令，motor_command就是单电机下的控制命令
          支持0x9A,0x9B,0x9C,0x80,0x88,0x81。其他暂不支持
 * 
 * @param dev 
 * @param motor_command 
 * @return int 
 */
typedef int (*motor_lk_multi_mixctrl)(const struct device *dev, uint16_t motor_command);

struct lk_special_api
{
    motor_lk_get_single_data get_single_motor_data;
    motor_lk_wparam_anglepid write_parameter_anglepid;
    motor_lk_wparam_speedpid write_parameter_speedpid;
    motor_lk_wparam_currentpid write_parameter_currentpid;
    motor_lk_wparam_torquelimit write_parameter_torquelimit;
    motor_lk_wparam_speedlimit write_parameter_speedlimit;
    motor_lk_wparam_anglelimit write_parameter_anglelimit;
    motor_lk_wparam_currentramp write_parameter_currentramp;
    motor_lk_wparam_speedramp write_parameter_speedramp;
    motor_lk_single_openloop_control single_open_loop_control;
    motor_lk_single_closedloop_control single_torque_control;
    motor_lk_single_speedctrl single_speed_control;
    motor_lk_single_mulposctrl1 single_multi_turn_position_control_1;
    motor_lk_single_mulposctrl2 single_multi_turn_position_control_2;
    motor_lk_single_sigposctrl1 single_single_turn_position_control_1;
    motor_lk_single_sigposctrl2 single_single_turn_position_control_2;
    motor_lk_single_increposctrl1 single_incremental_position_control_1;
    motor_lk_single_increposctrl2 single_incremental_position_control_2;
    motor_lk_multi_speedctrl multi_speed_control;
    motor_lk_multi_positctrl multi_position_control;
    motor_lk_multi_mixctrl multi_mixed_control;
};


/*-----------------------------------------------------------------------lk special API------------------------------------------------*/    
    /**
     * @brief 获取瓴控电机单电机模式下的特有数据
     * 
     * @param dev 
     * @return const motor_lk_single_data_t* 
     */
    static inline const motor_lk_single_data_t *get_single_motor_data(const struct device *dev)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->get_single_motor_data == NULL) {
            return NULL;
        }
        return api->lk_api->get_single_motor_data(dev);
    }

    static inline int write_parameter_anglepid(const struct device *dev, int16_t angle_kp, int16_t angle_ki, int16_t angle_kd)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->write_parameter_anglepid == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->write_parameter_anglepid(dev, angle_kp, angle_ki, angle_kd);
    }

    static inline int write_parameter_speedpid(const struct device *dev, int16_t speed_kp, int16_t speed_ki, int16_t speed_kd)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->write_parameter_speedpid == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->write_parameter_speedpid(dev, speed_kp, speed_ki, speed_kd);
    }

    static inline int write_parameter_currentpid(const struct device *dev, int16_t current_kp, int16_t current_ki, int16_t current_kd)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->write_parameter_currentpid == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->write_parameter_currentpid(dev, current_kp, current_ki, current_kd);
    }

    static inline int write_parameter_torquelimit(const struct device *dev, int16_t torque_limit)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->write_parameter_torquelimit == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->write_parameter_torquelimit(dev, torque_limit);
    }

    static inline int write_parameter_speedlimit(const struct device *dev, int32_t speed_limit)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->write_parameter_speedlimit == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->write_parameter_speedlimit(dev, speed_limit);
    }

    static inline int write_parameter_anglelimit(const struct device *dev, int32_t angle_limit)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->write_parameter_anglelimit == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->write_parameter_anglelimit(dev, angle_limit);
    }

    static inline int write_parameter_currentramp(const struct device *dev, int32_t current_ramp)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->write_parameter_currentramp == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->write_parameter_currentramp(dev, current_ramp);
    }


    static inline int write_parameter_speedramp(const struct device *dev, int32_t speed_ramp)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->write_parameter_speedramp == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->write_parameter_speedramp(dev, speed_ramp);
    }

    static inline int single_open_loop_control(const struct device *dev, int16_t power_control)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->single_open_loop_control == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->single_open_loop_control(dev, power_control);
    }

    static inline int single_torque_control(const struct device *dev, int16_t iq_control)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->single_torque_control == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->single_torque_control(dev, iq_control);
    }

    static inline int single_speed_control(const struct device *dev, double target_speed_control, int16_t iq_control)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->single_speed_control == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->single_speed_control(dev, target_speed_control, iq_control);
    }

    static inline int single_multi_turn_position_control_1(const struct device *dev, double target_angle)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->single_multi_turn_position_control_1 == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->single_multi_turn_position_control_1(dev, target_angle);
    }

    static inline int single_multi_turn_position_control_2(const struct device *dev, double target_angle, double target_max_speed)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->single_multi_turn_position_control_2 == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->single_multi_turn_position_control_2(dev, target_angle, target_max_speed);
    }

    static inline int single_single_turn_position_control_1(const struct device *dev, bool direction, double target_angle)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->single_single_turn_position_control_1 == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->single_single_turn_position_control_1(dev, direction, target_angle);
    }

    static inline int single_single_turn_position_control_2(const struct device *dev, bool spin_direction, double target_angle, double target_max_speed)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->single_single_turn_position_control_2 == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->single_single_turn_position_control_2(dev, spin_direction, target_angle, target_max_speed);
    }

    static inline int single_incremental_position_control_1(const struct device *dev, double target_angle_increment)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->single_incremental_position_control_1 == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->single_incremental_position_control_1(dev, target_angle_increment);
    }

    static inline int single_incremental_position_control_2(const struct device *dev,double target_angle_increment, double target_max_speed)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->single_incremental_position_control_2 == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->single_incremental_position_control_2(dev, target_angle_increment, target_max_speed);
    }

    static inline int multi_speed_control(const struct device *dev, int16_t speed_value)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->multi_speed_control == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->multi_speed_control(dev, speed_value);
    }

    static inline int multi_position_control(const struct device *dev, int32_t angle_value)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->multi_position_control == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->multi_position_control(dev, angle_value);
    }

    static inline int multi_mixed_control(const struct device *dev, uint16_t cmd)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
            if(!api || api->lk_api == NULL || api->lk_api->multi_mixed_control == NULL) {
            return -ENOSYS;
        }
        return api->lk_api->multi_mixed_control(dev, cmd);
    }
#ifdef __cplusplus
}
#endif

#endif /* __BREEZE_DRIVERS_BLDCM_LK_H__ */