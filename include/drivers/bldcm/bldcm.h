#ifndef __BREEZE_DRIVERS_BLDCM_H__
#define __BREEZE_DRIVERS_BLDCM_H__

#include <zephyr/device.h>
#include <math.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    typedef struct motor_heartbeat_status
    {
        uint64_t heartbeat_timestamp; // 心跳时间戳，单位 ms（系统运行时间）
        // uint64_t probe_tick;     // 心跳探测时间戳
        bool is_alive;           // 心跳状态
    } motor_heartbeat_status_t;

    typedef struct motor_register_data
    {
        uint16_t register_address;      // 寄存器地址
        uint16_t can_id;         // 设备的can ID
        uint8_t data[4];        // 寄存器数据
    } motor_register_data_t;

    typedef struct motor_dji_m3508_rx_data
    {
        int16_t temp; // 温度，°C
    } motor_dji_m3508_rx_data_t;

    typedef struct motor_dji_m6020_rx_data
    {
        int16_t temp; // 温度，°C
    } motor_dji_m6020_rx_data_t;

    typedef struct motor_lk_rx_data
    {
        int8_t temp; // 温度，°C
        int16_t bus_volt; // 母线电压，0.01 V/LSB
        int16_t bus_current; // 母线电流，0.01 A/LSB
        int16_t power;
        int16_t phase_a_current;
        int16_t phase_b_current;
        int16_t phase_c_current;
        uint8_t motor_state;         // 电机状态：0x00-电机处于开启状态, 0x10-电机处于关闭状态
        uint8_t error_state;         // 电机错误状态：0x00-无错误, 0x01-低压, 0x02-过压, 0x04-驱动过温,
                                    // 0x08-电机过温, 0x10-电机过流, 0x20-短路, 0x40-堵转, 0x80-信号丢失
        uint8_t hold_brake_state;     // 抱闸器状态：0x00-抱闸器启动, 0x01-抱闸器释放
    } motor_lk_rx_data_t;

    typedef struct motor_dm_rx_data
    {
        uint8_t error_state;           // 错误状态：0x00-失能, 0x01-使能, 0x08-超压, 0x09-欠压, 0x0A-过流, 0x0B-MOS过温, 0x0C-电机过温, 0x0D-通信异常, 0x0E-过载
        uint8_t mos_temp; // MOS 温度，°C
        uint8_t motor_temp; // 电机温度，°C
        float velocity;             // 实际速度，单位rad/s。
        float position;             // 实际位置，单位rad。
        float torque;              // 实际扭矩，单位nm。
    } motor_dm_rx_data_t;

    typedef struct motor_rx_data
    {
        int16_t speed;              // 速度值
        int32_t encoder;            // 编码器原始值
        int16_t iq;                 // 扭矩电流值
        uint32_t valid_mask;        // 有效数据掩码
        union {
            motor_dji_m3508_rx_data_t m3508;
            motor_dji_m6020_rx_data_t m6020;
            motor_lk_rx_data_t lk;
            motor_dm_rx_data_t dm;
        } specific_data;         // 不同电机类型的特有数据
    } motor_rx_data_t;

    typedef enum motor_rx_valid_mask
    {
        MOTOR_RX_VALID_TORQUE_CURRENT       = 1u << 0,
        MOTOR_RX_VALID_SPEED    = 1u << 1,
        MOTOR_RX_VALID_ENCODER  = 1u << 2,
        MOTOR_RX_TYPE_DJI_3508          = 1u << 3,
        MOTOR_RX_TYPE_DJI_6020          = 1u << 4,
        MOTOR_RX_TYPE_LK                = 1u << 5,
        MOTOR_RX_TYPE_DM                = 1u << 6,
    } motor_rx_valid_mask_t;

    typedef enum motor_capability_mask
    {
        MOTOR_CAP_TORQUE = 1u << 0,
        MOTOR_CAP_SPEED = 1u << 1,
        MOTOR_CAP_POSITION = 1u << 2,
    } motor_capability_mask_t;

    typedef struct motor_config
    {
        uint16_t encoder_cpr; // 电机转子每圈编码器计数
        uint8_t gear_ratio; // 电机转速 / 输出轴转速
        float position_min; // 输出轴位置，度
        float position_max; // 输出轴位置，度
        float speed_min; // 输出轴转速，rpm
        float speed_max; // 输出轴转速，rpm
        float torque_min; // 输出轴扭矩，N·m
        float torque_max; // 输出轴扭矩，N·m
    } motor_config_t;

    typedef enum motor_report_valid_mask
    {
        MOTOR_REPORT_VALID_ANGLE = 1u << 0,
        MOTOR_REPORT_VALID_SPEED = 1u << 1,
        MOTOR_REPORT_VALID_TORQUE = 1u << 2,
        MOTOR_REPORT_VALID_TEMPERATURE = 1u << 3,
    } motor_report_valid_mask_t;

    typedef struct motor_report
    {
        float angle; // 输出轴角度，度
        float speed; // 输出轴转速，rpm
        float torque; // 输出轴扭矩，N·m
        int16_t temp; // 温度，°C
        uint32_t valid_mask;
    } motor_report_t;

    typedef struct motor_status
    {
        bool online;
        bool feedback_valid;
        bool tx_error;
        bool rx_error;
        int last_error;
        int control_error;
        uint32_t feedback_valid_mask;
        uint32_t rx_error_count;
        uint32_t tx_error_count;
    } motor_status_t;

    /**
     * @brief 掩码判断接收数据字段是否有效
     *
     * @param rx
     * @param mask
     * @return true
     * @return false
     */
    static inline bool motor_rx_has(const motor_rx_data_t *rx, uint32_t mask)
    {
        return (rx != NULL) && ((rx->valid_mask & mask) == mask);
    }

    typedef struct motor_data
    {
        uint8_t tx_data[8];
        motor_rx_data_t rx_data;
        motor_heartbeat_status_t heartbeat_status;
        void *interface_ptr;                            // 指向具体接口的指针
    } motor_data_t;

    /**
     * @typedef motor_api_register
     * @brief Callback API for register a motor device.
     *
     */
    typedef int (*motor_api_register)(const struct device *dev);


    /**
     * @typedef motor_api_get_rx_data
     * @brief get motor receive data pointer
     *
     */
    typedef int (*motor_api_get_rx_data)(const struct device *dev, motor_rx_data_t *rx);

    typedef int (*motor_api_set_torque_current)(const struct device *dev, int16_t bus_current);

    /**
     * @typedef motor_api_is_online
     * @brief application/middleware get motor heartbeat status
     *
     */
    typedef int (*motor_api_is_online)(const struct device *dev);

    typedef int (*motor_api_change_tx_freq)(const struct device *dev, uint16_t new_freq);

    typedef int (*motor_api_clear_error)(const struct device *dev);

    typedef int (*motor_api_disable)(const struct device *dev);

    typedef int (*motor_api_enable)(const struct device *dev);

    typedef int (*motor_api_stop)(const struct device *dev);
    typedef const motor_config_t *(*motor_api_get_config)(const struct device *dev);
    typedef uint32_t (*motor_api_get_capabilities)(const struct device *dev);
    typedef int (*motor_api_set_torque)(const struct device *dev, float torque);
    typedef int (*motor_api_set_speed)(const struct device *dev, float speed);
    typedef int (*motor_api_set_position)(const struct device *dev, float position);
    typedef void (*motor_api_get_report)(const struct device *dev, motor_report_t *report);
    typedef void (*motor_api_get_status)(const struct device *dev, motor_status_t *status);

    typedef struct lk_special_api lk_special_api_t;
    typedef struct dm_special_api dm_special_api_t;
    typedef struct motor_driver_api_t
    {
        motor_api_register motor_register;
        motor_api_get_rx_data get_rx_data;
        motor_api_change_tx_freq change_tx_freq;
        motor_api_is_online is_online;
        motor_api_set_torque_current set_torque_current;
        motor_api_clear_error clear_error;
        motor_api_disable disable;
        motor_api_enable enable;
        motor_api_stop stop;
        motor_api_get_config get_config;
        motor_api_get_capabilities get_capabilities;
        motor_api_set_torque set_torque;
        motor_api_set_speed set_speed;
        motor_api_set_position set_position;
        motor_api_get_report get_report;
        motor_api_get_status get_status;
        union{
            const lk_special_api_t *lk_api;
            const dm_special_api_t *dm_api;
        };
    } motor_driver_api_t;

    static inline int motor_register(const struct device *dev)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || api->motor_register == NULL) {
            return -ENOSYS;
        }
        return api->motor_register(dev);
    }

    static inline int motor_is_online(const struct device *dev)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || api->is_online == NULL) {
            return -ENOSYS;
        }
        return api->is_online(dev);
    }

    static inline int motor_get_rx_data(const struct device *dev, motor_rx_data_t *rx)
    {
        if (dev == NULL || rx == NULL) {
            return -EINVAL;
        }
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || api->get_rx_data == NULL) {
            return -ENOSYS;
        }
        return api->get_rx_data(dev, rx);
    }

    static inline int motor_set_torque_current(const struct device *dev, int16_t bus_current)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || api->set_torque_current == NULL) {
            return -ENOSYS;
        }
        return api->set_torque_current(dev, bus_current);
    }

    static inline int motor_change_tx_freq(const struct device *dev, uint16_t new_freq)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || api->change_tx_freq == NULL) {
            return -ENOSYS;
        }
        return api->change_tx_freq(dev, new_freq);
    }

    static inline int motor_clear_error(const struct device *dev)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || api->clear_error == NULL) {
            return -ENOSYS;
        }
        return api->clear_error(dev);
    }

    static inline int motor_disable(const struct device *dev)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || api->disable == NULL) {
            return -ENOSYS;
        }
        return api->disable(dev);
    }

    static inline int motor_enable(const struct device *dev)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || api->enable == NULL) {
            return -ENOSYS;
        }
        return api->enable(dev);
    }

    static inline int motor_stop(const struct device *dev)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || api->stop == NULL) {
            return -ENOSYS;
        }
        return api->stop(dev);
    }

    static inline const motor_config_t *motor_get_config(const struct device *dev)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || !api->get_config) {
            return NULL;
        }
        return api->get_config(dev);
    }

    static inline uint32_t motor_get_capabilities(const struct device *dev)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || !api->get_capabilities) {
            return 0;
        }
        return api->get_capabilities(dev);
    }

    static inline int motor_set_torque(const struct device *dev, float torque)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || !api->set_torque) {
            return -ENOSYS;
        }
        return api->set_torque(dev, torque);
    }

    static inline int motor_set_speed(const struct device *dev, float speed)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || !api->set_speed) {
            return -ENOSYS;
        }
        return api->set_speed(dev, speed);
    }

    static inline int motor_set_position(const struct device *dev, float position)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || !api->set_position) {
            return -ENOSYS;
        }
        return api->set_position(dev, position);
    }

    static inline void motor_get_report(const struct device *dev, motor_report_t *report)
    {
        __ASSERT(dev != NULL && report != NULL, "invalid motor report arguments");
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if (!api || !api->get_report) {
            report->valid_mask = 0U;
            return;
        }
        api->get_report(dev, report);
    }

    static inline void motor_get_status(const struct device *dev, motor_status_t *status)
    {
        if (dev == NULL || status == NULL) {
            return;
        }
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if (!api || api->get_status == NULL) {
            status->online = false;
            status->feedback_valid = false;
            status->tx_error = false;
            status->rx_error = false;
            status->last_error = -ENOSYS;
            status->control_error = -ENOSYS;
            status->feedback_valid_mask = 0U;
            status->rx_error_count = 0U;
            status->tx_error_count = 0U;
            return;
        }
        status->tx_error = false;
        status->rx_error = false;
        status->last_error = 0;
        status->control_error = 0;
        status->rx_error_count = 0U;
        status->tx_error_count = 0U;
        api->get_status(dev, status);
    }


#ifdef __cplusplus
}
#endif

#endif /* __BREEZE_DRIVERS_BLDCM_H__ */
