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

    typedef struct smotor_heartbeat_status_t
    {
        uint64_t heartbeat_tick; // 心跳时间戳
        // uint64_t probe_tick;     // 心跳探测时间戳
        bool is_alive;           // 心跳状态
    } smotor_heartbeat_status_t;

    typedef struct rw_reg_t
    {
        uint16_t reg_addr;      // 寄存器地址
        uint16_t CANID;         // 设备的can ID
        uint8_t data[4];        // 寄存器数据
    } rw_reg_t;

    /* M2006特有的数据结构，暂时是空*/
    // typedef struct smotor_m2006_rxdata_t
    // {

    // } smotor_m2006_rxdata_t;

    /* M3508特有的数据结构*/
    typedef struct smotor_m3508_rxdata_t
    {
        int16_t temp;               // 电机温度值
    } smotor_m3508_rxdata_t;

    typedef struct smotor_m6020_rxdata_t
    {
        int16_t temp;               // 电机温度值
    } smotor_m6020_rxdata_t;

    typedef struct smotor_lk_rxdata_t
    {
        int8_t temp;                // 电机温度值 1°C/LSB
	    int16_t vol;                // 母线电压值 0.01V/LSB
        int16_t current;            // 母线电流值 0.01A/LSB
        int16_t power;              // 电机功率值，只在MS电机上存在 -1000~1000
        int16_t iA;                 // A相电流值，MS电机上不存在
        int16_t iB;                 // B相电流值，MS电机上不存在
        int16_t iC;                 // C相电流值，MS电机上不存在
        uint8_t motorState;         // 电机状态：0x00-电机处于开启状态, 0x10-电机处于关闭状态
        uint8_t errorState;         // 电机错误状态：0x00-无错误, 0x01-低压, 0x02-过压, 0x04-驱动过温,
                                    // 0x08-电机过温, 0x10-电机过流, 0x20-短路, 0x40-堵转, 0x80-信号丢失
        uint8_t holdBrakeState;     // 抱闸器状态：0x00-抱闸器启动, 0x01-抱闸器释放
    } smotor_lk_rxdata_t;

    typedef struct smotor_dm_rxdata_t
    {
        uint8_t errState;           // 错误状态：0x00-失能, 0x01-使能, 0x08-超压, 0x09-欠压, 0x0A-过流, 0x0B-MOS过温, 0x0C-电机过温, 0x0D-通信异常, 0x0E-过载
        uint8_t mos_temp;           // MOS温度
        uint8_t motor_temp;         // 电机温度
        float vel_real;             // 实际速度，单位rad/s。
        float pos_real;             // 实际位置，单位rad。
        float iq_real;              // 实际扭矩，单位nm。
    } smotor_dm_rxdata_t;

    typedef struct smotor_receive_data_t
    {
        int16_t speed;              // 速度值
        int32_t encoder;            // 编码器原始值
        int16_t iq;                 // 扭矩电流值
        uint32_t valid_mask;        // 有效数据掩码
        union {
            smotor_m3508_rxdata_t m3508;
            smotor_m6020_rxdata_t m6020;
            smotor_lk_rxdata_t lk;
            smotor_dm_rxdata_t dm;
            // smotor_m2006_rxdata_t m2006;
        } specific_data;         // 不同电机类型的特有数据
    } smotor_receive_data_t;

    typedef enum motor_rx_valid_t
    {
        MOTOR_RX_VALID_IQ       = 1u << 0,
        MOTOR_RX_VALID_SPEED    = 1u << 1,
        MOTOR_RX_VALID_ENCODER  = 1u << 2,
        MOTOR_DJI_3508          = 1u << 3,
        MOTOR_DJI_6020          = 1u << 4,
        MOTOR_LK                = 1u << 5,
        MOTOR_DM                = 1u << 6,
    } motor_rx_valid_t;

    typedef enum motor_capability_t
    {
        MOTOR_CAP_TORQUE = 1u << 0,
        MOTOR_CAP_SPEED = 1u << 1,
        MOTOR_CAP_POSITION = 1u << 2,
    } motor_capability_t;

    typedef struct motor_config_t
    {
        uint16_t encoder_counts_per_motor_rev;
        uint8_t transmission_ratio;
        float position_min_deg;
        float position_max_deg;
        float speed_min_rpm;
        float speed_max_rpm;
        float torque_min_nm;
        float torque_max_nm;
    } motor_config_t;

    typedef enum motor_report_valid_t
    {
        MOTOR_REPORT_VALID_ANGLE = 1u << 0,
        MOTOR_REPORT_VALID_SPEED = 1u << 1,
        MOTOR_REPORT_VALID_TORQUE = 1u << 2,
        MOTOR_REPORT_VALID_TEMPERATURE = 1u << 3,
    } motor_report_valid_t;

    typedef struct motor_report_t
    {
        float angle_deg;
        float speed_rpm;
        float torque_nm;
        int16_t temperature_c;
        uint32_t valid_mask;
    } motor_report_t;

    typedef struct motor_status_t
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
    static inline bool motor_rx_has(const smotor_receive_data_t *rx, uint32_t mask)
    {
        return (rx != NULL) && ((rx->valid_mask & mask) == mask);
    }

    typedef struct smotor_data_t
    {
        uint8_t tx_data[8];
        smotor_receive_data_t rx_data;
        smotor_heartbeat_status_t heartbeat_status;
        void *interface_ptr;                            // 指向具体接口的指针
    } smotor_data_t;

    /**
     * @typedef motor_api_register
     * @brief Callback API for register a motor device.
     *
     */
    typedef int (*motor_api_register)(const struct device *dev);


    /**
     * @typedef motor_api_get_rxdata
     * @brief get motor receive data pointer
     *
     */
    typedef int (*motor_api_get_rxdata)(const struct device *dev, smotor_receive_data_t *rx);

    typedef int (*motor_api_torque_control)(const struct device *dev, int16_t current);

    /**
     * @typedef motor_api_get_heartbeat_status
     * @brief application/middleware get motor heartbeat status
     *
     */
    typedef int (*motor_api_get_heartbeat_status)(const struct device *dev);

    typedef int (*motor_api_change_tx_feq)(const struct device *dev, uint16_t new_feq);

    typedef int (*motor_api_clear_error)(const struct device *dev);

    typedef int (*motor_api_disable)(const struct device *dev);

    typedef int (*motor_api_enable)(const struct device *dev);

    typedef int (*motor_api_stop)(const struct device *dev);
    typedef const motor_config_t *(*motor_api_get_config)(const struct device *dev);
    typedef uint32_t (*motor_api_get_capabilities)(const struct device *dev);
    typedef int (*motor_api_set_torque)(const struct device *dev, float torque_nm);
    typedef int (*motor_api_set_speed)(const struct device *dev, float speed_rpm);
    typedef int (*motor_api_set_position)(const struct device *dev, float position_deg);
    typedef void (*motor_api_get_report)(const struct device *dev, motor_report_t *report);
    typedef void (*motor_api_get_status)(const struct device *dev, motor_status_t *status);

    typedef struct lk_special_api lk_special_api_t;
    typedef struct dm_special_api dm_special_api_t;
    typedef struct motor_driver_api_t
    {
        motor_api_register register_motor;
        motor_api_get_rxdata get_rxdata;
        motor_api_change_tx_feq change_tx_feq;
        motor_api_get_heartbeat_status get_heartbeat_status;
        motor_api_torque_control torque_control;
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

    static inline int register_motor(const struct device *dev)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || api->register_motor == NULL) {
            return -ENOSYS;
        }
        return api->register_motor(dev);
    }

    static inline int get_motor_heartbeat_status(const struct device *dev)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || api->get_heartbeat_status == NULL) {
            return -ENOSYS;
        }
        return api->get_heartbeat_status(dev);
    }

    static inline int get_motor_rxdata(const struct device *dev, smotor_receive_data_t *rx)
    {
        if (dev == NULL || rx == NULL) {
            return -EINVAL;
        }
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || api->get_rxdata == NULL) {
            return -ENOSYS;
        }
        return api->get_rxdata(dev, rx);
    }

    static inline int motor_torque_control(const struct device *dev, int16_t current)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || api->torque_control == NULL) {
            return -ENOSYS;
        }
        return api->torque_control(dev, current);
    }

    static inline int motor_change_tx_feq(const struct device *dev, uint16_t new_feq)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || api->change_tx_feq == NULL) {
            return -ENOSYS;
        }
        return api->change_tx_feq(dev, new_feq);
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

    static inline int motor_set_torque(const struct device *dev, float torque_nm)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || !api->set_torque) {
            return -ENOSYS;
        }
        return api->set_torque(dev, torque_nm);
    }

    static inline int motor_set_speed(const struct device *dev, float speed_rpm)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || !api->set_speed) {
            return -ENOSYS;
        }
        return api->set_speed(dev, speed_rpm);
    }

    static inline int motor_set_position(const struct device *dev, float position_deg)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if(!api || !api->set_position) {
            return -ENOSYS;
        }
        return api->set_position(dev, position_deg);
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
