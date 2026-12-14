/**
 * @file bldcm.h
 * @author Sassinak, vix_hentx (w1084349470@outlook.com)
 * @brief 无刷直流 电机驱动
 * @note 此处提供统一电机驱动模型, 统一都进行减速比等等参数的转换, 而电机特化驱动中尊重手册, 通常不换算
 * @version 0.1
 * @date 2026-12-09
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#ifndef __BREEZE_DRIVERS_BLDCM_H__
#define __BREEZE_DRIVERS_BLDCM_H__

#include <zephyr/device.h>
#include <stdbool.h>
#include <stdint.h>

#define MOTOR_DT_GEAR_RATIO(inst) \
    ((float)DT_INST_PROP(inst, gear_ratio_numerator) / \
     (float)DT_INST_PROP(inst, gear_ratio_denominator))

#define MOTOR_DT_GEAR_RATIO_ASSERT(inst) \
    BUILD_ASSERT((int32_t)DT_INST_PROP(inst, gear_ratio_numerator) > 0 && \
                 (int32_t)DT_INST_PROP(inst, gear_ratio_denominator) > 0, \
                 "Gear ratio numerator and denominator must be positive")

#ifdef __cplusplus
extern "C"
{
#endif

    typedef struct motor_heartbeat_status
    {
        uint64_t heartbeat_timestamp; // 心跳时间戳，单位 ms（系统运行时间）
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
        float velocity;             // 电机侧实际角速度，单位degree/s。
        float position;             // 电机侧实际位置，单位degree。
        float torque;              // 实际扭矩，单位nm。
    } motor_dm_rx_data_t;

    typedef struct motor_rx_data
    {
        int16_t speed;              // 协议原始速度值；单位和轴侧由电机协议决定
        int32_t encoder;            // 协议原始编码器值
        int16_t iq;                 // 协议原始电流或扭矩码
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
        MOTOR_CAP_IMPEDANCE = 1u << 3,
    } motor_capability_mask_t;

    typedef enum motor_angle_reference {
        MOTOR_ANGLE_FROM_FIRST_SAMPLE, // 首帧为零；离线期间的位移不计入
        MOTOR_ANGLE_DEVICE_ZERO,       // 相对于设备自身的零点
    } motor_angle_reference_t;

    typedef enum motor_position_kind {
        MOTOR_POSITION_UNAVAILABLE,
        MOTOR_POSITION_UNSPECIFIED, // 接口可用，固件的周期等价性未知
        MOTOR_POSITION_LINEAR,      // 保留范围内的完整目标，包括圈数
        MOTOR_POSITION_PERIODIC,    // 调用方提供 [origin_deg, origin_deg + period_deg) 内的目标
    } motor_position_kind_t;

    /** 当前模式下通用 setter 的原生坐标。所有支持的位置命令均以设备零点为基准。 */
    typedef struct motor_position_domain {
        motor_position_kind_t kind;
        float period_deg; // 周期和区间起点仅在 PERIODIC 时有效，均为输出轴度数
        float origin_deg;
    } motor_position_domain_t;

    typedef struct motor_config
    {
        uint16_t encoder_cpr; // 电机转子每圈编码器计数
        float gear_ratio; // 电机转速 / 输出轴转速
        float position_min; // 输出轴位置，degree
        float position_max; // 输出轴位置，degree
        float speed_min; // 输出轴角速度，degree/s
        float speed_max; // 输出轴角速度，degree/s
        float torque_min; // 输出轴扭矩，N·m
        float torque_max; // 输出轴扭矩，N·m
        motor_angle_reference_t angle_reference; // get_report().angle 的零点
        motor_position_domain_t position_command;  // motor_set_position()
        motor_position_domain_t impedance_position; // motor_set_impedance().position
        float encoder_period_deg; // 非零时 native_angle 的范围为 [0, encoder_period_deg)，单位为输出轴度
    } motor_config_t;

    typedef enum motor_report_valid_mask
    {
        MOTOR_REPORT_VALID_ANGLE = 1u << 0,
        MOTOR_REPORT_VALID_SPEED = 1u << 1,
        MOTOR_REPORT_VALID_TORQUE = 1u << 2,
        MOTOR_REPORT_VALID_TEMPERATURE = 1u << 3,
    } motor_report_valid_mask_t;

    /** 有效角度样本的标识，与 angle 同一快照。重复读取不会推进这些字段。 */
    typedef struct motor_angle_sample {
        uint64_t timestamp_ms; // 驱动处理该反馈帧时的系统 uptime，毫秒
        uint32_t sequence; // 每个已接收的角度样本递增，按 uint32_t 回绕
        uint32_t epoch; // 首帧为 1，角度采样超时或已知编码器基准中断后递增；0 表示无基准
    } motor_angle_sample_t;

    typedef struct motor_report
    {
        float angle; // 输出轴角度，degree
        float native_angle; // 同帧原生位置折算为输出轴度：编码器相位或设备位置，由 VALID_ANGLE 标记
        motor_angle_sample_t angle_sample; // VALID_ANGLE 表示样本新鲜；跨 epoch 的差值不代表位移
        float speed; // 有符号输出轴角速度，degree/s；角度和速度同时有效时来自同一帧
        float torque; // 输出轴扭矩，N·m
        int16_t temp; // 温度，°C
        uint32_t valid_mask;
    } motor_report_t;

    /** Output-shaft impedance command in SI units. */
    typedef struct motor_impedance_command {
        float position; // 输出轴目标位置，degree
        float velocity; // 输出轴目标角速度，degree/s
        float kp; // N·m/degree
        float kd; // N·m/(degree/s)
        float torque_ff; // 输出轴前馈扭矩，N·m
    } motor_impedance_command_t;

    typedef struct motor_status
    {
        bool online;
        bool feedback_valid;
        bool tx_error;
        bool rx_error;
        int last_error;
        int control_error;
        uint32_t feedback_valid_mask; // MOTOR_REPORT_VALID_*，与通用反馈字段一致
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
        motor_angle_sample_t angle_sample;
    } motor_data_t;

    /**
     * @typedef motor_api_get_rx_data
     * @brief get motor receive data pointer
     *
     */
    typedef int (*motor_api_get_rx_data)(const struct device *dev, motor_rx_data_t *rx);

    /**
     * @typedef motor_api_is_online
     * @brief application/middleware get motor heartbeat status
     *
     */
    typedef int (*motor_api_is_online)(const struct device *dev);

    typedef int (*motor_api_clear_error)(const struct device *dev);

    typedef int (*motor_api_disable)(const struct device *dev);

    typedef int (*motor_api_enable)(const struct device *dev);

    typedef int (*motor_api_stop)(const struct device *dev);
    typedef const motor_config_t *(*motor_api_get_config)(const struct device *dev);
    typedef uint32_t (*motor_api_get_capabilities)(const struct device *dev);
    typedef int (*motor_api_set_torque)(const struct device *dev, float torque);
    typedef int (*motor_api_set_speed)(const struct device *dev, float speed);
    typedef int (*motor_api_set_position)(const struct device *dev, float position);
    typedef int (*motor_api_set_impedance)(const struct device *dev, const motor_impedance_command_t *command);
    typedef void (*motor_api_get_report)(const struct device *dev, motor_report_t *report);
    typedef void (*motor_api_get_status)(const struct device *dev, motor_status_t *status);

    typedef struct motor_driver_api_t
    {
        motor_api_get_rx_data get_rx_data;
        motor_api_is_online is_online;
        motor_api_clear_error clear_error;
        motor_api_disable disable;
        motor_api_enable enable;
        motor_api_stop stop;
        motor_api_get_config get_config;
        motor_api_get_capabilities get_capabilities;
        motor_api_set_torque set_torque;
        motor_api_set_speed set_speed;
        motor_api_set_position set_position;
        motor_api_set_impedance set_impedance;
        motor_api_get_report get_report;
        motor_api_get_status get_status;
    } motor_driver_api_t;

    /* 调用方须传入有效的电机设备（含 dev->api）和非空输出指针。 */
    static inline int motor_is_online(const struct device *dev)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if (api->is_online == NULL) {
            return -ENOSYS;
        }
        return api->is_online(dev);
    }

    static inline int motor_get_rx_data(const struct device *dev, motor_rx_data_t *rx)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if (api->get_rx_data == NULL) {
            return -ENOSYS;
        }
        return api->get_rx_data(dev, rx);
    }

    static inline int motor_clear_error(const struct device *dev)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if (api->clear_error == NULL) {
            return -ENOSYS;
        }
        return api->clear_error(dev);
    }

    static inline int motor_disable(const struct device *dev)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if (api->disable == NULL) {
            return -ENOSYS;
        }
        return api->disable(dev);
    }

    static inline int motor_enable(const struct device *dev)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if (api->enable == NULL) {
            return -ENOSYS;
        }
        return api->enable(dev);
    }

    static inline int motor_stop(const struct device *dev)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if (api->stop == NULL) {
            return -ENOSYS;
        }
        return api->stop(dev);
    }

    static inline const motor_config_t *motor_get_config(const struct device *dev)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if (api->get_config == NULL) {
            return NULL;
        }
        return api->get_config(dev);
    }

    static inline uint32_t motor_get_capabilities(const struct device *dev)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if (api->get_capabilities == NULL) {
            return 0;
        }
        return api->get_capabilities(dev);
    }

    static inline int motor_set_torque(const struct device *dev, float torque)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if (api->set_torque == NULL) {
            return -ENOSYS;
        }
        return api->set_torque(dev, torque);
    }

    static inline int motor_set_speed(const struct device *dev, float speed)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if (api->set_speed == NULL) {
            return -ENOSYS;
        }
        return api->set_speed(dev, speed);
    }

    static inline int motor_set_position(const struct device *dev, float position)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if (api->set_position == NULL) {
            return -ENOSYS;
        }
        return api->set_position(dev, position);
    }

    static inline int motor_set_impedance(const struct device *dev, const motor_impedance_command_t *command)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if (api->set_impedance == NULL) {
            return -ENOSYS;
        }
        return api->set_impedance(dev, command);
    }

    static inline void motor_get_report(const struct device *dev, motor_report_t *report)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if (api->get_report == NULL) {
            report->valid_mask = 0U;
            return;
        }
        api->get_report(dev, report);
    }

    static inline void motor_get_status(const struct device *dev, motor_status_t *status)
    {
        const struct motor_driver_api_t *api = (const struct motor_driver_api_t *)dev->api;
        if (api->get_status == NULL) {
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
        motor_report_t report;
        if (status->online) {
            motor_get_report(dev, &report);
        }
        status->feedback_valid_mask = status->online ? report.valid_mask : 0U;
        status->feedback_valid = status->feedback_valid_mask != 0U;
    }


#ifdef __cplusplus
}
#endif

#endif /* __BREEZE_DRIVERS_BLDCM_H__ */
