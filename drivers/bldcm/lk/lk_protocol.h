#ifndef LK_PROTOCOL_H
#define LK_PROTOCOL_H

#include <drivers/bldcm/bldcm.h>
#include <drivers/bldcm/bldcm_lk.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/sys/util.h>
#include <zephyr/sys/minmax.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/drivers/can.h>
#include <math.h>
#include <string.h>

#define LOG_LEVEL CONFIG_BLDCM_LOG_LEVEL
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(motor_lk_can);

#ifdef CONFIG_CAN_RX_MANAGER
#include <drivers/can_rx_manager.h>
#endif
#ifdef CONFIG_CAN_TX_MANAGER
#include <drivers/can_tx_manager.h>
#endif

#ifndef CONFIG_BLDCM_HEARTBEAT_OFFLINE_TIMEOUT_MS
#define CONFIG_BLDCM_HEARTBEAT_OFFLINE_TIMEOUT_MS 100
#endif
#ifndef CONFIG_BLDCM_HEARTBEAT_POLL_PERIOD_MS
#define CONFIG_BLDCM_HEARTBEAT_POLL_PERIOD_MS 10
#endif

#define MGMF_CURRENT_MAX 2000
#define MS_CURRENT_MAX 850
#define SPEEDVALUE_MAX 32768
#define POSITVALUE_MAX 32768

// 单电机控制模式ID定义，具体含义请参考电机协议文档
typedef enum {
	READ_MOTOR_STATE1 = 0x9A,
	READ_MOTOR_STATE2 = 0x9C,
	READ_MOTOR_STATE3 = 0x9D,
	READ_BRAKE_STATE = 0x8C,
	READ_CONTROL_PARAM = 0xC0,
	READ_ENCODER = 0x90,
	READ_MULTI_ENCODER = 0x92,
	READ_SINGLE_ENCODER = 0x94,
	SET_ENCODER_ZERO = 0x19,
	SET_ENCODER_SELF = 0x95, ///< 将当前位置设为零点（RAM，掉电失效）。
	WRITE_CONTROL_PARAM = 0xC1,
	CLEAR_MOTOR_ERROR = 0x9B,
	DISABLE_MOTOR = 0x80,
	ENABLE_MOTOR = 0x88,
	STOP_MOTOR = 0x81,
	OPEN_LOOP_CONTROL = 0xA0, // only in MS
	CLOSED_LOOP_CONTROL = 0xA1,
	CLOSED_SPEED_CONTROL = 0xA2,
	MULTI_POSITION_CONTROL1 = 0xA3,
	MULTI_POSITION_CONTROL2 = 0xA4,
	SINGLE_POSITION_CONTROL1 = 0xA5,
	SINGLE_POSITION_CONTROL2 = 0xA6,
	INCRE_POSITION_CONTROL1 = 0xA7,
	INCRE_POSITION_CONTROL2 = 0xA8,
} motor_lk_single_command_t;

// 多电机控制模式ID定义，具体含义请参考电机协议文档
typedef enum {
	TORQUE_CONTROL = 0x280,
	SPEED_CONTROL = 0x281,
	POSITION_CONTROL = 0x282,
	MIX_CONTROL = 0x288,
} motor_lk_multi_command_t;

/** @brief 判断命令字是否在 V2.35 广播混合命令的支持列表中。 */
static inline bool motor_lk_is_mixed_command(uint16_t command)
{
    switch (command) {
    case READ_MOTOR_STATE1:
    case CLEAR_MOTOR_ERROR:
    case READ_MOTOR_STATE2:
    case DISABLE_MOTOR:
    case ENABLE_MOTOR:
    case STOP_MOTOR:
        return true;
    default:
        return false;
    }
}

// 电机控制参数命令
typedef enum {
    ANGLE_PID_PARAM     = 0x0A,
    SPEED_PID_PARAM     = 0x0B,
    CURRENT_PID_PARAM   = 0x0C,
    TORQUE_LIMIT_PARAM  = 0x1E,
    SPEED_LIMIT_PARAM   = 0x20,
    ANGLE_LIMIT_PARAM   = 0x22,
    CURRENT_RAMP_PARAM  = 0x24,
    SPEED_RAMP_PARAM    = 0x26,
}motor_lk_control_parameter_t;

/*
 * motor-id: DTS string -> const char*
 * control-mode: DTS enum -> DT_ENUM_IDX
 */
typedef enum {
	MOTOR_LK_TYPE_UNKNOWN,
	MOTOR_LK_TYPE_MG,
	MOTOR_LK_TYPE_MF,
	MOTOR_LK_TYPE_MS,
	MOTOR_LK_TYPE_MH,
} motor_lk_type_t;

typedef enum {
	MOTOR_LK_MODE_MULTI_TORQUE, ///< 多电机扭矩
	MOTOR_LK_MODE_SINGLE_CONTROL, ///< 单电机控制
} motor_lk_control_mode_t;

/** @brief 瓴控设备配置，对应单电机协议 V2.36 和广播协议 V2.35。 */
typedef struct motor_lk_config_t {
	motor_config_t common;
	uint16_t tx_id; ///< 单电机命令 ID 或广播命令 ID（0x280/0x281/0x282/0x288）。
	uint16_t rx_id; ///< 反馈帧 ID。广播时为 0x140 + 节点 ID（1～4）。
	motor_lk_type_t motor_type;
	const char *motor_label;
	motor_lk_control_mode_t control_mode;
	float torque_per_current_unit; /* Motor-shaft N·m per protocol current unit. */
	const struct device *can_dev;
#if defined(CONFIG_CAN_RX_MANAGER)
	const struct device *rx_mgr; // 可选：接收管理器
#endif
#if defined(CONFIG_CAN_TX_MANAGER)
	const struct device *tx_mgr; // 可选：发送管理器
#endif
} motor_lk_config_t;

/** @brief 瓴控收发缓存、反馈超时和输出轴角度累计状态。 */
typedef struct motor_lk_data_t {
	motor_data_t motor_data;
	motor_lk_single_data_t *single_data;        // 单电机专用数据，仅在单电机控制模式下使用
	uint16_t last_encoder; ///< 上一有效角度帧的编码器计数。
    bool encoder_reset; ///< 收到设零回复，下一个角度样本重建基准。
	float accumulated_angle; ///< 由单圈编码器增量换算的累计输出轴角度，单位 °。
    uint16_t tx_freq;                            // 发送频率，单位Hz，0表示仅手动发送
    struct k_spinlock lock;                     // 保护 motor_data 的自旋锁，防止接收更新和心跳检测冲突

#if defined(CONFIG_BLDCM_HEARTBEAT_AUTOCHECK)
	const struct device *dev_self;   // 指向自身设备的指针，用于心跳自动检测
	struct k_work_delayable hb_work; // 心跳自动检测的延时工作
#endif
} motor_lk_data_t;


/*---------------------------------------------------lk_protocol----------------------------------------------------- */
/**
 * @brief 解码 V2.36 状态 1 的温度、母线电压（0.01 V/LSB）、母线电流（0.01 A/LSB）及状态字节。
 *
 * @param data	电机设备的接收结构体指针
 * @param frame	接收到的CAN帧指针
 */
static inline void motor_lk_read_state_1(motor_lk_data_t *data, const struct can_frame *frame)
{
	data->motor_data.rx_data.specific_data.lk.temp = (int8_t)(frame->data[1]);
	data->motor_data.rx_data.specific_data.lk.bus_volt = (int16_t)(frame->data[3] << 8 | frame->data[2]);
	data->motor_data.rx_data.specific_data.lk.bus_current = (int16_t)(frame->data[5] << 8 | frame->data[4]);
	data->motor_data.rx_data.specific_data.lk.motor_state = (uint8_t)(frame->data[6]);
	data->motor_data.rx_data.specific_data.lk.error_state = (uint8_t)(frame->data[7]);
	data->motor_data.rx_data.valid_mask = (uint32_t)(MOTOR_RX_TYPE_LK);
}

/**
 * @brief 解码状态 2 或同布局的控制回复，速度为 1 °/s/LSB。
 *
 * @param data 反馈写入目标，调用者持有其锁。
 * @param frame 已校验的 8 字节反馈帧，16 位字段为小端。
 * @param config 电机型号决定字节 2、3 的含义。MS 为功率原始值，其余为转矩电流。
 */
static inline void motor_lk_read_state_2(motor_lk_data_t *data, const struct can_frame *frame, const motor_lk_config_t *config)
{
	data->motor_data.rx_data.specific_data.lk.temp = (int8_t)(frame->data[1]);
	data->motor_data.rx_data.speed = (int16_t)(frame->data[5] << 8 | frame->data[4]);
	data->motor_data.rx_data.encoder = (uint16_t)(frame->data[7] << 8 | frame->data[6]);
	if (config->motor_type == MOTOR_LK_TYPE_MS)
	{
		data->motor_data.rx_data.specific_data.lk.power = (int16_t)(frame->data[3] << 8 | frame->data[2]);
		data->motor_data.rx_data.valid_mask = (uint32_t)(MOTOR_RX_VALID_ENCODER |
										 				 MOTOR_RX_VALID_SPEED |
										 				 MOTOR_RX_TYPE_LK);
	}
	else
	{
		data->motor_data.rx_data.iq = (int16_t)(frame->data[3] << 8 | frame->data[2]);
		data->motor_data.rx_data.valid_mask = (uint32_t)(MOTOR_RX_VALID_ENCODER |
										 				 MOTOR_RX_VALID_SPEED |
										 				 MOTOR_RX_VALID_TORQUE_CURRENT |
										 				 MOTOR_RX_TYPE_LK);
	}
}

/**
 * @brief 单电机控制模式读取电机状态3，可以获取电机各相电流
 * 		  解析失败会返回负值，成功会返回0并更新data中的rx_data
 *
 * @param data 反馈写入目标，调用者持有其锁。
 * @param frame 状态 3 回复，三相电流保留为协议原始值。
 * @param config 电机型号配置。
 * @return 成功为 0，MS 无相电流采样，返回 -ENOTSUP。
 */
static inline int motor_lk_read_state_3(motor_lk_data_t *data, const struct can_frame *frame, const motor_lk_config_t *config)
{
	// MS电机不支持READ_MOTOR_STATE3命令
	if(config->motor_type == MOTOR_LK_TYPE_MS)
	{
		return -ENOTSUP;
	}

	data->motor_data.rx_data.specific_data.lk.temp = (int8_t)(frame->data[1]);
	data->motor_data.rx_data.specific_data.lk.phase_a_current = (int16_t)(frame->data[3] << 8 | frame->data[2]);
	data->motor_data.rx_data.specific_data.lk.phase_b_current = (int16_t)(frame->data[5] << 8 | frame->data[4]);
	data->motor_data.rx_data.specific_data.lk.phase_c_current = (int16_t)(frame->data[7] << 8 | frame->data[6]);
	data->motor_data.rx_data.valid_mask = (uint32_t)(MOTOR_RX_TYPE_LK);
	return 0;

}


/**
 * @brief 单电机控制模式读取刹车状态，可以获取抱闸器状态
 *
 * @param data 反馈写入目标，调用者持有其锁。
 * @param frame 0x8C 回复，字节 1 为 0 表示抱闸、为 1 表示释放。
 */
static inline void motor_lk_read_brake_state(motor_lk_data_t *data, const struct can_frame *frame)
{
    // 0 表示刹车启动，1表示刹车释放
    data->motor_data.rx_data.specific_data.lk.hold_brake_state = (uint8_t)(frame->data[1]);
    data->motor_data.rx_data.valid_mask = (uint32_t)(MOTOR_RX_TYPE_LK);
}

/**
 * @brief 单电机控制模式读取控制参数，控制参数需要参考文档
 *        解析失败会返回负值，成功会返回0并更新data中的control_param
 *
 * @param data 单电机反馈写入目标，调用者持有其锁。
 * @param frame 0xC0 回复，参数号在字节 1，多字节参数为小端。
 * @return 成功为 0，参数号未知为 -EINVAL。
 */
static inline int motor_lk_read_control_parameter(motor_lk_data_t *data, const struct can_frame *frame)
{
    uint8_t parameter_id = frame->data[1];
    switch (parameter_id)
    {
        case ANGLE_PID_PARAM:
            data->single_data->control_param.angle_pid_kp = (int16_t)(frame->data[3] << 8 | frame->data[2]);
            data->single_data->control_param.angle_pid_ki = (int16_t)(frame->data[5] << 8 | frame->data[4]);
            data->single_data->control_param.angle_pid_kd = (int16_t)(frame->data[7] << 8 | frame->data[6]);
            break;
        case SPEED_PID_PARAM:
            data->single_data->control_param.speed_pid_kp = (int16_t)(frame->data[3] << 8 | frame->data[2]);
            data->single_data->control_param.speed_pid_ki = (int16_t)(frame->data[5] << 8 | frame->data[4]);
            data->single_data->control_param.speed_pid_kd = (int16_t)(frame->data[7] << 8 | frame->data[6]);
            break;
        case CURRENT_PID_PARAM:
            data->single_data->control_param.current_pid_kp = (int16_t)(frame->data[3] << 8 | frame->data[2]);
            data->single_data->control_param.current_pid_ki = (int16_t)(frame->data[5] << 8 | frame->data[4]);
            data->single_data->control_param.current_pid_kd = (int16_t)(frame->data[7] << 8 | frame->data[6]);
            break;
        case TORQUE_LIMIT_PARAM:
            data->single_data->control_param.torque_limit = (int16_t)(frame->data[5] << 8 | frame->data[4]);
            break;
        case SPEED_LIMIT_PARAM:
            data->single_data->control_param.speed_limit = (int32_t)(((uint32_t)frame->data[7] << 24) |
                                                                    ((uint32_t)frame->data[6] << 16) |
                                                                    ((uint32_t)frame->data[5] << 8) |
                                                                    ((uint32_t)frame->data[4]));
            break;
        case ANGLE_LIMIT_PARAM:
            data->single_data->control_param.angle_limit = (int32_t)(((uint32_t)frame->data[7] << 24) |
                                         ((uint32_t)frame->data[6] << 16) |
                                         ((uint32_t)frame->data[5] << 8) |
                                         ((uint32_t)frame->data[4]));
            break;
        case CURRENT_RAMP_PARAM:
            data->single_data->control_param.current_ramp = (int32_t)(((uint32_t)frame->data[7] << 24) |
                                          ((uint32_t)frame->data[6] << 16) |
                                          ((uint32_t)frame->data[5] << 8) |
                                          ((uint32_t)frame->data[4]));
            break;
        case SPEED_RAMP_PARAM:
            data->single_data->control_param.speed_ramp = (int32_t)(((uint32_t)frame->data[7] << 24) |
                                        ((uint32_t)frame->data[6] << 16) |
                                        ((uint32_t)frame->data[5] << 8) |
                                        ((uint32_t)frame->data[4]));
            break;
        default:
            return -EINVAL;
    }
    data->single_data->control_param.control_parameter_id = parameter_id;
    return 0;
}

/**
 * @brief 读取电机的编码器数据，包括原始位置，偏置。
 *
 * @param data 单电机反馈写入目标，调用者持有其锁。
 * @param frame 0x90 回复，依次包含校正后计数、原始计数和零偏。
 */
static inline void motor_lk_read_encoder(motor_lk_data_t *data, const struct can_frame *frame)
{
	data->single_data->encoder_data.encoder = (uint16_t)(frame->data[3] << 8 | frame->data[2]);
    data->single_data->encoder_data.encoder_raw = (uint16_t)(frame->data[5] << 8 | frame->data[4]);
    data->single_data->encoder_data.encoder_offset = (uint16_t)(frame->data[7] << 8 | frame->data[6]);
}

/**
 * @brief 解码 0x92 多圈绝对角度，单位 0.01°/LSB，顺时针为正。
 *
 * @param data 单电机反馈写入目标，调用者持有其锁。
 * @param frame 8 字节回复，字节 0 是命令，字节 1～7 是小端有符号角度。
 * @note 手册将目标容器写为 int64_t，帧表只传输其低 56 位。
 */
static inline void motor_lk_read_multi_turn_encoder(motor_lk_data_t *data, const struct can_frame *frame)
{
    const uint64_t raw = sys_get_le48(&frame->data[1]) | ((uint64_t)frame->data[7] << 48);
    const int64_t sign = INT64_C(1) << 55;

    data->single_data->motor_angle = (int64_t)(raw ^ (uint64_t)sign) - sign;
}

/**
 * @brief 单电机控制模式下读取单圈角度值，单位是0.01°/LSB，数值范围0~36000*减速比-1，以编码器零点为起始点，
 *         顺时针旋转增加，逆时针旋转减少，再次回到零点时，数值为0.
 *
 * @param data 单电机反馈写入目标，调用者持有其锁。
 * @param frame 0x94 回复，字节 4～7 为小端无符号角度。
 */
static inline void motor_lk_read_single_turn_encoder(motor_lk_data_t *data, const struct can_frame *frame)
{
    data->single_data->single_turn_angle = (uint32_t)(((uint32_t)frame->data[7] << 24) |
                                                ((uint32_t)frame->data[6] << 16) |
                                                ((uint32_t)frame->data[5] << 8) |
                                                ((uint32_t)frame->data[4]));
}

/**
 * @brief 缓存 0x19 写入 ROM 后由电机返回的编码器零偏。
 *
 * @param data 单电机反馈写入目标，调用者持有其锁。
 * @param frame 0x19 回复，字节 6、7 为小端零偏。
 */
static inline void motor_lk_set_encoder_zero(motor_lk_data_t *data, const struct can_frame *frame)
{
    data->single_data->encoder_data.encoder_offset = (uint16_t)(frame->data[7] << 8 | frame->data[6]);
}



/*---------------------------------------------------------lk motor single mode control api----------------------------------------------------------------------*/
extern const motor_driver_api_t motor_lk_can_api;

static inline const motor_lk_config_t *motor_lk_config(const struct device *dev)
{
    __ASSERT(dev != NULL && dev->api == &motor_lk_can_api, "Expected an LK motor device");
    return dev->config;
}

static void motor_lk_one_shot_cb(const struct device *dev, int error, void *user_data)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(user_data);
    if (error != 0) {
        /* Completion errors cannot be returned by the nonblocking command API. */
        LOG_WRN_RATELIMIT_RATE(1000, "LK CAN command transmission failed: %d", error);
    }
}

static inline int motor_lk_send_command(const motor_lk_config_t *config,
                                       const struct can_frame *frame)
{
    return can_send(config->can_dev, frame, K_NO_WAIT, motor_lk_one_shot_cb, NULL);
}

/**
 * @brief 写入电机控制参数进入RAM，注意！掉电丢失！
 *
 * @param dev 瓴控电机设备。
 * @param angle_kp 位置环比例系数，协议范围 0～2000。
 * @param angle_ki 位置环积分系数，协议范围 0～2000。
 * @param angle_kd 位置环微分系数，协议范围 0～2000。
 * @return CAN 发送提交结果。
 */
int motor_lk_writeparam_anglepid(const struct device *dev, int16_t angle_kp, int16_t angle_ki, int16_t angle_kd)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    struct can_frame item = {0};
    item.flags = 0;
    item.dlc = 8;
    item.id = config->tx_id;
    item.data[0] = WRITE_CONTROL_PARAM;
    item.data[1] = ANGLE_PID_PARAM;
    item.data[2] = (uint8_t)(angle_kp & 0xFF);
    item.data[3] = (uint8_t)((angle_kp >> 8) & 0xFF);
    item.data[4] = (uint8_t)(angle_ki & 0xFF);
    item.data[5] = (uint8_t)((angle_ki >> 8) & 0xFF);
    item.data[6] = (uint8_t)(angle_kd & 0xFF);
    item.data[7] = (uint8_t)((angle_kd >> 8) & 0xFF);
    return motor_lk_send_command(config, &item);
}

/** @brief 写入速度环 PID 原始系数（各 0～2000）到 RAM，返回 CAN 发送提交结果。 */
int motor_lk_writeparam_speedpid(const struct device *dev, int16_t speed_kp, int16_t speed_ki, int16_t speed_kd)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    struct can_frame item = {0};
    item.flags = 0;
    item.dlc = 8;
    item.id = config->tx_id;
    item.data[0] = WRITE_CONTROL_PARAM;
    item.data[1] = SPEED_PID_PARAM;
    item.data[2] = (uint8_t)(speed_kp & 0xFF);
    item.data[3] = (uint8_t)((speed_kp >> 8) & 0xFF);
    item.data[4] = (uint8_t)(speed_ki & 0xFF);
    item.data[5] = (uint8_t)((speed_ki >> 8) & 0xFF);
    item.data[6] = (uint8_t)(speed_kd & 0xFF);
    item.data[7] = (uint8_t)((speed_kd >> 8) & 0xFF);
    return motor_lk_send_command(config, &item);
}

/** @brief 写入电流环 PID 原始系数（各 0～2000）到 RAM，返回 CAN 发送提交结果。 */
int motor_lk_writeparam_currentpid(const struct device *dev, int16_t current_kp, int16_t current_ki, int16_t current_kd)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    struct can_frame item = {0};
    item.flags = 0;
    item.dlc = 8;
    item.id = config->tx_id;
    item.data[0] = WRITE_CONTROL_PARAM;
    item.data[1] = CURRENT_PID_PARAM;
    item.data[2] = (uint8_t)(current_kp & 0xFF);
    item.data[3] = (uint8_t)((current_kp >> 8) & 0xFF);
    item.data[4] = (uint8_t)(current_ki & 0xFF);
    item.data[5] = (uint8_t)((current_ki >> 8) & 0xFF);
    item.data[6] = (uint8_t)(current_kd & 0xFF);
    item.data[7] = (uint8_t)((current_kd >> 8) & 0xFF);
    return motor_lk_send_command(config, &item);
}

/** @brief 写入 RAM 中的力矩电流或开环限值，参数为协议原始值。 */
int motor_lk_writeparam_torquelimit(const struct device *dev, int16_t torque_limit)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    struct can_frame item = {0};
    item.flags = 0;
    item.dlc = 8;
    item.id = config->tx_id;
    item.data[0] = WRITE_CONTROL_PARAM;
    item.data[1] = TORQUE_LIMIT_PARAM;
    item.data[4] = (uint8_t)(torque_limit & 0xFF);
    item.data[5] = (uint8_t)((torque_limit >> 8) & 0xFF);
    return motor_lk_send_command(config, &item);
}

/** @brief 写入 RAM 中的电机速度上限，单位 0.01 °/s/LSB。 */
int motor_lk_writeparam_speedlimit(const struct device *dev, int32_t speed_limit)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    struct can_frame item = {0};
    item.flags = 0;
    item.dlc = 8;
    item.id = config->tx_id;
    item.data[0] = WRITE_CONTROL_PARAM;
    item.data[1] = SPEED_LIMIT_PARAM;
    item.data[4] = (uint8_t)(speed_limit & 0xFF);
    item.data[5] = (uint8_t)((speed_limit >> 8) & 0xFF);
    item.data[6] = (uint8_t)((speed_limit >> 16) & 0xFF);
    item.data[7] = (uint8_t)((speed_limit >> 24) & 0xFF);
    return motor_lk_send_command(config, &item);
}

/** @brief 写入 RAM 中的电机角度上限，单位 0.01°/LSB。 */
int motor_lk_writeparam_anglelimit(const struct device *dev, int32_t angle_limit)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    struct can_frame item = {0};
    item.flags = 0;
    item.dlc = 8;
    item.id = config->tx_id;
    item.data[0] = WRITE_CONTROL_PARAM;
    item.data[1] = ANGLE_LIMIT_PARAM;
    item.data[4] = (uint8_t)(angle_limit & 0xFF);
    item.data[5] = (uint8_t)((angle_limit >> 8) & 0xFF);
    item.data[6] = (uint8_t)((angle_limit >> 16) & 0xFF);
    item.data[7] = (uint8_t)((angle_limit >> 24) & 0xFF);
    return motor_lk_send_command(config, &item);
}

/** @brief 写入 RAM 中的电流斜率，协议原始范围为 0～30000。 */
int motor_lk_writeparam_currentramp(const struct device *dev, int32_t current_ramp)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    struct can_frame item = {0};
    item.flags = 0;
    item.dlc = 8;
    item.id = config->tx_id;
    item.data[0] = WRITE_CONTROL_PARAM;
    item.data[1] = CURRENT_RAMP_PARAM;
    item.data[4] = (uint8_t)(current_ramp & 0xFF);
    item.data[5] = (uint8_t)((current_ramp >> 8) & 0xFF);
    item.data[6] = (uint8_t)((current_ramp >> 16) & 0xFF);
    item.data[7] = (uint8_t)((current_ramp >> 24) & 0xFF);
    return motor_lk_send_command(config, &item);
}

/** @brief 写入 RAM 中的速度斜率，单位 1 °/s²/LSB。 */
int motor_lk_writeparam_speedramp(const struct device *dev, int32_t speed_ramp)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    struct can_frame item = {0};
    item.flags = 0;
    item.dlc = 8;
    item.id = config->tx_id;
    item.data[0] = WRITE_CONTROL_PARAM;
    item.data[1] = SPEED_RAMP_PARAM;
    item.data[4] = (uint8_t)(speed_ramp & 0xFF);
    item.data[5] = (uint8_t)((speed_ramp >> 8) & 0xFF);
    item.data[6] = (uint8_t)((speed_ramp >> 16) & 0xFF);
    item.data[7] = (uint8_t)((speed_ramp >> 24) & 0xFF);
    return motor_lk_send_command(config, &item);
}

/**
 * @brief 清除电机错误状态，返回与读取电机状态1一致
 *
 * @param dev 瓴控电机设备。
 * @return CAN 发送提交结果。
 */
static inline int motor_lk_clearerror(const struct device *dev)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    struct can_frame item = {0};
    item.flags = 0;
    item.dlc = 8;
    item.id = config->tx_id;
    item.data[0] = CLEAR_MOTOR_ERROR;
    item.data[1] = 0x00;
    item.data[2] = 0x00;
    item.data[3] = 0x00;
    item.data[4] = 0x00;
    item.data[5] = 0x00;
    item.data[6] = 0x00;
    item.data[7] = 0x00;
    return motor_lk_send_command(config, &item);
}

/**
 * @brief 发送 0x80 关闭电机，电机清除累计圈数和此前收到的控制命令。
 *
 * @param dev 瓴控电机设备。
 * @return CAN 发送提交结果。
 */
static inline int motor_lk_disable(const struct device *dev)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    struct can_frame item = {0};
    item.flags = 0;
    item.dlc = 8;
    item.id = config->tx_id;
    item.data[0] = DISABLE_MOTOR;
    item.data[1] = 0x00;
    item.data[2] = 0x00;
    item.data[3] = 0x00;
    item.data[4] = 0x00;
    item.data[5] = 0x00;
    item.data[6] = 0x00;
    item.data[7] = 0x00;
    return motor_lk_send_command(config, &item);
}

/**
 * @brief 使能电机，LED由慢闪变常亮，电机恢复执行控制命令，反馈和主机相同
 *
 * @param dev 瓴控电机设备。
 * @return CAN 发送提交结果。
 */
static inline int motor_lk_enable(const struct device *dev)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    struct can_frame item = {0};
    item.flags = 0;
    item.dlc = 8;
    item.id = config->tx_id;
    item.data[0] = ENABLE_MOTOR;
    item.data[1] = 0x00;
    item.data[2] = 0x00;
    item.data[3] = 0x00;
    item.data[4] = 0x00;
    item.data[5] = 0x00;
    item.data[6] = 0x00;
    item.data[7] = 0x00;
    return motor_lk_send_command(config, &item);
}

/**
 * @brief 停止电机，但是不清除电机运行状态，再次发送控制命令可以控制电机，反馈和主机相同(1帧)
 *
 * @param dev 瓴控电机设备。
 * @return CAN 发送提交结果。
 */
static inline int motor_lk_stop(const struct device *dev)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    struct can_frame item = {0};
    item.flags = 0;
    item.dlc = 8;
    item.id = config->tx_id;
    item.data[0] = STOP_MOTOR;
    item.data[1] = 0x00;
    item.data[2] = 0x00;
    item.data[3] = 0x00;
    item.data[4] = 0x00;
    item.data[5] = 0x00;
    item.data[6] = 0x00;
    item.data[7] = 0x00;
    return motor_lk_send_command(config, &item);
}

/**
 * @brief 缓存 MS 的开环电压控制命令 0xA0。
 *
 * @param dev 配置为单电机模式的 MS 电机设备。
 * @param power_control 开环电压给定原始值，限幅到 ±850。
 * @return 缓存成功为 0，模式或型号不支持为 -ENOTSUP。
 */
int motor_lk_single_open_loop_control(const struct device *dev, int16_t power_control)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    if (config->control_mode != MOTOR_LK_MODE_SINGLE_CONTROL ||
        config->motor_type != MOTOR_LK_TYPE_MS) {
        return -ENOTSUP;
    }
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;
    int16_t pw = clamp(power_control, -850, 850); // 电机的电流和扭矩因电机而异
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    memset(data->motor_data.tx_data, 0, 8); // 先清零，避免之前的控制命令对这次控制造成影响
    data->motor_data.tx_data[0] = OPEN_LOOP_CONTROL;
    data->motor_data.tx_data[1] = 0x00;
    data->motor_data.tx_data[2] = 0x00;
    data->motor_data.tx_data[3] = 0x00;
    data->motor_data.tx_data[4] = (uint8_t)(pw & 0xFF);
    data->motor_data.tx_data[5] = (uint8_t)((pw >> 8) & 0xFF);
    data->motor_data.tx_data[6] = 0x00;
    data->motor_data.tx_data[7] = 0x00;
    k_spin_unlock(&data->lock, key);
    return 0;
}

/**
 * @brief 单电机的转矩闭环控制命令，仅在MF，MH，MG上可用，数值范围是-2048~2048
 *        对应的MF电机实际转矩电流是-16.5A~16.5A，MG电机实际转矩电流是-33A~33A
 *
 * @param dev 配置为单电机模式的瓴控电机设备。
 * @param iq_control 转矩电流给定原始值。
 * @return 缓存成功为 0，模式或型号不支持为 -ENOTSUP。
 */
int motor_lk_single_torque_control(const struct device *dev, int16_t iq_control)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    if (config->control_mode != MOTOR_LK_MODE_SINGLE_CONTROL ||
        config->motor_type == MOTOR_LK_TYPE_MS) {
        return -ENOTSUP;
    }
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;
    int16_t iq = clamp(iq_control, -2048, 2048); // 电机的电流和扭矩因电机而异
    k_spinlock_key_t key = k_spin_lock(&data->lock);
    memset(data->motor_data.tx_data, 0, 8); // 先清零，避免之前的控制命令对这次控制造成影响
    data->motor_data.tx_data[0] = CLOSED_LOOP_CONTROL;
    data->motor_data.tx_data[1] = 0x00;
    data->motor_data.tx_data[2] = 0x00;
    data->motor_data.tx_data[3] = 0x00;
    data->motor_data.tx_data[4] = (uint8_t)(iq & 0xFF);
    data->motor_data.tx_data[5] = (uint8_t)((iq >> 8) & 0xFF);
    data->motor_data.tx_data[6] = 0x00;
    data->motor_data.tx_data[7] = 0x00;
    k_spin_unlock(&data->lock, key);
    return 0;
}

static inline int32_t motor_lk_saturate_i32(float value)
{
    /* INT32_MAX rounds up to 2^31 in float, which cannot be cast to int32_t. */
    if (value >= 0x1p31F) {
        return INT32_MAX;
    }
    return (int32_t)MAX(value, (float)INT32_MIN);
}

static inline uint32_t motor_lk_saturate_u32(float value)
{
    if (value >= 0x1p32F) {
        return UINT32_MAX;
    }
    return (uint32_t)MAX(value, 0.0F);
}

static inline bool motor_lk_valid_position_command(const motor_lk_config_t *config,
                                                   float angle, float speed)
{
    bool valid = config->control_mode == MOTOR_LK_MODE_SINGLE_CONTROL &&
                 isfinite(angle) && isfinite(speed);
    __ASSERT(valid, "Invalid LK position command or control mode");
    /* Keep the last valid TX frame when assertions are disabled. */
    return valid;
}

/**
 * @brief 速度闭环控制，带有力矩限制，speed_control受上位机限制，反馈和读取电机状态2一致(仅命令字节data[0]不同)
 *        分辨率为0.01dps/LSB
 *
 * @param dev 配置为单电机模式的瓴控电机设备。
 * @param target_speed_control 输出轴速度（°/s），乘以减速比后量化为协议值。
 * @param iq_control 转矩电流限制原始值，限幅到 ±2048。
 * @return 缓存成功为 0，模式、型号或速度参数无效时为负错误码。
 */
int motor_lk_single_speed_control(const struct device *dev, float target_speed_control, int16_t iq_control)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    if (config->control_mode != MOTOR_LK_MODE_SINGLE_CONTROL ||
        config->motor_type == MOTOR_LK_TYPE_MS) {
        return -ENOTSUP;
    }
    __ASSERT(isfinite(target_speed_control), "Invalid LK speed");
    if (!isfinite(target_speed_control)) {
        return -EINVAL;
    }
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;

	int16_t iq = clamp(iq_control, -2048, 2048); // 电机的速度控制范围因电机而异

    float gear_ratio = config->common.gear_ratio;
    int32_t speed_control = motor_lk_saturate_i32(100.0F * target_speed_control * gear_ratio);

    k_spinlock_key_t key = k_spin_lock(&data->lock);
    memset(data->motor_data.tx_data, 0, 8); // 先清零，避免之前的控制命令对这次控制造成影响
	data->motor_data.tx_data[0] = CLOSED_SPEED_CONTROL;
    data->motor_data.tx_data[2] = (uint8_t)(iq & 0xFF);
    data->motor_data.tx_data[3] = (uint8_t)((iq >> 8) & 0xFF);
	data->motor_data.tx_data[4] = (uint8_t)(speed_control & 0xFF);
	data->motor_data.tx_data[5] = (uint8_t)((speed_control >> 8) & 0xFF);
    data->motor_data.tx_data[6] = (uint8_t)((speed_control >> 16) & 0xFF);
    data->motor_data.tx_data[7] = (uint8_t)((speed_control >> 24) & 0xFF);
    k_spin_unlock(&data->lock, key);
	return 0;
}

/* 请注意！官方说的0.01degree/LSB是指电机转子，但是实际的输出轴还需要乘减速比，
*  本API将乘上减速比，如果减速比在设备树配置的不对，计算就会有误！！！！例如：希望目标输出轴转360°，那么入参直接写360即可
*/

/**
 * @brief 多圈位置闭环控制命令1，对应实际位置为0.01degree/LSB,也就是36000代表360°
 *        受上位机的速度，位置等最大值限制。反馈和读取电机状态2一致(仅命令字节data[0]不同)
 * @param dev 配置为单电机模式的瓴控电机设备。
 * @param target_angle 输出轴绝对角度（°）。
 */
void motor_lk_single_multi_turn_position_control_1(const struct device *dev, float target_angle)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    if (!motor_lk_valid_position_command(config, target_angle, 0.0F)) {
        return;
    }
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;

    float gear_ratio = config->common.gear_ratio;
    int32_t angle_control = motor_lk_saturate_i32(100.0F * target_angle * gear_ratio);

    k_spinlock_key_t key = k_spin_lock(&data->lock);
    memset(data->motor_data.tx_data, 0, 8); // 先清零，避免之前的控制命令对这次控制造成影响
    data->motor_data.tx_data[0] = MULTI_POSITION_CONTROL1;
    data->motor_data.tx_data[1] = 0x00;
    data->motor_data.tx_data[2] = 0x00;
    data->motor_data.tx_data[3] = 0x00;
    data->motor_data.tx_data[4] = (uint8_t)(angle_control & 0xFF);
    data->motor_data.tx_data[5] = (uint8_t)((angle_control >> 8) & 0xFF);
    data->motor_data.tx_data[6] = (uint8_t)((angle_control >> 16) & 0xFF);
    data->motor_data.tx_data[7] = (uint8_t)((angle_control >> 24) & 0xFF);
    k_spin_unlock(&data->lock, key);
}

/**
 * @brief 多圈位置闭环控制命令2，带有速度限制，对应实际位置为0.01degree/LSB,也就是36000代表360°，
 *        最大转速对应实际转速1dps/LSB,也就是360代表360dps
 *        受上位机的速度，位置等最大值限制。反馈和读取电机状态2一致(仅命令字节data[0]不同)
 *
 * @param dev 配置为单电机模式的瓴控电机设备。
 * @param target_angle 输出轴绝对角度（°）。
 * @param target_max_speed 输出轴速度上限（°/s）。
 */
void motor_lk_single_multi_turn_position_control_2(const struct device *dev, float target_angle,
                                                  float target_max_speed)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    if (!motor_lk_valid_position_command(config, target_angle, target_max_speed)) {
        return;
    }
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;

    float gear_ratio = config->common.gear_ratio;
    int32_t angle_control = motor_lk_saturate_i32(100.0F * target_angle * gear_ratio);
    uint16_t max_speed = (uint16_t)CLAMP(gear_ratio * target_max_speed, 0.0F, (float)UINT16_MAX);

    k_spinlock_key_t key = k_spin_lock(&data->lock);
    memset(data->motor_data.tx_data, 0, 8); // 先清零，避免之前的控制命令对这次控制造成影响
    data->motor_data.tx_data[0] = MULTI_POSITION_CONTROL2;
    data->motor_data.tx_data[2] = (uint8_t)(max_speed & 0xFF);
    data->motor_data.tx_data[3] = (uint8_t)((max_speed >> 8) & 0xFF);
    data->motor_data.tx_data[4] = (uint8_t)(angle_control & 0xFF);
    data->motor_data.tx_data[5] = (uint8_t)((angle_control >> 8) & 0xFF);
    data->motor_data.tx_data[6] = (uint8_t)((angle_control >> 16) & 0xFF);
    data->motor_data.tx_data[7] = (uint8_t)((angle_control >> 24) & 0xFF);
    k_spin_unlock(&data->lock, key);
}

/**
 * @brief 单圈位置闭环控制命令1，对应实际位置为0.01degree/LSB,也就是36000代表360°，带有转向参数。
 *
 * @param dev 配置为单电机模式的瓴控电机设备。
 * @param spin_direction false 为顺时针，true 为逆时针。
 * @param target_angle 输出轴单圈目标角度（°）。
 */
void motor_lk_single_single_turn_position_control_1(const struct device *dev, bool spin_direction,
                                                   float target_angle)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    if (!motor_lk_valid_position_command(config, target_angle, 0.0F)) {
        return;
    }
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;

    float gear_ratio = config->common.gear_ratio;
    uint32_t angle_control = motor_lk_saturate_u32(100.0F * target_angle * gear_ratio);

    k_spinlock_key_t key = k_spin_lock(&data->lock);
    memset(data->motor_data.tx_data, 0, 8); // 先清零，避免之前的控制命令对这次控制造成影响
    data->motor_data.tx_data[0] = SINGLE_POSITION_CONTROL1;
    data->motor_data.tx_data[1] = spin_direction ? 1 : 0;                           // 0表示顺时针旋转，1表示逆时针旋转
    data->motor_data.tx_data[2] = 0x00;
    data->motor_data.tx_data[3] = 0x00;
    data->motor_data.tx_data[4] = (uint8_t)(angle_control & 0xFF);
    data->motor_data.tx_data[5] = (uint8_t)((angle_control >> 8) & 0xFF);
    data->motor_data.tx_data[6] = (uint8_t)((angle_control >> 16) & 0xFF);
    data->motor_data.tx_data[7] = (uint8_t)((angle_control >> 24) & 0xFF);
    k_spin_unlock(&data->lock, key);
}

/**
 * @brief 单圈位置闭环控制命令2，对应实际位置为0.01degree/LSB,也就是36000代表360°，带有转向参数和速度限制。
 *
 * @param dev 配置为单电机模式的瓴控电机设备。
 * @param spin_direction false 为顺时针，true 为逆时针。
 * @param target_angle 输出轴单圈目标角度（°）。
 * @param target_max_speed 输出轴速度上限（°/s）。
 */
void motor_lk_single_single_turn_position_control_2(const struct device *dev, bool spin_direction,
                                                   float target_angle, float target_max_speed)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    if (!motor_lk_valid_position_command(config, target_angle, target_max_speed)) {
        return;
    }
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;
    float gear_ratio = config->common.gear_ratio;
    uint32_t angle_control = motor_lk_saturate_u32(100.0F * target_angle * gear_ratio);
    uint16_t max_speed = (uint16_t)CLAMP(gear_ratio * target_max_speed, 0.0F, (float)UINT16_MAX);

    k_spinlock_key_t key = k_spin_lock(&data->lock);
    memset(data->motor_data.tx_data, 0, 8); // 先清零，避免之前的控制命令对这次控制造成影响
    data->motor_data.tx_data[0] = SINGLE_POSITION_CONTROL2;
    data->motor_data.tx_data[1] = spin_direction ? 1 : 0;                           // 0表示顺时针旋转，1表示逆时针旋转
    data->motor_data.tx_data[2] = (uint8_t)(max_speed & 0xFF);
    data->motor_data.tx_data[3] = (uint8_t)((max_speed >> 8) & 0xFF);
    data->motor_data.tx_data[4] = (uint8_t)(angle_control & 0xFF);
    data->motor_data.tx_data[5] = (uint8_t)((angle_control >> 8) & 0xFF);
    data->motor_data.tx_data[6] = (uint8_t)((angle_control >> 16) & 0xFF);
    data->motor_data.tx_data[7] = (uint8_t)((angle_control >> 24) & 0xFF);
    k_spin_unlock(&data->lock, key);
}

/**
 * @brief 增量位置闭环控制命令1，对应实际增量位置为0.01degree/LSB,也就是36000代表360°
 *
 * @param dev 配置为单电机模式的瓴控电机设备。
 * @param target_angle_increment 输出轴角度增量（°），符号决定方向。
 */
void motor_lk_single_incremental_position_control_1(const struct device *dev,
                                                   float target_angle_increment)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    if (!motor_lk_valid_position_command(config, target_angle_increment, 0.0F)) {
        return;
    }
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;

    float gear_ratio = config->common.gear_ratio;
    int32_t angle_increment = motor_lk_saturate_i32(100.0F * target_angle_increment * gear_ratio);

    k_spinlock_key_t key = k_spin_lock(&data->lock);
    memset(data->motor_data.tx_data, 0, 8); // 先清零，避免之前的控制命令对这次控制造成影响
    data->motor_data.tx_data[0] = INCRE_POSITION_CONTROL1;
    data->motor_data.tx_data[1] = 0x00;
    data->motor_data.tx_data[2] = 0x00;
    data->motor_data.tx_data[3] = 0x00;
    data->motor_data.tx_data[4] = (uint8_t)(angle_increment & 0xFF);
    data->motor_data.tx_data[5] = (uint8_t)((angle_increment >> 8) & 0xFF);
    data->motor_data.tx_data[6] = (uint8_t)((angle_increment >> 16) & 0xFF);
    data->motor_data.tx_data[7] = (uint8_t)((angle_increment >> 24) & 0xFF);
    k_spin_unlock(&data->lock, key);
}

/**
 * @brief 增量位置闭环控制命令2，对应实际增量位置为0.01degree/LSB,也就是36000代表360°，带有速度限制
 *
 * @param dev 配置为单电机模式的瓴控电机设备。
 * @param target_angle_increment 输出轴角度增量（°），符号决定方向。
 * @param target_max_speed 输出轴速度上限（°/s）。
 * @note V2.36 文字写 uint32_t，但帧表为字节 2、3，按无符号 16 位发送。
 */
void motor_lk_single_incremental_position_control_2(const struct device *dev,
                                                   float target_angle_increment, float target_max_speed)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    if (!motor_lk_valid_position_command(config, target_angle_increment, target_max_speed)) {
        return;
    }
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;
    float gear_ratio = config->common.gear_ratio;
    int32_t angle_increment = motor_lk_saturate_i32(100.0F * target_angle_increment * gear_ratio);
    uint16_t max_speed = (uint16_t)CLAMP(gear_ratio * target_max_speed, 0.0F, (float)UINT16_MAX);

    k_spinlock_key_t key = k_spin_lock(&data->lock);
    memset(data->motor_data.tx_data, 0, 8); // 先清零，避免之前的控制命令对这次控制造成影响
    data->motor_data.tx_data[0] = INCRE_POSITION_CONTROL2;
    data->motor_data.tx_data[1] = 0x00;
    data->motor_data.tx_data[2] = (uint8_t)(max_speed & 0xFF);
    data->motor_data.tx_data[3] = (uint8_t)((max_speed >> 8) & 0xFF);
    data->motor_data.tx_data[4] = (uint8_t)(angle_increment & 0xFF);
    data->motor_data.tx_data[5] = (uint8_t)((angle_increment >> 8) & 0xFF);
    data->motor_data.tx_data[6] = (uint8_t)((angle_increment >> 16) & 0xFF);
    data->motor_data.tx_data[7] = (uint8_t)((angle_increment >> 24) & 0xFF);
    k_spin_unlock(&data->lock, key);
}

/*---------------------------------------------------------lk motor multi mode control api----------------------------------------------------------------------*/

/**
 * @brief 缓存 0x280 广播扭矩电流或开环电压给定。
 * @param dev 配置为广播模式且发送 ID 为 0x280 的设备。
 * @param bus_current 协议给定原始值。MF/MG 限幅到 ±2000，MS 限幅到 ±850。
 * @return 缓存成功为 0，模式或型号无效时为负错误码。
 */
static inline int motor_lk_multi_torque_control(const struct device *dev, int16_t bus_current)
{
    const motor_lk_config_t *config = (const motor_lk_config_t *)dev->config;
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;
    k_spinlock_key_t key;
    switch(config->motor_type)
    {
		case MOTOR_LK_TYPE_MG:
		case MOTOR_LK_TYPE_MF:
            bus_current = clamp(bus_current, -MGMF_CURRENT_MAX, MGMF_CURRENT_MAX); // 电机的电流和扭矩因电机而异
            break;
		case MOTOR_LK_TYPE_MS:
            bus_current = clamp(bus_current, -MS_CURRENT_MAX, MS_CURRENT_MAX); // MS电机是电压控制
            break;
		case MOTOR_LK_TYPE_MH: // MH电机的限制值未知
            break;
        default:
            __ASSERT(false, "Invalid LK motor type: %d", config->motor_type);
            return -EINVAL;
    }
    if (config->control_mode != MOTOR_LK_MODE_MULTI_TORQUE || config->tx_id != 0x280)
    {
        return -ENOTSUP;
    }
    key = k_spin_lock(&data->lock);
    memset(data->motor_data.tx_data, 0, 8); // 先清零，避免之前的控制命令对这次控制造成影响
    data->motor_data.tx_data[0] = (uint8_t)(bus_current & 0xFF);
    data->motor_data.tx_data[1] = (uint8_t)((bus_current >> 8) & 0xFF);
    k_spin_unlock(&data->lock, key);
    return 0;
}

/**
 * @brief 缓存 0x281 广播速度给定，协议速度范围为 -32768～32767 °/s。
 * @param dev 配置为广播模式且发送 ID 为 0x281 的设备。
 * @param target_speed_value 输出轴速度（°/s）。驱动乘以减速比并限幅。
 * @return 缓存成功为 0，不支持该模式或参数无效时为负错误码。
 */
int motor_lk_multi_speed_control(const struct device *dev, float target_speed_value)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;
    k_spinlock_key_t key;

    if (config->control_mode != MOTOR_LK_MODE_MULTI_TORQUE || config->tx_id != 0x281)
    {
        return -ENOTSUP;
    }
    __ASSERT(isfinite(target_speed_value), "Invalid LK speed");
    if (!isfinite(target_speed_value)) {
        return -EINVAL;
    }

    float gear_ratio = config->common.gear_ratio;

    int16_t speed_value = (int16_t)CLAMP(target_speed_value * gear_ratio,
                                        -(float)SPEEDVALUE_MAX, (float)(SPEEDVALUE_MAX - 1));
    key = k_spin_lock(&data->lock);
    memset(data->motor_data.tx_data, 0, 8); // 先清零，避免之前的控制命令对这次控制造成影响
    data->motor_data.tx_data[0] = (uint8_t)(speed_value & 0xFF);
    data->motor_data.tx_data[1] = (uint8_t)((speed_value >> 8) & 0xFF);
    k_spin_unlock(&data->lock, key);
    return 0;
}

/**
 * @brief 缓存 0x282 广播绝对位置给定，线上的电机角度范围为 -327.68°～327.67°。
 * @param dev 配置为广播模式且发送 ID 为 0x282 的设备。
 * @param target_angle_value 输出轴绝对角度，以 0.01° 为单位。驱动乘以减速比并限幅。
 * @return 缓存成功为 0，不支持该模式或参数无效时为负错误码。
 */
int motor_lk_multi_position_control(const struct device *dev, float target_angle_value)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;
    k_spinlock_key_t key;

    if (config->control_mode != MOTOR_LK_MODE_MULTI_TORQUE || config->tx_id != 0x282)
    {
        return -ENOTSUP;
    }
    __ASSERT(isfinite(target_angle_value), "Invalid LK position");
    if (!isfinite(target_angle_value)) {
        return -EINVAL;
    }
    float gear_ratio = config->common.gear_ratio;
    int32_t angle_value = (int32_t)CLAMP(target_angle_value * gear_ratio,
                                        -(float)POSITVALUE_MAX, (float)(POSITVALUE_MAX - 1));
    key = k_spin_lock(&data->lock);
    memset(data->motor_data.tx_data, 0, 8); // 先清零，避免之前的控制命令对这次控制造成影响
    data->motor_data.tx_data[0] = (uint8_t)(angle_value & 0xFF);
    data->motor_data.tx_data[1] = (uint8_t)((angle_value >> 8) & 0xFF);
    k_spin_unlock(&data->lock, key);
    return 0;
}

/**
 * @brief 缓存 0x288 广播混合命令，每个节点的第二个字节为零。
 * @param dev 配置为广播模式且发送 ID 为 0x288 的设备。
 * @param motor_command 命令字，支持 0x9A、0x9B、0x9C、0x80、0x88 和 0x81。
 * @return 缓存成功为 0，不支持该模式或命令无效时为负错误码。
 */
int motor_lk_multi_mixed_control(const struct device *dev, uint16_t motor_command)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;
    k_spinlock_key_t key;

    if (config->control_mode != MOTOR_LK_MODE_MULTI_TORQUE || config->tx_id != 0x288)
    {
        return -ENOTSUP;
    }
    if (!motor_lk_is_mixed_command(motor_command)) {
        return -EINVAL;
    }
    key = k_spin_lock(&data->lock);
    memset(data->motor_data.tx_data, 0, 8); // 先清零，避免之前的控制命令对这次控制造成影响
    data->motor_data.tx_data[0] = (uint8_t)(motor_command & 0xFF);
    data->motor_data.tx_data[1] = (uint8_t)(0x00);
    k_spin_unlock(&data->lock, key);
    return 0;

}

#endif // LK_PROTOCOL_H
