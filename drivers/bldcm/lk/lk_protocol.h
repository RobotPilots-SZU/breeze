#ifndef LK_PROTOCOL_H
#define LK_PROTOCOL_H

#include <drivers/bldcm/bldcm_lk.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/sys/util.h>
#include <zephyr/sys/minmax.h>
#include <zephyr/drivers/can.h>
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
	SET_ENCODER_SELF = 0x95, // 设置当前位置为任意角度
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

typedef struct motor_lk_config_t {
	motor_config_t common;
	uint16_t tx_id;
	uint16_t rx_id;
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

typedef struct motor_lk_data_t {
	motor_data_t motor_data;
	motor_lk_single_data_t *single_data;        // 单电机专用数据，仅在单电机控制模式下使用
	uint16_t last_encoder;
	float accumulated_angle;
    uint16_t tx_freq;                            // 发送频率，单位Hz，0表示仅手动发送
    struct k_spinlock lock;                     // 保护 motor_data 的自旋锁，防止接收更新和心跳检测冲突

#if defined(CONFIG_BLDCM_HEARTBEAT_AUTOCHECK)
	const struct device *dev_self;   // 指向自身设备的指针，用于心跳自动检测
	struct k_work_delayable hb_work; // 心跳自动检测的延时工作
#endif
} motor_lk_data_t;


/*---------------------------------------------------lk_protocol----------------------------------------------------- */
/**
 * @brief 多电机控制模式下的帧解析函数，解析失败会返回负值，成功会返回0并更新data中的rx_data
 *
 * @param data	电机设备的接收结构体指针
 * @param frame	接收到的CAN帧指针
 * @return int
 */
static inline int motor_lk_multicontrol_iq(motor_lk_data_t *data, const struct can_frame *frame)
{
	if (frame->data[0] != CLOSED_LOOP_CONTROL) {
		return -EINVAL;
	}

	data->motor_data.rx_data.specific_data.lk.temp = (int8_t)frame->data[1];
	data->motor_data.rx_data.iq = (int16_t)(frame->data[3] << 8 | frame->data[2]);
	data->motor_data.rx_data.speed = (int16_t)(frame->data[5] << 8 | frame->data[4]);
	data->motor_data.rx_data.encoder = (uint16_t)(frame->data[7] << 8 | frame->data[6]);
	data->motor_data.rx_data.valid_mask = (uint32_t)(MOTOR_RX_VALID_ENCODER |
							 						 MOTOR_RX_VALID_SPEED |
													 MOTOR_RX_VALID_TORQUE_CURRENT |
			   										 MOTOR_RX_TYPE_LK);
	return 0;
}

/**
 * @brief 单电机控制模式读取电机状态1，可以获取电机的母线电压，电流以及电机错误状态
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
 * @brief 单电机控制模式读取电机状态2，可以获取电机温度，速度，编码器值
 *
 * @param data
 * @param frame
 * @param config
 */
static inline void motor_lk_read_state_2(motor_lk_data_t *data, const struct can_frame *frame, const motor_lk_config_t *config)
{
	data->motor_data.rx_data.specific_data.lk.temp = (int8_t)(frame->data[1]);
	data->motor_data.rx_data.speed = (int16_t)(frame->data[5] << 8 | frame->data[4]);
	data->motor_data.rx_data.encoder = (uint16_t)(frame->data[7] << 8 | frame->data[6]);
	if (config->motor_type == MOTOR_LK_TYPE_MS) // MS电机输出功率,MG,MF电机输出扭矩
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
 * @param data
 * @param frame
 * @param config
 * @return int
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
 * @param data
 * @param frame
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
 * @param data
 * @param frame
 * @return int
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
 * @param data
 * @param frame
 */
static inline void motor_lk_read_encoder(motor_lk_data_t *data, const struct can_frame *frame)
{
	data->single_data->encoder_data.encoder = (uint16_t)(frame->data[3] << 8 | frame->data[2]);
    data->single_data->encoder_data.encoder_raw = (uint16_t)(frame->data[5] << 8 | frame->data[4]);
    data->single_data->encoder_data.encoder_offset = (uint16_t)(frame->data[7] << 8 | frame->data[6]);
}

/**
 * @brief 单电机控制模式下读取多圈角度值，单位是0.01°/LSB ，支持正负值，正值表示顺时针旋转，负值表示逆时针旋转
 *
 * @param data
 * @param frame
 */
static inline void motor_lk_read_multi_turn_encoder(motor_lk_data_t *data, const struct can_frame *frame)
{
    data->single_data->motor_angle =
        ((int64_t)((uint64_t)frame->data[7] << 56) |
         (int64_t)((uint64_t)frame->data[6] << 48) |
         (int64_t)((uint64_t)frame->data[5] << 40) |
         (int64_t)((uint64_t)frame->data[4] << 32) |
         (int64_t)((uint64_t)frame->data[3] << 24) |
         (int64_t)((uint64_t)frame->data[2] << 16) |
         (int64_t)((uint64_t)frame->data[1] << 8)  |
         (int64_t)((uint64_t)frame->data[0]));
}

/**
 * @brief 单电机控制模式下读取单圈角度值，单位是0.01°/LSB，数值范围0~36000*减速比-1，以编码器零点为起始点，
 *         顺时针旋转增加，逆时针旋转减少，再次回到零点时，数值为0.
 *
 * @param data
 * @param frame
 */
static inline void motor_lk_read_single_turn_encoder(motor_lk_data_t *data, const struct can_frame *frame)
{
    data->single_data->single_turn_angle = (uint32_t)(((uint32_t)frame->data[7] << 24) |
                                                ((uint32_t)frame->data[6] << 16) |
                                                ((uint32_t)frame->data[5] << 8) |
                                                ((uint32_t)frame->data[4]));
}

/**
 * @brief 单电机下设置编码器零点，电机收到该命令后会将当前位置的编码器值作为新的零点，写入ROM
 *        电机会反馈encoder_offset的值，注意多次写入会影响芯片的寿命
 *
 * @param data
 * @param frame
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
 * @param angle_kp
 * @param angle_ki
 * @param angle_kd
 * @param frame
 * @return int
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
 * @param frame
 * @return int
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
 * @brief 失能电机，清除之前的全部控制命令，LED由常亮变慢闪，此时电机还可以回复控制命令，但不会执行,反馈和主机相同
 *
 * @param frame
 * @return int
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
 * @param frame
 * @return int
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
 * @param frame
 * @return int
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
 * @brief 开环控制，仅在MS上可用，TODO: 入参应该是扭矩会好一点
 *
 * @param power_control
 * @param frame
 * @param config
 * @return int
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
 * @param iq_control
 * @param frame
 * @return int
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
 * @param speed_control
 * @param iq_control
 * @param frame
 * @return int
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

    uint8_t gear_ratio = config->common.gear_ratio;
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
 * @param angle_control
 * @param frame
 */
void motor_lk_single_multi_turn_position_control_1(const struct device *dev, float target_angle)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    if (!motor_lk_valid_position_command(config, target_angle, 0.0F)) {
        return;
    }
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;

    uint8_t gear_ratio = config->common.gear_ratio;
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
 * @param angle_control
 * @param max_speed
 * @param frame
 */
void motor_lk_single_multi_turn_position_control_2(const struct device *dev, float target_angle,
                                                  float target_max_speed)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    if (!motor_lk_valid_position_command(config, target_angle, target_max_speed)) {
        return;
    }
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;

    uint8_t gear_ratio = config->common.gear_ratio;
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
 * @param spin_direction
 * @param angle_control
 * @param frame
 */
void motor_lk_single_single_turn_position_control_1(const struct device *dev, bool spin_direction,
                                                   float target_angle)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    if (!motor_lk_valid_position_command(config, target_angle, 0.0F)) {
        return;
    }
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;

    uint8_t gear_ratio = config->common.gear_ratio;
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
 * @param spin_direction
 * @param angle_control
 * @param max_speed
 * @param frame
 */
void motor_lk_single_single_turn_position_control_2(const struct device *dev, bool spin_direction,
                                                   float target_angle, float target_max_speed)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    if (!motor_lk_valid_position_command(config, target_angle, target_max_speed)) {
        return;
    }
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;
    uint8_t gear_ratio = config->common.gear_ratio;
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
 * @param angle_increment
 * @param frame
 */
void motor_lk_single_incremental_position_control_1(const struct device *dev,
                                                   float target_angle_increment)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    if (!motor_lk_valid_position_command(config, target_angle_increment, 0.0F)) {
        return;
    }
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;

    uint8_t gear_ratio = config->common.gear_ratio;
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
 * @param angle_increment
 * @param max_speed
 * @param frame
 */
void motor_lk_single_incremental_position_control_2(const struct device *dev,
                                                   float target_angle_increment, float target_max_speed)
{
    const motor_lk_config_t *config = motor_lk_config(dev);
    if (!motor_lk_valid_position_command(config, target_angle_increment, target_max_speed)) {
        return;
    }
    motor_lk_data_t *data = (motor_lk_data_t *)dev->data;
    uint8_t gear_ratio = config->common.gear_ratio;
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
 * @brief 多电机扭矩控制.
 * 
 * @param dev 
 * @param bus_current 
 * @return int 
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
 * @brief 多电机的速度控制命令，speed_value的范围是-32768 ~ 32767dps，分辨率是1dps/LSB
 * 
 * @param dev 
 * @param speed_value 
 * @return int 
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

    uint8_t gear_ratio = config->common.gear_ratio;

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
 * @brief 多电机的位置控制命令，angle_value的范围是-32768 ~ 32767dps，分辨率是0.01degree/LSB，也就是36000代表360°，
 * 
 * @param dev 
 * @param angle_value 
 * @return int 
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
    uint8_t gear_ratio = config->common.gear_ratio;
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
 * @brief 多电机下的混合命令，motor_command就是单电机下的控制命令
          支持0x9A,0x9B,0x9C,0x80,0x88,0x81。其他暂不支持
 * 
 * @param dev 
 * @param motor_command 
 * @return int 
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
    key = k_spin_lock(&data->lock);
    memset(data->motor_data.tx_data, 0, 8); // 先清零，避免之前的控制命令对这次控制造成影响
    data->motor_data.tx_data[0] = (uint8_t)(motor_command & 0xFF);
    data->motor_data.tx_data[1] = (uint8_t)(0x00);
    k_spin_unlock(&data->lock, key);
    return 0;

}

#endif // LK_PROTOCOL_H
