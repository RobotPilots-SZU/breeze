#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <drivers/bldcm/bldcm.h>
#include <errno.h>
#include <math.h>

LOG_MODULE_REGISTER(app, LOG_LEVEL_INF);

struct sample_motor {
    const struct device *dev;
    bool needs_enable;
};

static const sample_motor motors[] = {
    { DEVICE_DT_GET(DT_NODELABEL(chassis_fl)), false },
    { DEVICE_DT_GET(DT_NODELABEL(chassis_fr)), false },
    { DEVICE_DT_GET(DT_NODELABEL(arm_joint1)), false },
    { DEVICE_DT_GET(DT_NODELABEL(arm_joint2)), true },
};

/* The generic torque API uses output-shaft N·m for all motors. */
static constexpr float torque_amplitude = 0.15f;
static constexpr float phase_step = 0.1f;
static constexpr float two_pi = 6.28318530718f;

static void log_feedback(const struct device *dev)
{
    motor_report_t report{};
    motor_get_report(dev, &report);

    if (report.valid_mask == 0U) {
        return;
    }

    if ((report.valid_mask & MOTOR_REPORT_VALID_ANGLE) != 0U) {
        LOG_INF("%s angle=%.2f deg", dev->name, (double)report.angle);
    }
    if ((report.valid_mask & MOTOR_REPORT_VALID_SPEED) != 0U) {
        LOG_INF("%s speed=%.2f rpm", dev->name, (double)report.speed);
    }
    if ((report.valid_mask & MOTOR_REPORT_VALID_TORQUE) != 0U) {
        LOG_INF("%s torque=%.2f N m", dev->name, (double)report.torque);
    }
    if ((report.valid_mask & MOTOR_REPORT_VALID_TEMPERATURE) != 0U) {
        LOG_INF("%s temperature=%d C", dev->name, (int)report.temp);
    }
}

int main(void)
{
    for (const auto &motor : motors) {
        if (!device_is_ready(motor.dev)) {
            LOG_ERR("Motor %s is not ready", motor.dev->name);
            return -ENODEV;
        }

        int ret = motor_set_torque(motor.dev, 0.0f);
        if (ret < 0) {
            LOG_ERR("Motor %s cannot accept a command: %d", motor.dev->name, ret);
            return ret;
        }

        if (motor.needs_enable) {
            ret = motor_enable(motor.dev);
            if (ret < 0) {
                LOG_ERR("Failed to enable motor %s: %d", motor.dev->name, ret);
                return ret;
            }
        }
    }

    float phase = 0.0f;
    while (true) {
        float wave = sinf(phase);
        for (const auto &motor : motors) {
            int ret = motor_set_torque(motor.dev, torque_amplitude * wave);
            if (ret < 0) {
                LOG_ERR("Failed to command motor %s: %d", motor.dev->name, ret);
                return ret;
            }
            log_feedback(motor.dev);
        }

        phase += phase_step;
        if (phase >= two_pi) {
            phase -= two_pi;
        }
        k_sleep(K_MSEC(100));
    }
}
