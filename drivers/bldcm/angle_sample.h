#ifndef BREEZE_BLDCM_ANGLE_SAMPLE_H
#define BREEZE_BLDCM_ANGLE_SAMPLE_H

#include <drivers/bldcm/bldcm.h>

static inline bool motor_angle_sample_fresh(const motor_angle_sample_t *sample, uint64_t now)
{
    return sample->epoch != 0 &&
           now - sample->timestamp_ms <= CONFIG_BLDCM_HEARTBEAT_OFFLINE_TIMEOUT_MS;
}

/* Called under the device lock, once per accepted position sample. */
static inline bool motor_angle_sample_update(motor_angle_sample_t *sample, uint64_t now, bool reset)
{
    bool continuous = !reset && motor_angle_sample_fresh(sample, now);
    if (!continuous) {
        ++sample->epoch;
        if (sample->epoch == 0) {
            sample->epoch = 1;
        }
    }
    sample->timestamp_ms = now;
    ++sample->sequence;
    return continuous;
}

#endif
