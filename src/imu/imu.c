/* This module uses the actual LSM6DSO32 Zephyr sensor device.
 * The SPI/register details are handled by Zephyr’s driver.
 */


#include "imu.h"

#include <errno.h>
#include <stdint.h>
#include <stdbool.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(imu, LOG_LEVEL_INF);

#define IMU_NODE DT_NODELABEL(lsm6dso32) // the actual sensor 

#if !DT_NODE_HAS_STATUS(IMU_NODE, okay)
#error "Devicetree node label lsm6dso32 must point to an enabled LSM6DSO32 sensor node"
#endif

//get the Zephyr device object for the IMU sensor
static const struct device *const imu_dev = DEVICE_DT_GET(IMU_NODE);

// helpers

static int32_t sensor_value_to_mg(const struct sensor_value *val)
{
    /*
     * rs_sensor_value_to_milli() gives milli-m/s^2.
     *
     *   1 g  = 9.80665 m/s^2
     *   1 g  = 1000 mg
     *
     * Approx:
     *   mg = milli_m_s2 * 1000 / 9807
    */
    int64_t milli_ms2;
    int64_t mg;

    /*
     * sensor_value = val1 + val2 / 1,000,000
     * Convert to milli m/s^2 first.
     */
    milli_ms2 = ((int64_t)val->val1 * 1000) + ((int64_t)val->val2 / 1000);

    /*
     * 1 g ~= 9.807 m/s^2
     * 1000 mg ~= 9807 milli m/s^2
     */
    mg = milli_ms2 * 1000 / 9807;

    if (mg > INT32_MAX) {
        return INT32_MAX;
    }

    if (mg < INT32_MIN) {
        return INT32_MIN;
    }

    return (int32_t)mg;
}


static int16_t clamp_i16(int32_t value)
{
    if (value > INT16_MAX) {
        return INT16_MAX;
    }

    if (value < INT16_MIN) {
        return INT16_MIN;
    }

    return (int16_t)value;
}

static uint32_t isqrt_u64(uint64_t value)
{
    uint64_t op = value;
    uint64_t res = 0;
    uint64_t one = 1ULL << 62;

    /*
     * Move 'one' to the highest power of four <= value.
     */
    while (one > op) {
        one >>= 2;
    }

    /*
     * Integer square-root using the binary restoring method.
     *
     * Returns floor(sqrt(value)).
     */
    while (one != 0) {
        if (op >= res + one) {
            op -= res + one;
            res = (res >> 1) + one;
        } else {
            res >>= 1;
        }

        one >>= 2;
    }

    return (uint32_t)res;
}

static int16_t compute_magnitude_i16(int32_t x, int32_t y, int32_t z)
{
    uint64_t mag_sq;
    uint32_t mag_mg;

    mag_sq =
        (uint64_t)((int64_t)x * x) +
        (uint64_t)((int64_t)y * y) +
        (uint64_t)((int64_t)z * z);

    mag_mg = isqrt_u64(mag_sq);

    return clamp_i16((int32_t)mag_mg);
}

int imu_init(void)
{
    if (!device_is_ready(imu_dev)) {
        LOG_ERR("IMU device not ready");
        return -ENODEV;
    }

    LOG_INF("IMU device is ready");

    return 0;
}


int imu_read_axes_sample(struct imu_axes_sample *out)
{
    struct sensor_value accel[3];
    int32_t x_mg;
    int32_t y_mg;
    int32_t z_mg;
    int ret;

    if (!out) {
        return -EINVAL;
    }


    ret = sensor_sample_fetch(imu_dev);
    if (ret != 0) {
        LOG_WRN("sensor_sample_fetch failed: %d", ret);
        return ret;
    }

    ret = sensor_channel_get(imu_dev, SENSOR_CHAN_ACCEL_XYZ, accel);
    if (ret != 0) {
        LOG_WRN("sensor_channel_get accel failed: %d", ret);
        return ret;
    }

    /*
     * Convert each Zephyr accel value from m/s^2 to mg.
    */
    x_mg = sensor_value_to_mg(&accel[0]);
    y_mg = sensor_value_to_mg(&accel[1]);
    z_mg = sensor_value_to_mg(&accel[2]);

    out->x = clamp_i16(x_mg);
    out->y = clamp_i16(y_mg);
    out->z = clamp_i16(z_mg);

    return 0;
}

/*
    call imu_read_accel_sample()
    accumulate x/y/z for 3 reads
    produce one averaged sample
    compute averaged magnitude
    return 1 only when an output sample is ready
*/

int imu_poll_accel_sample(struct imu_accel_sample *out)
{
    if (!out) {
        return -EINVAL;
    }

    static uint8_t sample_count;
    static int32_t sum_x;
    static int32_t sum_y;
    static int32_t sum_z;

    struct imu_axes_sample sample;
    int32_t avg_x;
    int32_t avg_y;
    int32_t avg_z;
    int ret;

    ret = imu_read_axes_sample(&sample);
    if (ret != 0) {
        return ret;
    }

    sum_x += sample.x;
    sum_y += sample.y;
    sum_z += sample.z;
    sample_count++;

    if (sample_count < IMU_AVERAGING_FACTOR) {
        return 0;
    }

    avg_x = sum_x / IMU_AVERAGING_FACTOR;
    avg_y = sum_y / IMU_AVERAGING_FACTOR;
    avg_z = sum_z / IMU_AVERAGING_FACTOR;

    out->x = clamp_i16(avg_x);
    out->y = clamp_i16(avg_y);
    out->z = clamp_i16(avg_z);
    out->magnitude = compute_magnitude_i16(avg_x, avg_y, avg_z);

    sum_x = 0;
    sum_y = 0;
    sum_z = 0;
    sample_count = 0;

    return 1;
}

size_t imu_pack_samples(const struct imu_accel_sample *samples,
                        size_t sample_count,
                        enum imu_stream_channel channel,
                        int16_t *out_words,
                        size_t out_word_capacity)
{
    size_t words_per_sample;

    if (!samples || !out_words) {
        return 0;
    }

    switch (channel) {
    case IMU_STREAM_ALL:
        words_per_sample = 4;
        break;

    case IMU_STREAM_MAG:
    case IMU_STREAM_X:
    case IMU_STREAM_Y:
    case IMU_STREAM_Z:
        words_per_sample = 1;
        break;

    default:
        return 0;
    }

    if (out_word_capacity < sample_count * words_per_sample) {
        return 0;
    }

    for (size_t i = 0; i < sample_count; i++) {
        switch (channel) {
        case IMU_STREAM_ALL:
            out_words[i * 4 + 0] = samples[i].x;
            out_words[i * 4 + 1] = samples[i].y;
            out_words[i * 4 + 2] = samples[i].z;
            out_words[i * 4 + 3] = samples[i].magnitude;
            break;

        case IMU_STREAM_MAG:
            out_words[i] = samples[i].magnitude;
            break;

        case IMU_STREAM_X:
            out_words[i] = samples[i].x;
            break;

        case IMU_STREAM_Y:
            out_words[i] = samples[i].y;
            break;

        case IMU_STREAM_Z:
            out_words[i] = samples[i].z;
            break;

        default:
            return 0;
        }
    }

    return sample_count * words_per_sample;
}