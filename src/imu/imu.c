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
#include <zephyr/drivers/spi.h>

LOG_MODULE_REGISTER(imu, LOG_LEVEL_INF);

#define IMU_NODE DT_NODELABEL(lsm6dso32) // the actual sensor 

#if !DT_NODE_HAS_STATUS(IMU_NODE, okay)
#error "Devicetree node label lsm6dso32 must point to an enabled LSM6DSO32 sensor node"
#endif

//get the Zephyr device object for the IMU sensor
static const struct device *const imu_dev = DEVICE_DT_GET(IMU_NODE);

#define LSM6DSO32_REG_OUTX_L_A          0x28
#define LSM6DSO32_SPI_READ              0x80

/*
 * Current devicetree config uses accel-range = <LSM6DSO_DT_FS_4G>.
 * LSM6DSO32 4g sensitivity is 0.122 mg/LSB.
 */
#define LSM6DSO32_ACCEL_MG_PER_LSB_NUM  122
#define LSM6DSO32_ACCEL_MG_PER_LSB_DEN  1000

static const struct spi_dt_spec imu_spi = SPI_DT_SPEC_GET(
    IMU_NODE,
    SPI_WORD_SET(8) | SPI_TRANSFER_MSB,
    0
);

// helpers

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

static int16_t accel_raw_to_mg(int16_t raw)
{
    int32_t mg;

    mg = (int32_t)raw * LSM6DSO32_ACCEL_MG_PER_LSB_NUM;

    if (mg >= 0) {
        mg += LSM6DSO32_ACCEL_MG_PER_LSB_DEN / 2;
    } else {
        mg -= LSM6DSO32_ACCEL_MG_PER_LSB_DEN / 2;
    }

    mg /= LSM6DSO32_ACCEL_MG_PER_LSB_DEN;

    return clamp_i16(mg);
}

//end of helpers

int imu_init(void)
{
    if (!device_is_ready(imu_dev)) {
        LOG_ERR("IMU device not ready");
        return -ENODEV;
    }

    LOG_INF("IMU device is ready");

    return 0;
}

static int imu_fast_read_raw_sample(struct imu_axes_sample *out)
{
    int ret;

    uint8_t tx_buf_data[7] = {
        LSM6DSO32_SPI_READ | LSM6DSO32_REG_OUTX_L_A,
        0,
        0,
        0,
        0,
        0,
        0
    };

    uint8_t rx_buf_data[7] = {0};

    const struct spi_buf tx_buf = {
        .buf = tx_buf_data,
        .len = sizeof(tx_buf_data),
    };

    const struct spi_buf rx_buf = {
        .buf = rx_buf_data,
        .len = sizeof(rx_buf_data),
    };

    const struct spi_buf_set tx = {
        .buffers = &tx_buf,
        .count = 1,
    };

    const struct spi_buf_set rx = {
        .buffers = &rx_buf,
        .count = 1,
    };

    if (out == NULL) {
        return -EINVAL;
    }

    if (!spi_is_ready_dt(&imu_spi)) {
        return -ENODEV;
    }

    ret = spi_transceive_dt(&imu_spi, &tx, &rx);
    if (ret != 0) {
        return ret;
    }

    out->x = (int16_t)((uint16_t)rx_buf_data[1] |
                       ((uint16_t)rx_buf_data[2] << 8));

    out->y = (int16_t)((uint16_t)rx_buf_data[3] |
                       ((uint16_t)rx_buf_data[4] << 8));

    out->z = (int16_t)((uint16_t)rx_buf_data[5] |
                       ((uint16_t)rx_buf_data[6] << 8));

    return 0;
}

int imu_read_axes_sample(struct imu_axes_sample *out)
{
    int ret;
    struct imu_axes_sample raw;

    if (out == NULL) {
        return -EINVAL;
    }

    ret = imu_fast_read_raw_sample(&raw);
    if (ret != 0) {
        return ret;
    }

    out->x = accel_raw_to_mg(raw.x);
    out->y = accel_raw_to_mg(raw.y);
    out->z = accel_raw_to_mg(raw.z);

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

size_t imu_values_per_sample(enum imu_stream_mode mode)
{
    switch (mode) {
    case IMU_STREAM_ALL:
        return 4;
    case IMU_STREAM_XYZ:
        return 3;
    case IMU_STREAM_MAG:
    case IMU_STREAM_X:
    case IMU_STREAM_Y:
    case IMU_STREAM_Z:
        return 1;
    default:
        return 0;
    }
}

size_t imu_bytes_per_sample(enum imu_stream_mode mode)
{
    size_t values_per_sample = imu_values_per_sample(mode);

    return values_per_sample * sizeof(int16_t);
}

size_t imu_samples_per_packet(enum imu_stream_mode mode,
                              size_t max_payload_bytes)
{
    size_t bytes_per_sample = imu_bytes_per_sample(mode);

    if (bytes_per_sample == 0U) {
        return 0;
    }

    return max_payload_bytes / bytes_per_sample;
}

size_t imu_pack_samples(const struct imu_accel_sample *samples,
                        size_t sample_count,
                        enum imu_stream_mode mode,
                        int16_t *out_words,
                        size_t out_word_capacity)
{
    size_t words_per_sample = imu_values_per_sample(mode);

    if (!samples || !out_words || words_per_sample == 0U) {
        return 0;
    }

    if (out_word_capacity < sample_count * words_per_sample) {
        return 0;
    }

    for (size_t i = 0; i < sample_count; i++) {
        switch (mode) {
        case IMU_STREAM_ALL:
            out_words[i * 4 + 0] = samples[i].x;
            out_words[i * 4 + 1] = samples[i].y;
            out_words[i * 4 + 2] = samples[i].z;
            out_words[i * 4 + 3] = samples[i].magnitude;
            break;

        case IMU_STREAM_XYZ:
            out_words[i * 3 + 0] = samples[i].x;
            out_words[i * 3 + 1] = samples[i].y;
            out_words[i * 3 + 2] = samples[i].z;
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
