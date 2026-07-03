#pragma once

#include <stdint.h>
#include <stddef.h>

#define IMU_RAW_READ_RATE_HZ       6144u
#define IMU_AVERAGING_FACTOR       3
#define IMU_OUTPUT_RATE_HZ         (IMU_RAW_READ_RATE_HZ / IMU_AVERAGING_FACTOR)
#define IMU_BATCH_SAMPLE_COUNT     100u

struct imu_axes_sample {
    int16_t x;
    int16_t y;
    int16_t z;
};

struct imu_accel_sample {
    int16_t x;
    int16_t y;
    int16_t z;
    int16_t magnitude;
};

enum imu_stream_mode {
    IMU_STREAM_ALL = 0x01,
    IMU_STREAM_MAG = 0x02,
    IMU_STREAM_X   = 0x03,
    IMU_STREAM_Y   = 0x04,
    IMU_STREAM_Z   = 0x05,
    IMU_STREAM_XYZ = 0x06,
};

int imu_init(void);

/*
 * Read one accelerometer sample through the Zephyr sensor API.
 *
 * The driver returns acceleration in m/s^2. This function converts the
 * values to mg and computes the vector magnitude in mg.
 *
 * Returns:
 *   0        on success
 *   -EINVAL  if out is NULL
 *   -errno   if the sensor fetch/read fails
 */
int imu_read_axes_sample(struct imu_axes_sample *out);


/*
 * Push one accelerometer read into the averaging accumulator.
 *
 * This preserves the Arduino sketch structure:
 *   - read at IMU_RAW_READ_RATE_HZ
 *   - average IMU_AVERAGING_FACTOR reads
 *   - produce one output sample at IMU_OUTPUT_RATE_HZ
 *
 * Returns:
 *   1 if a new averaged output sample was produced
 *   0 if more reads are still needed
 *  <0 on error
 */
int imu_poll_accel_sample(struct imu_accel_sample *out);

/*
 * Serialize samples into the same layout as the Arduino BLE payload.
 *
 * IMU_STREAM_ALL produces:
 *   x0, y0, z0, mag0, x1, y1, z1, mag1, ...
 *
 * IMU_STREAM_MAG produces:
 *   mag0, mag1, mag2, ...
 *
 * IMU_STREAM_XYZ produces:
 *   x0, y0, z0, x1, y1, z1, ...
 *
 * Same for X/Y/Z.
 */
size_t imu_values_per_sample(enum imu_stream_mode mode);
size_t imu_bytes_per_sample(enum imu_stream_mode mode);
size_t imu_samples_per_packet(enum imu_stream_mode mode,
                              size_t max_payload_bytes);

size_t imu_pack_samples(const struct imu_accel_sample *samples,
                        size_t sample_count,
                        enum imu_stream_mode mode,
                        int16_t *out_words,
                        size_t out_word_capacity);
