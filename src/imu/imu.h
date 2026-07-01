#pragma once

#include <stdint.h>
#include <stddef.h>

#define IMU_RAW_READ_RATE_HZ       6144u
#define IMU_AVERAGING_FACTOR       3u
#define IMU_OUTPUT_RATE_HZ         (IMU_RAW_READ_RATE_HZ / IMU_AVERAGING_FACTOR)
#define IMU_BATCH_SAMPLE_COUNT     100u

struct imu_accel_sample {
    int16_t x;
    int16_t y;
    int16_t z;
    int16_t magnitude;
};

enum imu_stream_channel {
    IMU_STREAM_ALL = 0x01,
    IMU_STREAM_MAG = 0x02,
    IMU_STREAM_X   = 0x03,
    IMU_STREAM_Y   = 0x04,
    IMU_STREAM_Z   = 0x05,
};

int imu_init(void);

/*
 * Read one raw accelerometer sample from the sensor.
 *
 * This corresponds to one SPI read of OUTX/OUTY/OUTZ in the Arduino sketch.
 */
int imu_read_raw_xyz(int16_t *x, int16_t *y, int16_t *z);

/*
 * Push one raw read into the averaging accumulator.
 *
 * Returns:
 *   1 if a new averaged output sample was produced
 *   0 if more raw reads are still needed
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
 * Same for X/Y/Z.
 */
size_t imu_pack_samples(const struct imu_accel_sample *samples,
                        size_t sample_count,
                        enum imu_stream_channel channel,
                        int16_t *out_words,
                        size_t out_word_capacity);