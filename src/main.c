#include <stdint.h>
#include <stddef.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "imu.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#define RAW_READ_HZ             6144U
//#define RAW_READ_HZ             300U
#define AVERAGE_GROUP_SIZE      3
#define OUTPUT_SAMPLE_HZ        (RAW_READ_HZ / AVERAGE_GROUP_SIZE)

#define PACKET_SAMPLE_COUNT     100U
#define VALUES_PER_SAMPLE       4U

#define PACKET_VALUE_COUNT      (PACKET_SAMPLE_COUNT * VALUES_PER_SAMPLE)
#define PACKET_BYTE_COUNT       (PACKET_VALUE_COUNT * sizeof(int16_t))

/*
 * Packet layout matches Arduino command 0x01:
 *
 * sample 0: x, y, z, magnitude
 * sample 1: x, y, z, magnitude
 * ...
 * sample 99: x, y, z, magnitude
 *
 * int16_t values, little-endian on nRF52840.
 */
static int16_t sample_packet[PACKET_VALUE_COUNT];

static int32_t integer_sqrt(int32_t value)
{
    int32_t op = value;
    int32_t result = 0;
    int32_t one = 1L << 30;

    while (one > op) {
        one >>= 2;
    }

    while (one != 0) {
        if (op >= result + one) {
            op -= result + one;
            result += 2 * one;
        }

        result >>= 1;
        one >>= 2;
    }

    return result;
}

static int16_t compute_magnitude(int16_t x, int16_t y, int16_t z)
{
    int32_t xx = (int32_t)x * (int32_t)x;
    int32_t yy = (int32_t)y * (int32_t)y;
    int32_t zz = (int32_t)z * (int32_t)z;

    int32_t magnitude = integer_sqrt(xx + yy + zz);

    if (magnitude > INT16_MAX) {
        return INT16_MAX;
    }

    return (int16_t)magnitude;
}

static void pack_sample(
    uint16_t sample_index,
    const struct imu_accel_sample *sample
)
{
    uint16_t base = sample_index * VALUES_PER_SAMPLE;

    sample_packet[base + 0] = sample->x;
    sample_packet[base + 1] = sample->y;
    sample_packet[base + 2] = sample->z;
    sample_packet[base + 3] = sample->magnitude;
}

static void emit_packet(uint32_t packet_count)
{
    const uint8_t *payload = (const uint8_t *)sample_packet;
    size_t payload_len = sizeof(sample_packet);

    /*
     * Output send goes here later.
     *
     * Example:
     * sensor_output_send(payload, payload_len);
     */

    ARG_UNUSED(payload);
    ARG_UNUSED(payload_len);

    /*
     * Do not log every packet forever.
     * At 20.48 packets/sec that becomes noisy and affects timing.
     */
    if ((packet_count <= 5U) || ((packet_count % 20U) == 0U)) {
        LOG_INF("Packet ready: packet=%u samples=%u bytes=%u first=[%d,%d,%d,%d]",
                packet_count,
                PACKET_SAMPLE_COUNT,
                PACKET_BYTE_COUNT,
                sample_packet[0],
                sample_packet[1],
                sample_packet[2],
                sample_packet[3]);
    }
}

int main(void)
{
    int err;
    int ret;

    struct imu_accel_sample raw_sample;
    struct imu_accel_sample averaged_sample;

    int32_t acc_x = 0;
    int32_t acc_y = 0;
    int32_t acc_z = 0;

    uint8_t average_count = 0;
    uint16_t packet_sample_index = 0;

    uint32_t raw_read_count = 0;
    uint32_t output_sample_count = 0;
    uint32_t packet_count = 0;
    uint32_t missed_timing_count = 0;

    int64_t last_rate_log_ms;

    uint32_t cycles_per_sec;
    uint32_t raw_period_cycles;
    uint32_t next_cycle;

    LOG_INF("RS Nexus N3 HDR Dot streaming test starting");
    LOG_INF("Build date: %s %s", __DATE__, __TIME__);

    err = imu_init();
    if (err != 0) {
        LOG_ERR("imu_init failed: %d", err);
        return 0;
    }

    LOG_INF("imu_init OK");

    cycles_per_sec = sys_clock_hw_cycles_per_sec();
    raw_period_cycles = cycles_per_sec / RAW_READ_HZ;

    LOG_INF("Target raw read rate: %u Hz", RAW_READ_HZ);
    LOG_INF("Average group size: %u", AVERAGE_GROUP_SIZE);
    LOG_INF("Target output sample rate: %u Hz", OUTPUT_SAMPLE_HZ);
    LOG_INF("Packet samples: %u", PACKET_SAMPLE_COUNT);
    LOG_INF("Packet bytes: %u", PACKET_BYTE_COUNT);
    LOG_INF("Expected packet rate: 20.48 Hz");

    last_rate_log_ms = k_uptime_get();
    next_cycle = k_cycle_get_32();

    while (1) {
        ret = imu_read_accel_sample(&raw_sample);
        if (ret != 0) {
            LOG_ERR("imu_read_accel_sample failed: %d", ret);

            /*
             * Avoid hammering the log if something goes wrong.
             */
            k_sleep(K_MSEC(10));
            next_cycle = k_cycle_get_32();
            continue;
        }

        raw_read_count++;

        if ((raw_read_count % 100U) == 0U) {
            LOG_INF("Raw sample: x=%d y=%d z=%d mag=%d",
                    raw_sample.x,
                    raw_sample.y,
                    raw_sample.z,
                    raw_sample.magnitude);
        }

        /*
         * Match Arduino:
         *
         * Accumulate raw x/y/z values.
         * Every 3 raw reads, average x/y/z.
         * Then compute magnitude from the averaged x/y/z.
         */
        acc_x += raw_sample.x;
        acc_y += raw_sample.y;
        acc_z += raw_sample.z;
        average_count++;

        if (average_count >= AVERAGE_GROUP_SIZE) {
            averaged_sample.x = (int16_t)(acc_x / AVERAGE_GROUP_SIZE);
            averaged_sample.y = (int16_t)(acc_y / AVERAGE_GROUP_SIZE);
            averaged_sample.z = (int16_t)(acc_z / AVERAGE_GROUP_SIZE);
            averaged_sample.magnitude = compute_magnitude(
                averaged_sample.x,
                averaged_sample.y,
                averaged_sample.z
            );

            acc_x = 0;
            acc_y = 0;
            acc_z = 0;
            average_count = 0;

            if (packet_sample_index == 0U) {
                LOG_INF("First averaged sample before pack: x=%d y=%d z=%d mag=%d",
                        averaged_sample.x,
                        averaged_sample.y,
                        averaged_sample.z,
                        averaged_sample.magnitude);
            }

            pack_sample(packet_sample_index, &averaged_sample);

            packet_sample_index++;
            output_sample_count++;

            if (packet_sample_index >= PACKET_SAMPLE_COUNT) {
                packet_count++;
                emit_packet(packet_count);
                packet_sample_index = 0;
            }
        }

        /*
         * Once-per-second rate report.
         */
        int64_t now_ms = k_uptime_get();
        if ((now_ms - last_rate_log_ms) >= 1000) {
            LOG_INF("Rates: raw=%u/sec output=%u/sec packets=%u/sec missed=%u",
                    raw_read_count,
                    output_sample_count,
                    packet_count,
                    missed_timing_count);

            raw_read_count = 0;
            output_sample_count = 0;
            packet_count = 0;
            missed_timing_count = 0;
            last_rate_log_ms = now_ms;
        }

        /*
         * Arduino-equivalent pacing:
         *
         * 6144 raw reads/sec = one raw read every ~162.76 us.
         *
         * This will only hit the target once the read path is fast enough.
         * The Zephyr sensor API path may still top out below 6144 Hz.
         */
        next_cycle += raw_period_cycles;

        while ((int32_t)(k_cycle_get_32() - next_cycle) < 0) {
            /*
             * Busy wait to maintain sub-millisecond timing.
             */
        }

        /*
         * If the read path is too slow, avoid falling permanently behind.
         */
        if ((int32_t)(k_cycle_get_32() - next_cycle) > (int32_t)raw_period_cycles) {
            missed_timing_count++;
            next_cycle = k_cycle_get_32();
        }
    }

    return 0;
}