#include <stdint.h>
#include <stddef.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "imu.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#define RAW_READ_HZ             6144U
//#define RAW_READ_HZ 300U
#define PACKET_SAMPLE_COUNT     100U
#define VALUES_PER_SAMPLE       4U

#define PACKET_VALUE_COUNT      (PACKET_SAMPLE_COUNT * VALUES_PER_SAMPLE)
#define PACKET_BYTE_COUNT       (PACKET_VALUE_COUNT * sizeof(int16_t))

#define RATE_LOG_INTERVAL_MS 5000U

static struct imu_accel_sample sample_buffer[PACKET_SAMPLE_COUNT];
static int16_t sample_packet[PACKET_VALUE_COUNT];

static void emit_packet(uint32_t packet_count)
{
    ARG_UNUSED(packet_count);
}

int main(void)
{
    int err;
    int ret;

    struct imu_accel_sample sample;

    uint16_t packet_sample_index = 0;

    uint32_t raw_read_count = 0;
    uint32_t output_sample_count = 0;
    uint32_t packet_count = 0;
    uint32_t packet_rate_count = 0;
    uint32_t timing_overrun_count = 0;
    uint32_t pack_error_count = 0;

    int64_t last_rate_log_ms;

    uint32_t cycles_per_sec;
    uint32_t raw_period_cycles;
    uint32_t raw_period_remainder;
    uint32_t raw_period_accumulator = 0;
    uint32_t next_cycle;

    LOG_INF("RS Nexus N3 HDR Dot streaming test starting");
    LOG_INF("Build date: %s %s", __DATE__, __TIME__);

    err = imu_init();
    if (err != 0) {
        LOG_ERR("imu_init failed: %d", err);
        return 0;
    }

    LOG_INF("imu_init OK");
    k_sleep(K_SECONDS(2));

    cycles_per_sec = sys_clock_hw_cycles_per_sec();
    raw_period_cycles = cycles_per_sec / RAW_READ_HZ;
    raw_period_remainder = cycles_per_sec % RAW_READ_HZ;

    LOG_INF("Target raw poll rate: %u Hz", RAW_READ_HZ);
    LOG_INF("Averaging factor: %u", IMU_AVERAGING_FACTOR);
    LOG_INF("Target output sample rate: %u Hz", RAW_READ_HZ / IMU_AVERAGING_FACTOR);
    LOG_INF("Packet samples: %u", PACKET_SAMPLE_COUNT);
    LOG_INF("Packet bytes: %u", PACKET_BYTE_COUNT);
    LOG_INF("Expected packet rate: 20.48 Hz");

    last_rate_log_ms = k_uptime_get();
    next_cycle = k_cycle_get_32();

    while (1) {
        ret = imu_poll_accel_sample(&sample);

        if (ret < 0) {
            LOG_ERR("imu_poll_accel_sample failed: %d", ret);
            k_sleep(K_MSEC(10));
            next_cycle = k_cycle_get_32();
            continue;
        }

        raw_read_count++;

        /*
         * imu_poll_accel_sample() returns:
         *   0 = not enough raw samples yet
         *   1 = averaged output sample ready
         */
        if (ret == 1) {
            sample_buffer[packet_sample_index] = sample;

            packet_sample_index++;
            output_sample_count++;

            if (packet_sample_index >= PACKET_SAMPLE_COUNT) {
                size_t packed_words;

                packed_words = imu_pack_samples(
                    sample_buffer,
                    PACKET_SAMPLE_COUNT,
                    IMU_STREAM_ALL,
                    sample_packet,
                    PACKET_VALUE_COUNT
                );

                if (packed_words != PACKET_VALUE_COUNT) {
                    pack_error_count++;
                } else {
                    packet_count++;
                    packet_rate_count++;
                    emit_packet(packet_count);
                }

                packet_sample_index = 0;
            }
        }

        uint32_t elapsed_ms;

        int64_t now_ms = k_uptime_get();

        if ((now_ms - last_rate_log_ms) >= RATE_LOG_INTERVAL_MS) {
            elapsed_ms = (uint32_t)(now_ms - last_rate_log_ms);

            LOG_INF("Rates: raw_reads=%u/sec output=%u/sec packets=%u/sec overruns=%u pack_errors=%u total_packets=%u",
                    (raw_read_count * 1000U) / elapsed_ms,
                    (output_sample_count * 1000U) / elapsed_ms,
                    (packet_rate_count * 1000U) / elapsed_ms,
                    timing_overrun_count,
                    pack_error_count,
                    packet_count);

            raw_read_count = 0;
            output_sample_count = 0;
            packet_rate_count = 0;
            timing_overrun_count = 0;
            pack_error_count = 0;
            last_rate_log_ms = now_ms;
        }

        uint32_t period_cycles_this_loop;
        uint32_t now_cycle;

        period_cycles_this_loop = raw_period_cycles;

        raw_period_accumulator += raw_period_remainder;

        if (raw_period_accumulator >= RAW_READ_HZ) {
            period_cycles_this_loop++;
            raw_period_accumulator -= RAW_READ_HZ;
        }

        next_cycle += period_cycles_this_loop;

        while ((int32_t)(k_cycle_get_32() - next_cycle) < 0) {
            /*
            * Tight timing test: no yield.
            */
        }

        now_cycle = k_cycle_get_32();

        if ((int32_t)(now_cycle - next_cycle) > (int32_t)period_cycles_this_loop) {
            timing_overrun_count++;
            next_cycle = now_cycle;
            raw_period_accumulator = 0;
        }
    }

    return 0;
}