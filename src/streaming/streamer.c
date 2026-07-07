#include "streamer.h"

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "timebase.h"
#include <zephyr/sys/byteorder.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "imu.h"
#include "imu_measurement_service.h"
#include "status_led.h"

LOG_MODULE_REGISTER(streamer, LOG_LEVEL_INF);

#define RAW_READ_HZ                  6144U
#define RATE_LOG_INTERVAL_MS         5000U
#define ACQ_THREAD_STACK_SIZE        2048U
#define PROCESS_THREAD_STACK_SIZE    2048U
#define ACQ_THREAD_PRIORITY          0
#define PROCESS_THREAD_PRIORITY      1
#define ACQ_RING_CAPACITY            1024U
#define BLE_TIMESTAMP_HEADER_BYTES   4U

struct acquisition_stats {
    uint32_t raw_reads;
    uint32_t output_samples;
    uint32_t timing_overruns;
    uint32_t queue_overruns;
    uint32_t poll_errors;
};

struct streamer_runtime {
    struct streamer_config config;
    uint32_t batch_start_timestamp_us;
    size_t values_per_sample;
    size_t bytes_per_sample;
    size_t samples_per_notification;
    bool running;
    uint16_t packet_sample_index;
    uint32_t packets_sent;
    uint32_t packets_dropped;
    uint32_t notify_failures;
    uint32_t pack_errors;
    uint32_t ble_payload_byte_count;
    uint32_t ble_sample_count;
    uint32_t ble_notification_count;
};

static struct streamer_runtime runtime;
static struct acquisition_stats acquisition_stats;

static struct imu_accel_sample acquisition_ring[ACQ_RING_CAPACITY];
static struct imu_accel_sample sample_buffer[IMU_BATCH_SAMPLE_COUNT];
static int16_t sample_packet[IMU_BATCH_SAMPLE_COUNT * 4U];

static volatile uint16_t acquisition_ring_write_index;
static volatile uint16_t acquisition_ring_read_index;

static struct k_sem acquisition_sem;
static struct k_thread acquisition_thread_data;
static struct k_thread processing_thread_data;
K_THREAD_STACK_DEFINE(acquisition_thread_stack, ACQ_THREAD_STACK_SIZE);
K_THREAD_STACK_DEFINE(processing_thread_stack, PROCESS_THREAD_STACK_SIZE);

static const char *stream_mode_name(enum imu_stream_mode mode)
{
    switch (mode) {
    case IMU_STREAM_ALL:
        return "ALL";
    case IMU_STREAM_MAG:
        return "MAG";
    case IMU_STREAM_X:
        return "X";
    case IMU_STREAM_Y:
        return "Y";
    case IMU_STREAM_Z:
        return "Z";
    case IMU_STREAM_XYZ:
        return "XYZ";
    default:
        return "UNKNOWN";
    }
}

static bool acquisition_ring_push(const struct imu_accel_sample *sample)
{
    unsigned int key;
    uint16_t next_write_index;

    if (sample == NULL) {
        return false;
    }

    key = irq_lock();

    next_write_index = acquisition_ring_write_index + 1U;
    if (next_write_index >= ACQ_RING_CAPACITY) {
        next_write_index = 0U;
    }

    if (next_write_index == acquisition_ring_read_index) {
        acquisition_stats.queue_overruns++;
        runtime.packets_dropped++;
        irq_unlock(key);
        return false;
    }

    acquisition_ring[acquisition_ring_write_index] = *sample;
    acquisition_ring_write_index = next_write_index;

    irq_unlock(key);

    k_sem_give(&acquisition_sem);

    return true;
}

static bool acquisition_ring_pop(struct imu_accel_sample *sample)
{
    unsigned int key;

    if (sample == NULL) {
        return false;
    }

    key = irq_lock();

    if (acquisition_ring_read_index == acquisition_ring_write_index) {
        irq_unlock(key);
        return false;
    }

    *sample = acquisition_ring[acquisition_ring_read_index];
    acquisition_ring_read_index++;

    if (acquisition_ring_read_index >= ACQ_RING_CAPACITY) {
        acquisition_ring_read_index = 0U;
    }

    irq_unlock(key);

    return true;
}

static struct acquisition_stats acquisition_stats_snapshot(void)
{
    unsigned int key;
    struct acquisition_stats snapshot;

    key = irq_lock();
    snapshot = acquisition_stats;
    irq_unlock(key);

    return snapshot;
}

static void reset_ring_state(void)
{
    unsigned int key;

    key = irq_lock();
    acquisition_ring_write_index = 0U;
    acquisition_ring_read_index = 0U;
    runtime.packet_sample_index = 0U;
    runtime.batch_start_timestamp_us = 0U;
    irq_unlock(key);

    k_sem_reset(&acquisition_sem);
}

static int validate_stream_mode(enum imu_stream_mode stream_mode, size_t max_payload_bytes)
{
    size_t values_per_sample = imu_values_per_sample(stream_mode);
    size_t sample_payload_bytes;
    size_t samples_per_notification;

    if (max_payload_bytes <= BLE_TIMESTAMP_HEADER_BYTES) {
        return -EINVAL;
    }

    sample_payload_bytes = max_payload_bytes - BLE_TIMESTAMP_HEADER_BYTES;
    samples_per_notification =
        imu_samples_per_packet(stream_mode, sample_payload_bytes);

    if ((values_per_sample == 0U) || (samples_per_notification == 0U)) {
        return -EINVAL;
    }

    if (samples_per_notification > IMU_BATCH_SAMPLE_COUNT) {
        return -EINVAL;
    }

    if ((samples_per_notification * values_per_sample) >
        (sizeof(sample_packet) / sizeof(sample_packet[0]))) {
        return -EINVAL;
    }

    return 0;
}

static void apply_stream_mode(enum imu_stream_mode stream_mode)
{
    runtime.config.stream_mode = stream_mode;
    runtime.values_per_sample = imu_values_per_sample(stream_mode);
    runtime.bytes_per_sample = imu_bytes_per_sample(stream_mode);
    runtime.samples_per_notification =
        imu_samples_per_packet(
            stream_mode,
            runtime.config.max_payload_bytes - BLE_TIMESTAMP_HEADER_BYTES
        );
}

static void acquisition_thread_entry(void *arg1, void *arg2, void *arg3)
{
    bool was_running = false;
    struct imu_accel_sample sample;
    uint32_t cycles_per_sec = sys_clock_hw_cycles_per_sec();
    uint32_t raw_period_cycles = cycles_per_sec / RAW_READ_HZ;
    uint32_t raw_period_remainder = cycles_per_sec % RAW_READ_HZ;
    uint32_t raw_period_accumulator = 0U;
    uint32_t next_cycle = k_cycle_get_32();

    ARG_UNUSED(arg1);
    ARG_UNUSED(arg2);
    ARG_UNUSED(arg3);

    while (1) {
        if (!runtime.running) {
            was_running = false;
            k_sleep(K_MSEC(20));
            continue;
        }

        if (!was_running) {
            next_cycle = k_cycle_get_32();
            raw_period_accumulator = 0U;
            was_running = true;
        }

        {
            int ret;
            uint32_t period_cycles_this_loop;
            uint32_t now_cycle;
            unsigned int key;

            ret = imu_poll_accel_sample(&sample);

            key = irq_lock();
            acquisition_stats.raw_reads++;
            irq_unlock(key);

            if (ret < 0) {
                key = irq_lock();
                acquisition_stats.poll_errors++;
                runtime.packets_dropped++;
                irq_unlock(key);

                k_sleep(K_MSEC(10));
                next_cycle = k_cycle_get_32();
                raw_period_accumulator = 0U;
                continue;
            }

            if (ret == 1) {
                key = irq_lock();
                acquisition_stats.output_samples++;
                irq_unlock(key);

                (void)acquisition_ring_push(&sample);
            }

            period_cycles_this_loop = raw_period_cycles;
            raw_period_accumulator += raw_period_remainder;

            if (raw_period_accumulator >= RAW_READ_HZ) {
                period_cycles_this_loop++;
                raw_period_accumulator -= RAW_READ_HZ;
            }

            next_cycle += period_cycles_this_loop;

            while ((int32_t)(k_cycle_get_32() - next_cycle) < 0) {
            }

            now_cycle = k_cycle_get_32();

            if ((int32_t)(now_cycle - next_cycle) > (int32_t)period_cycles_this_loop) {
                key = irq_lock();
                acquisition_stats.timing_overruns++;
                irq_unlock(key);

                next_cycle = now_cycle;
                raw_period_accumulator = 0U;
            }
        }
    }
}

static void processing_thread_entry(void *arg1, void *arg2, void *arg3)
{
    struct acquisition_stats previous_acquisition_stats = {0};
    uint32_t last_notification_total = 0U;
    int64_t last_rate_log_ms = k_uptime_get();

    ARG_UNUSED(arg1);
    ARG_UNUSED(arg2);
    ARG_UNUSED(arg3);

    while (1) {
        struct imu_accel_sample sample;
        int64_t now_ms;

        (void)k_sem_take(&acquisition_sem, K_MSEC(100));

        while (runtime.running && acquisition_ring_pop(&sample)) {
            size_t expected_packed_words;
            size_t packed_words;
            size_t packed_bytes;
            uint8_t notification_payload[sizeof(sample_packet) + BLE_TIMESTAMP_HEADER_BYTES];
            uint16_t notification_len;
            int err;

            if (runtime.packet_sample_index == 0U) {
                runtime.batch_start_timestamp_us = timebase_uptime_us32();
            }

            sample_buffer[runtime.packet_sample_index] = sample;
            runtime.packet_sample_index++;

            if (runtime.packet_sample_index < runtime.samples_per_notification) {
                continue;
            }

            expected_packed_words = runtime.samples_per_notification * runtime.values_per_sample;
            packed_words = imu_pack_samples(
                sample_buffer,
                runtime.samples_per_notification,
                runtime.config.stream_mode,
                sample_packet,
                sizeof(sample_packet) / sizeof(sample_packet[0])
            );

            if (packed_words != expected_packed_words) {
                runtime.pack_errors++;
                runtime.packets_dropped++;
                runtime.packet_sample_index = 0U;
                continue;
            }

            packed_bytes = packed_words * sizeof(sample_packet[0]);

            sys_put_le32(runtime.batch_start_timestamp_us, notification_payload);

            memcpy(&notification_payload[BLE_TIMESTAMP_HEADER_BYTES],
                sample_packet,
                packed_bytes);

            notification_len = (uint16_t)(BLE_TIMESTAMP_HEADER_BYTES + packed_bytes);

            err = imu_measurement_notify(notification_payload, notification_len);

            if (err != 0) {
                runtime.notify_failures++;
                runtime.packets_dropped++;

                if (err != -ENOTCONN) {
                    LOG_WRN("imu_measurement_notify failed: %d", err);
                }
            } else {
                runtime.packets_sent++;
                runtime.ble_notification_count++;
                runtime.ble_payload_byte_count += (uint32_t)notification_len;
                runtime.ble_sample_count += (uint32_t)runtime.samples_per_notification;
            }

            runtime.packet_sample_index = 0U;
            runtime.batch_start_timestamp_us = 0U;
        }

        now_ms = k_uptime_get();
        if ((now_ms - last_rate_log_ms) >= RATE_LOG_INTERVAL_MS) {
            struct acquisition_stats acquisition_snapshot = acquisition_stats_snapshot();
            uint32_t elapsed_ms = (uint32_t)(now_ms - last_rate_log_ms);
            uint32_t notification_count_this_interval =
                runtime.ble_notification_count - last_notification_total;
            uint32_t raw_read_count =
                acquisition_snapshot.raw_reads - previous_acquisition_stats.raw_reads;
            uint32_t output_sample_count =
                acquisition_snapshot.output_samples - previous_acquisition_stats.output_samples;
            uint32_t timing_overrun_count =
                acquisition_snapshot.timing_overruns - previous_acquisition_stats.timing_overruns;
            uint32_t queue_overrun_count =
                acquisition_snapshot.queue_overruns - previous_acquisition_stats.queue_overruns;
            uint32_t poll_error_count =
                acquisition_snapshot.poll_errors - previous_acquisition_stats.poll_errors;

            if (runtime.running) {
                LOG_INF("Rates: raw_reads=%u/sec output=%u/sec ble_notifs=%u/sec ble_bytes=%u/sec ble_samples=%u/sec mode=%s max_payload_bytes=%u samples_per_notif=%u payload_bytes=%u overruns=%u queue_overruns=%u poll_errors=%u pack_errors=%u total_notifications=%u",
                        (raw_read_count * 1000U) / elapsed_ms,
                        (output_sample_count * 1000U) / elapsed_ms,
                        (notification_count_this_interval * 1000U) / elapsed_ms,
                        (runtime.ble_payload_byte_count * 1000U) / elapsed_ms,
                        (runtime.ble_sample_count * 1000U) / elapsed_ms,
                        stream_mode_name(runtime.config.stream_mode),
                        (uint32_t)runtime.config.max_payload_bytes,
                        (uint32_t)runtime.samples_per_notification,
                        (uint32_t)(runtime.samples_per_notification * runtime.bytes_per_sample),
                        timing_overrun_count,
                        queue_overrun_count,
                        poll_error_count,
                        runtime.pack_errors,
                        runtime.ble_notification_count);
            }

            runtime.ble_payload_byte_count = 0U;
            runtime.ble_sample_count = 0U;
            runtime.pack_errors = 0U;
            previous_acquisition_stats = acquisition_snapshot;
            last_notification_total = runtime.ble_notification_count;
            last_rate_log_ms = now_ms;
        }
    }
}

int streamer_init(const struct streamer_config *config)
{
    if (config == NULL) {
        return -EINVAL;
    }

    if (validate_stream_mode(config->stream_mode, config->max_payload_bytes) != 0) {
        return -EINVAL;
    }

    runtime = (struct streamer_runtime) {
        .config = *config,
    };

    apply_stream_mode(config->stream_mode);
    reset_ring_state();

    k_sem_init(&acquisition_sem, 0, ACQ_RING_CAPACITY);

    k_thread_create(&acquisition_thread_data,
                    acquisition_thread_stack,
                    K_THREAD_STACK_SIZEOF(acquisition_thread_stack),
                    acquisition_thread_entry,
                    NULL,
                    NULL,
                    NULL,
                    ACQ_THREAD_PRIORITY,
                    0,
                    K_NO_WAIT);

    k_thread_create(&processing_thread_data,
                    processing_thread_stack,
                    K_THREAD_STACK_SIZEOF(processing_thread_stack),
                    processing_thread_entry,
                    NULL,
                    NULL,
                    NULL,
                    PROCESS_THREAD_PRIORITY,
                    0,
                    K_NO_WAIT);

    LOG_INF("Streamer initialized: mode=%s payload_limit=%u samples_per_notif=%u payload_bytes=%u output_rate=%u",
            stream_mode_name(runtime.config.stream_mode),
            (uint32_t)runtime.config.max_payload_bytes,
            (uint32_t)runtime.samples_per_notification,
            (uint32_t)(runtime.samples_per_notification * runtime.bytes_per_sample),
            IMU_OUTPUT_RATE_HZ);

    return 0;
}

int streamer_set_stream_mode(enum imu_stream_mode stream_mode)
{
    if (runtime.running) {
        return -EBUSY;
    }

    if (validate_stream_mode(stream_mode, runtime.config.max_payload_bytes) != 0) {
        return -EINVAL;
    }

    apply_stream_mode(stream_mode);

    LOG_INF("Streamer mode set to %s", stream_mode_name(runtime.config.stream_mode));

    return 0;
}

enum imu_stream_mode streamer_get_stream_mode(void)
{
    return runtime.config.stream_mode;
}

uint16_t streamer_get_output_rate_hz(void)
{
    return IMU_OUTPUT_RATE_HZ;
}

uint16_t streamer_get_max_payload_bytes(void)
{
    return (uint16_t)runtime.config.max_payload_bytes;
}

uint16_t streamer_get_samples_per_notification(void)
{
    return (uint16_t)runtime.samples_per_notification;
}

void streamer_start(void)
{
    if (runtime.running) {
        return;
    }

    reset_ring_state();
    runtime.packets_sent = 0U;
    runtime.packets_dropped = 0U;
    runtime.notify_failures = 0U;
    runtime.pack_errors = 0U;
    runtime.ble_payload_byte_count = 0U;
    runtime.ble_sample_count = 0U;
    runtime.ble_notification_count = 0U;
    runtime.running = true;

    status_led_set_mode(STATUS_LED_MODE_STREAMING);

    LOG_INF("Streaming started: mode=%s payload_limit=%u samples_per_notif=%u payload_bytes=%u output_rate=%u",
            stream_mode_name(runtime.config.stream_mode),
            (uint32_t)runtime.config.max_payload_bytes,
            (uint32_t)runtime.samples_per_notification,
            (uint32_t)(runtime.samples_per_notification * runtime.bytes_per_sample),
            IMU_OUTPUT_RATE_HZ);
}

void streamer_stop(void)
{
    if (!runtime.running) {
        return;
    }

    runtime.running = false;
    reset_ring_state();
    status_led_set_mode(STATUS_LED_MODE_CONNECTED);

    LOG_INF("Streaming stopped");
}

bool streamer_is_running(void)
{
    return runtime.running;
}

uint32_t streamer_get_packets_sent(void)
{
    return runtime.packets_sent;
}

uint32_t streamer_get_packets_dropped(void)
{
    return runtime.packets_dropped;
}

uint32_t streamer_get_imu_read_failures(void)
{
    return acquisition_stats.poll_errors;
}

uint32_t streamer_get_notify_failures(void)
{
    return runtime.notify_failures;
}

uint32_t streamer_get_queue_overruns(void)
{
    return acquisition_stats.queue_overruns;
}
