#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "imu.h"

struct streamer_config {
    enum imu_stream_mode stream_mode;
    size_t max_payload_bytes;
};

int streamer_init(const struct streamer_config *config);

int streamer_set_stream_mode(enum imu_stream_mode stream_mode);
enum imu_stream_mode streamer_get_stream_mode(void);

uint16_t streamer_get_output_rate_hz(void);
uint16_t streamer_get_max_payload_bytes(void);
uint16_t streamer_get_samples_per_notification(void);

void streamer_start(void);
void streamer_stop(void);
bool streamer_is_running(void);

uint32_t streamer_get_packets_sent(void);
uint32_t streamer_get_packets_dropped(void);
uint32_t streamer_get_imu_read_failures(void);
uint32_t streamer_get_notify_failures(void);
uint32_t streamer_get_queue_overruns(void);
