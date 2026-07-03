#pragma once

#include <stdint.h>

int imu_measurement_notify(const uint8_t *packet, uint16_t packet_len);
