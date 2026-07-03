#pragma once

#include <zephyr/bluetooth/uuid.h>

/*
 * RS Nexus BLE IMU custom GATT UUIDs.
 *
 * This follows the cleaner split used by rs-nexus-ble-imu:
 *   - one service for IMU measurement streaming
 *   - one separate service for device control/status
 *
 * Base UUID pattern:
 *   8e4xxxxx-f315-4f60-9fb8-838830daea50
 *
 * Services:
 *   8e420001... HDR IMU Measurement Service
 *   8e430001... HDR Device Control Service
 *
 * Characteristics:
 *   8e420002... HDR IMU Measurement notify characteristic
 *   8e430002... HDR Device Control command write characteristic
 *   8e430003... HDR Device Status read characteristic
 */

#define BT_UUID_IMU_SERVICE_VAL \
    BT_UUID_128_ENCODE(0x8e420001, 0xf315, 0x4f60, 0x9fb8, 0x838830daea50)

#define BT_UUID_IMU_MEASUREMENT_VAL \
    BT_UUID_128_ENCODE(0x8e420002, 0xf315, 0x4f60, 0x9fb8, 0x838830daea50)

#define BT_UUID_DEVICE_CONTROL_SERVICE_VAL \
    BT_UUID_128_ENCODE(0x8e430001, 0xf315, 0x4f60, 0x9fb8, 0x838830daea50)

#define BT_UUID_DEVICE_CONTROL_COMMAND_VAL \
    BT_UUID_128_ENCODE(0x8e430002, 0xf315, 0x4f60, 0x9fb8, 0x838830daea50)

#define BT_UUID_DEVICE_STATUS_VAL \
    BT_UUID_128_ENCODE(0x8e430003, 0xf315, 0x4f60, 0x9fb8, 0x838830daea50)

#define BT_UUID_IMU_SERVICE \
    BT_UUID_DECLARE_128(BT_UUID_IMU_SERVICE_VAL)

#define BT_UUID_IMU_MEASUREMENT \
    BT_UUID_DECLARE_128(BT_UUID_IMU_MEASUREMENT_VAL)

#define BT_UUID_DEVICE_CONTROL_SERVICE \
    BT_UUID_DECLARE_128(BT_UUID_DEVICE_CONTROL_SERVICE_VAL)

#define BT_UUID_DEVICE_CONTROL_COMMAND \
    BT_UUID_DECLARE_128(BT_UUID_DEVICE_CONTROL_COMMAND_VAL)

#define BT_UUID_DEVICE_STATUS \
    BT_UUID_DECLARE_128(BT_UUID_DEVICE_STATUS_VAL)
