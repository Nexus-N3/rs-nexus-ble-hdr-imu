#pragma once

#include <stdint.h>

/*
 * Device Control Service command protocol.
 *
 * Control is kept off the streaming characteristic and uses a dedicated
 * command/status service.
 *
 * Commands are written as raw little-endian byte payloads.
 *
 * START:
 *   byte 0: opcode = CTRL_START
 *
 * STOP:
 *   byte 0: opcode = CTRL_STOP
 *
 * SET_STREAM_MODE:
 *   byte 0: opcode = CTRL_SET_STREAM_MODE
 *   byte 1: enum imu_stream_mode
 *
 * IDENTIFY:
 *   byte 0: opcode = CTRL_IDENTIFY
 *   byte 1: duration_ms low byte
 *   byte 2: duration_ms high byte
 */

enum control_opcode {
    CTRL_START = 0x01,
    CTRL_STOP = 0x02,
    CTRL_SET_STREAM_MODE = 0x03,
    CTRL_IDENTIFY = 0x04,
    CTRL_GET_STATUS = 0x05,
};

#define CONTROL_OPCODE_OFFSET 0

#define CONTROL_START_SIZE_BYTES 1
#define CONTROL_STOP_SIZE_BYTES 1
#define CONTROL_SET_STREAM_MODE_SIZE_BYTES 2
#define CONTROL_IDENTIFY_SIZE_BYTES 3

#define CONTROL_U8_VALUE_OFFSET 1
#define CONTROL_U16_VALUE_LO_OFFSET 1
#define CONTROL_U16_VALUE_HI_OFFSET 2

#define DEVICE_STATUS_V2_SIZE_BYTES 28

static inline uint16_t control_get_le16(const uint8_t *buf)
{
    return ((uint16_t)buf[CONTROL_U16_VALUE_LO_OFFSET]) |
           ((uint16_t)buf[CONTROL_U16_VALUE_HI_OFFSET] << 8);
}

static inline uint8_t control_get_u8(const uint8_t *buf)
{
    return buf[CONTROL_U8_VALUE_OFFSET];
}
