#!/usr/bin/env python3

import argparse
import asyncio
import struct
import time
from enum import IntEnum

from bleak import BleakClient, BleakScanner

CONNECT_SETTLE_S = 2.0
PRE_START_S = 1.0
STREAM_S = 10.0
POST_STOP_S = 1.0

DEVICE_NAME = "Nexus N3 HDR Dot"

IMU_MEASUREMENT_UUID = "8e420002-f315-4f60-9fb8-838830daea50"
CONTROL_COMMAND_UUID = "8e430002-f315-4f60-9fb8-838830daea50"
DEVICE_STATUS_UUID = "8e430003-f315-4f60-9fb8-838830daea50"

CTRL_START = 0x01
CTRL_STOP = 0x02
CTRL_SET_STREAM_MODE = 0x03
CTRL_IDENTIFY = 0x04
CTRL_GET_STATUS = 0x05


class StreamMode(IntEnum):
    ALL = 0x01
    MAG = 0x02
    X = 0x03
    Y = 0x04
    Z = 0x05
    XYZ = 0x06


MODE_VALUES_PER_SAMPLE = {
    StreamMode.ALL: 4,
    StreamMode.MAG: 1,
    StreamMode.X: 1,
    StreamMode.Y: 1,
    StreamMode.Z: 1,
    StreamMode.XYZ: 3,
}


MODE_LABELS = {
    StreamMode.ALL: ("x", "y", "z", "mag"),
    StreamMode.MAG: ("mag",),
    StreamMode.X: ("x",),
    StreamMode.Y: ("y",),
    StreamMode.Z: ("z",),
    StreamMode.XYZ: ("x", "y", "z"),
}


packet_count = 0
sample_count = 0
byte_count = 0
start_time = None
last_print_time = None
last_packet_count = 0
last_sample_count = 0
last_byte_count = 0

selected_mode = StreamMode.MAG

STATUS = struct.Struct("<28B")


def read_u32_le(data, offset):
    return struct.unpack_from("<I", data, offset)[0]


def parse_status_payload(data: bytes) -> dict[str, int]:
    if len(data) != 28:
        raise ValueError(f"status payload size {len(data)} is unexpected")

    return {
        "packets_sent": int(read_u32_le(data, 8)),
        "packets_dropped": int(read_u32_le(data, 12)),
        "imu_read_failures": int(read_u32_le(data, 16)),
        "notify_failures": int(read_u32_le(data, 20)),
        "queue_overruns": int(read_u32_le(data, 24)),
    }


async def read_status(client, label):
    data = await client.read_gatt_char(DEVICE_STATUS_UUID)

    try:
        status = parse_status_payload(data)
    except ValueError as exc:
        print(f"{label} status: {exc}: {data.hex(' ')}")
        return None

    print(
        f"{label} status: "
        f"packets_sent={status['packets_sent']} "
        f"packets_dropped={status['packets_dropped']} "
        f"imu_read_failures={status['imu_read_failures']} "
        f"notify_failures={status['notify_failures']} "
        f"queue_overruns={status['queue_overruns']} "
        f"raw={data.hex(' ')}"
    )

    return {
        **status,
        "raw": data,
    }


def parse_notification_payload(data: bytes, mode: StreamMode) -> tuple[int, list[list[int]]]:
    if len(data) < 4:
        raise ValueError(f"payload size {len(data)} is too short for timestamp header")

    timestamp_us = struct.unpack_from("<I", data, 0)[0]
    sample_bytes = data[4:]

    values_per_sample = MODE_VALUES_PER_SAMPLE[mode]
    bytes_per_sample = values_per_sample * 2

    if len(sample_bytes) % bytes_per_sample != 0:
        raise ValueError(
            f"sample payload size {len(sample_bytes)} is not divisible by "
            f"bytes_per_sample={bytes_per_sample}"
        )

    value_count = len(sample_bytes) // 2
    values = struct.unpack_from(f"<{value_count}h", sample_bytes)

    samples = []
    for i in range(0, value_count, values_per_sample):
        samples.append(list(values[i:i + values_per_sample]))

    return timestamp_us, samples


def parse_samples(data: bytes, mode: StreamMode):
    _, samples = parse_notification_payload(data, mode)
    return samples


def handle_packet(sender, data: bytearray):
    global packet_count
    global sample_count
    global byte_count
    global start_time
    global last_print_time
    global last_packet_count
    global last_sample_count
    global last_byte_count

    now = time.monotonic()

    if start_time is None:
        start_time = now
        last_print_time = now

    packet_count += 1
    byte_count += len(data)

    try:
        timestamp_us, samples = parse_notification_payload(bytes(data), selected_mode)
    except ValueError as exc:
        print(f"bad packet: {exc}")
        return

    sample_count += len(samples)

    if now - last_print_time >= 1.0:
        elapsed_total = now - start_time
        elapsed_window = now - last_print_time

        packet_rate = (packet_count - last_packet_count) / elapsed_window
        sample_rate = (sample_count - last_sample_count) / elapsed_window
        byte_rate = (byte_count - last_byte_count) / elapsed_window

        first = samples[0] if samples else None
        labels = MODE_LABELS[selected_mode]

        print(
            f"mode={selected_mode.name:<3} "
            f"notifs={packet_rate:6.1f}/s "
            f"samples={sample_rate:7.1f}/s "
            f"bytes={byte_rate:8.1f}/s "
            f"payload={len(data):3d} B "
            f"samples_per_notif={len(samples):3d} "
            f"timestamp_us={timestamp_us} "
            f"first={dict(zip(labels, first)) if first else None} "
            f"total_samples={sample_count}"
        )

        last_print_time = now
        last_packet_count = packet_count
        last_sample_count = sample_count
        last_byte_count = byte_count


async def maybe_read_status(client: BleakClient):
    try:
        data = await client.read_gatt_char(DEVICE_STATUS_UUID)
    except Exception as exc:
        print(f"Status read failed: {exc}")
        return

    print(f"Status raw ({len(data)} bytes): {data.hex(' ')}")


async def main():
    global selected_mode

    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--name",
        default=DEVICE_NAME,
        help="BLE device name",
    )
    parser.add_argument(
        "--mode",
        default="MAG",
        choices=["MAG", "X", "Y", "Z", "XYZ", "ALL"],
        help="Stream mode to request",
    )
    parser.add_argument(
        "--stream-s",
        type=float,
        default=STREAM_S,
        help="Stream duration in seconds",
    )
    parser.add_argument(
        "--identify-ms",
        type=int,
        default=1000,
        help="Identify duration in milliseconds",
    )
    parser.add_argument(
        "--read-status",
        action="store_true",
        help="Read raw status characteristic before streaming",
    )

    args = parser.parse_args()

    selected_mode = StreamMode[args.mode]

    print(f"Scanning for {args.name!r}...")

    device = await BleakScanner.find_device_by_filter(
        lambda d, ad: d.name == args.name,
        timeout=10.0,
    )

    if device is None:
        raise RuntimeError(f"Could not find BLE device named {args.name!r}")

    print(f"Found {device.address}")
    print("Connecting...")

    async with BleakClient(device) as client:
        print("Connected")
        print(f"Sleeping {CONNECT_SETTLE_S:.1f}s after connect")
        await asyncio.sleep(CONNECT_SETTLE_S)

        if args.read_status:
            await maybe_read_status(client)

        print(f"Setting stream mode to {selected_mode.name}")
        await client.write_gatt_char(
            CONTROL_COMMAND_UUID,
            struct.pack("<BB", CTRL_SET_STREAM_MODE, selected_mode),
            response=True,
        )

        print(f"Identifying for {args.identify_ms} ms")
        await client.write_gatt_char(
            CONTROL_COMMAND_UUID,
            struct.pack("<BH", CTRL_IDENTIFY, args.identify_ms),
            response=True,
        )
        await asyncio.sleep((args.identify_ms / 1000.0) + 0.5)

        before_status = await read_status(client, "before START")

        print("Subscribing to IMU notifications")
        await client.start_notify(IMU_MEASUREMENT_UUID, handle_packet)

        print(f"Sleeping {PRE_START_S:.1f}s before START")
        await asyncio.sleep(PRE_START_S)

        print("Starting stream")
        await client.write_gatt_char(
            CONTROL_COMMAND_UUID,
            bytes([CTRL_START]),
            response=True,
        )

        print(f"Streaming for {args.stream_s:.1f}s")
        await asyncio.sleep(args.stream_s)

        print("Stopping stream")
        await client.write_gatt_char(
            CONTROL_COMMAND_UUID,
            bytes([CTRL_STOP]),
            response=True,
        )

        print(f"Sleeping {POST_STOP_S:.1f}s after STOP")
        await asyncio.sleep(POST_STOP_S)

        after_status = await read_status(client, "after STOP")

        print("Unsubscribing from IMU notifications")
        await client.stop_notify(IMU_MEASUREMENT_UUID)

    if after_status is not None:
        fw_sent = after_status["packets_sent"]
        fw_dropped = after_status["packets_dropped"]

        print(
            f"Compare: client_notifications={packet_count} "
            f"firmware_packets_sent={fw_sent} "
            f"firmware_packets_dropped={fw_dropped} "
            f"delta_sent_minus_received={fw_sent - packet_count}"
        )
    print("Disconnected")
    print(
        f"Final totals: notifications={packet_count}, "
        f"samples={sample_count}, bytes={byte_count}"
    )


if __name__ == "__main__":
    asyncio.run(main())