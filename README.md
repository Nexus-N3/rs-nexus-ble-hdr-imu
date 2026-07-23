# Nexus N3 HDR Dot

Experimental Zephyr RTOS firmware for a compact, high-data-rate Bluetooth Low Energy accelerometer.

The Nexus N3 HDR Dot is built around the Seeed Studio XIAO nRF52840 Sense and an external ST LSM6DSO32 accelerometer. It captures high-frequency acceleration data and streams timestamped samples over a custom BLE GATT interface.

The firmware is intended as a general research platform for applications involving:

* vibration measurement
* high-frequency motion capture
* wearable sensing
* equipment and structural monitoring
* biomechanics and human movement research
* experimental signal-processing systems

One application is [vibroarthrography](https://github.com/RightStep-Health/rsh-vibroarthrography-app), where high-frequency vibration signals recorded around a joint are visualised, analysed and sonified.

> This repository contains experimental research firmware. It is not a validated medical device and must not be used for clinical diagnosis.

## Current Capabilities

* 2,048 Hz accelerometer output rate
* acceleration values represented as signed 16-bit milligravity values
* selectable magnitude, individual-axis and multi-axis stream modes
* timestamped BLE notification payloads
* configurable BLE streaming through a dedicated control service
* stream start and stop commands
* device-identification command using the status LED
* readable device and stream status
* packet, notification and acquisition diagnostics
* BLE 2M PHY and extended data-length support
* Python BLE client for testing and performance monitoring

## Hardware

The current firmware configuration targets:

* **Development board:** Seeed Studio XIAO nRF52840 Sense
* **Build target:** `xiao_ble/nrf52840/sense`
* **Accelerometer:** ST LSM6DSO32
* **Sensor connection:** SPI
* **BLE device name:** `Nexus N3 HDR Dot`

The current devicetree overlay disables the XIAO Sense onboard `LSM6DS3TR-C` device and instead enables an external `LSM6DSO32` connected through the XIAO SPI interface.

The overlay currently uses GPIO port 1, pin 12 as the active-low SPI chip-select line. `uart0` is disabled because the corresponding board connection interferes with the current chip-select wiring.

## Sampling

The acquisition pipeline performs raw accelerometer reads at 6,144 Hz. Every three readings are averaged to produce an output rate of:

```text
6144 / 3 = 2048 samples per second
```

Each output sample contains acceleration measurements expressed in `mg`.

The available stream modes are:

| Mode  | Values per sample            |
| ----- | ---------------------------- |
| `MAG` | Vector magnitude             |
| `X`   | X axis                       |
| `Y`   | Y axis                       |
| `Z`   | Z axis                       |
| `XYZ` | X, Y and Z axes              |
| `ALL` | X, Y, Z and vector magnitude |

The stream mode must be selected while streaming is stopped.

## BLE Interface

The device exposes separate GATT services for measurement streaming and device control.

### Measurement service

| Purpose                     | UUID                                   |
| --------------------------- | -------------------------------------- |
| HDR IMU Measurement Service | `8e420001-f315-4f60-9fb8-838830daea50` |
| Measurement notifications   | `8e420002-f315-4f60-9fb8-838830daea50` |

### Device control service

| Purpose                    | UUID                                   |
| -------------------------- | -------------------------------------- |
| HDR Device Control Service | `8e430001-f315-4f60-9fb8-838830daea50` |
| Control command            | `8e430002-f315-4f60-9fb8-838830daea50` |
| Device status              | `8e430003-f315-4f60-9fb8-838830daea50` |

## Control Commands

Commands are written as raw little-endian byte payloads to the control characteristic.

| Opcode | Command           | Payload                                              |
| ------ | ----------------- | ---------------------------------------------------- |
| `0x01` | `START`           | Opcode only                                          |
| `0x02` | `STOP`            | Opcode only                                          |
| `0x03` | `SET_STREAM_MODE` | Opcode followed by stream-mode byte                  |
| `0x04` | `IDENTIFY`        | Opcode followed by a 16-bit duration in milliseconds |
| `0x05` | `GET_STATUS`      | Opcode only                                          |

## Notification Payload

Each measurement notification begins with a four-byte little-endian timestamp:

```text
uint32 timestamp_us
```

The timestamp represents the start time of the sample batch contained in that notification.

It is followed by one or more signed 16-bit little-endian sample values. The number and order of values depend on the selected stream mode.

For example, `XYZ` mode is encoded as:

```text
timestamp_us
x0, y0, z0
x1, y1, z1
x2, y2, z2
...
```

`ALL` mode is encoded as:

```text
timestamp_us
x0, y0, z0, magnitude0
x1, y1, z1, magnitude1
...
```

The number of samples carried by each notification depends on the selected mode and the negotiated BLE payload size.

## Repository Layout

```text
boards/
    lsm6dso32.overlay       Zephyr hardware configuration

include/
    app_version.h           Firmware version and device name
    control_protocol.h      BLE control command definitions
    uuids.h                 Custom BLE UUID definitions

src/
    ble/                    BLE advertising, GATT and control services
    imu/                    LSM6DSO32 acquisition and sample packing
    led/                    Device and identification LED behaviour
    streaming/              Acquisition, buffering and BLE streaming
    util/                   Timing utilities
    main.c                  Firmware entry point

tools/
    basic_ble_client_test.py
                            BLE streaming and diagnostic test client
```

## Development Requirements

A working Zephyr development environment is required, including:

* Zephyr and `west`
* a compatible Zephyr SDK
* Python virtual environment used by the Zephyr workspace
* the XIAO nRF52840 Sense board definition
* a supported programming or UF2 flashing method

Clone the repository:

```bash
git clone https://github.com/Nexus-N3/rs-nexus-ble-hdr-imu.git
cd rs-nexus-ble-hdr-imu
```

Create a local environment file:

```bash
cp env.example.sh env.sh
```

Update the paths in `env.sh` for your environment:

```bash
export APP="/absolute/path/to/rs-nexus-ble-hdr-imu"
export ZEPHYR_WORKSPACE="/absolute/path/to/your/zephyr-workspace"
export ZEPHYR_BASE="$ZEPHYR_WORKSPACE/zephyr"
export ZEPHYR_SDK_INSTALL_DIR="/absolute/path/to/your/zephyr-sdk"

source "$ZEPHYR_WORKSPACE/.venv/bin/activate"
```

`env.sh` is machine-specific and should not be committed.

## Build

Run:

```bash
./build.sh
```

The build script uses:

```text
Board:   xiao_ble/nrf52840/sense
Overlay: boards/lsm6dso32.overlay
Output:  build/
```

The equivalent `west` command is:

```bash
west build -p always \
  -b xiao_ble/nrf52840/sense \
  . \
  --build-dir build \
  -- \
  -DDTC_OVERLAY_FILE=boards/lsm6dso32.overlay
```

## Flash

Flash using the configured Zephyr runner:

```bash
./flash.sh
```

Alternatively, build and copy the generated UF2 file:

```bash
./flash-uf2.sh
```

For UF2 flashing, double-tap the XIAO reset button so that the board appears as a mounted `XIAO-SENSE` drive.

## Test the BLE Stream

The included Python test client uses `bleak`.

Create a Python environment and install the dependency:

```bash
python3 -m venv .test-venv
source .test-venv/bin/activate
pip install bleak
```

Run a 10-second magnitude stream test:

```bash
python tools/basic_ble_client_test.py \
  --mode MAG \
  --stream-s 10 \
  --read-status
```

Test all acceleration values:

```bash
python tools/basic_ble_client_test.py \
  --mode ALL \
  --stream-s 10 \
  --read-status
```

Available modes are:

```text
MAG
X
Y
Z
XYZ
ALL
```

The client reports:

* BLE notification rate
* reconstructed sample rate
* samples per notification
* payload size
* notification timestamps
* firmware packet counts
* dropped-packet counts
* IMU read failures
* BLE notification failures
* acquisition queue overruns

## Serial Logs

When the current hardware wiring permits serial logging, logs can be viewed at 115200 baud:

```bash
picocom -b 115200 /dev/ttyACM0
```

The current LSM6DSO32 overlay disables `uart0` because of its interaction with the selected SPI chip-select wiring. Serial availability therefore depends on the board wiring and overlay being used.

## Example Application: Vibroarthrography

The [RSH Vibroarthrography App](https://github.com/RightStep-Health/rsh-vibroarthrography-app) uses the Nexus N3 HDR Dot to capture high-frequency vibration signals.

The application provides:

* BLE sensor discovery and streaming
* live scalogram visualisation
* fixed-length VAG capture
* CSV export
* offline signal analysis
* frequency-band analysis
* fractal-dimension estimation
* live and offline signal sonification

Vibroarthrography is one research use case for the sensor. The firmware and BLE protocol are not limited to VAG data collection.

## Current Limitations

* The current firmware streams accelerometer data only; gyroscope streaming is not implemented.
* Only one BLE central connection is supported.
* The present hardware overlay is specific to the external LSM6DSO32 configuration.
* Stream mode cannot be changed while acquisition is running.
* The project is experimental and its BLE protocol may change between firmware versions.
* Hardware-specific performance depends on the central device, Bluetooth adapter, operating system and BLE stack.

## Contributing

Issues and pull requests covering documentation, hardware support, BLE reliability, packet decoding and additional research use cases are welcome.

For substantial changes, open an issue first describing the proposed change, target hardware and intended use case.
