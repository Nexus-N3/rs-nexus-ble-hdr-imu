#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "app_version.h"
#include "ble_services.h"
#include "imu.h"
#include "status_led.h"
#include "streamer.h"

LOG_MODULE_REGISTER(app, LOG_LEVEL_INF);

/*
 * BLE test configuration:
 *   Stream modes:
 *     IMU_STREAM_MAG = 2 bytes/sample
 *     IMU_STREAM_X   = 2 bytes/sample
 *     IMU_STREAM_Y   = 2 bytes/sample
 *     IMU_STREAM_Z   = 2 bytes/sample
 *     IMU_STREAM_XYZ = 6 bytes/sample
 *     IMU_STREAM_ALL = 8 bytes/sample
 *   Max payload bytes per logical notification:
 *     BLE_TEST_MAX_PAYLOAD_BYTES
 */
#define BLE_TEST_STREAM_MODE         IMU_STREAM_MAG
#define BLE_TEST_MAX_PAYLOAD_BYTES   200U

int main(void)
{
    int err;
    const struct streamer_config streamer_config = {
        .stream_mode = BLE_TEST_STREAM_MODE,
        .max_payload_bytes = BLE_TEST_MAX_PAYLOAD_BYTES,
    };

    LOG_INF("Starting %s firmware %s", APP_DEVICE_NAME, APP_VERSION_STRING);

    err = imu_init();
    if (err != 0) {
        LOG_ERR("imu_init failed: %d", err);
        return 0;
    }

    err = status_led_init();
    if (err) {
        LOG_WRN("status_led_init failed: %d", err);
    }

    status_led_set_mode(STATUS_LED_MODE_DISCOVERY);

    // initialises an aquistion and processing thread
    err = streamer_init(&streamer_config);
    if (err) {
        LOG_ERR("streamer_init failed: %d", err);
        return 0;
    }

    err = ble_services_init();
    if (err) {
        LOG_ERR("ble_services_init failed: %d", err);
        return 0;
    }

    LOG_INF("Ready");

    while (1) {
        k_sleep(K_FOREVER);
    }

    return 0;
}
