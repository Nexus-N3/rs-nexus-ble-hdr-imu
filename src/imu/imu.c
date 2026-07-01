/* This module uses the actual LSM6DSO32 Zephyr sensor device.
 * The SPI/register details are handled by Zephyr’s driver.
 */


#include "imu.h"

#include <errno.h>
#include <stdint.h>
#include <stdbool.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(imu, LOG_LEVEL_INF);

#define IMU_NODE DT_NODELABEL(lsm6dso32) // the actual sensor 

#if !DT_NODE_HAS_STATUS(IMU_NODE, okay)
#error "Devicetree node label lsm6dso32 must point to an enabled LSM6DSO32 sensor node"
#endif

//get the Zephyr device object for the IMU sensor
static const struct device *imu_dev = DEVICE_DT_GET(IMU_NODE);

int imu_init(void)
{
    if (!device_is_ready(imu_dev)) {
        LOG_ERR("IMU device not ready");
        return -ENODEV;
    }

    LOG_INF("IMU device is ready");

    return 0;
}