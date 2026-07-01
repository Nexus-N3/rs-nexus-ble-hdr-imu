#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "imu.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

int main(void)
{
    int err;
    int ret;
    struct imu_accel_sample test_sample;

    LOG_INF("RS Nexus N3 HDR Dot starting");
    LOG_INF("Build date: %s %s", __DATE__, __TIME__);

    err = imu_init();
    if (err) {
        LOG_ERR("imu_init failed: %d", err);
        return 0;
    }

    LOG_INF("imu_init OK");

    while (1) {
        ret = imu_read_accel_sample(&test_sample);
        if (ret != 0) {
            LOG_ERR("imu_read_accel_sample failed: %d", ret);
        } else {
            LOG_INF("Accel sample: x=%d, y=%d, z=%d, magnitude=%d",
                    test_sample.x,
                    test_sample.y,
                    test_sample.z,
                    test_sample.magnitude);
        }

        k_sleep(K_SECONDS(1));
    }

    return 0;
}