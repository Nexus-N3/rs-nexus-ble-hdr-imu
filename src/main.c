#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "imu.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

int main(void)
{
    int err;

    LOG_INF("RS Nexus N3 HDR Dot starting");

    err = imu_init();
    if (err) {
        LOG_ERR("imu_init failed: %d", err);
        return 0;
    }

    LOG_INF("imu_init OK");

    while (1) {
        k_sleep(K_SECONDS(1));
    }

    return 0;
}