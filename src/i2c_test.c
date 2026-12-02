#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/sys/printk.h>

#define I2C_BUS_NODE   DT_NODELABEL(i2c1)
#define SENSOR_ADDR    0x6B
#define WHO_AM_I_REG   0x0F
#define CTRL1_REG      0x10
#define OUTX_L_A_REG   0x28

int main(void)
{
    const struct device *bus = DEVICE_DT_GET(I2C_BUS_NODE);
    uint8_t id = 0;
    int ret;

    if (!device_is_ready(bus)) {
        printk("I2C bus not ready\n");
        return 0;
    }

    ret = i2c_reg_read_byte(bus, SENSOR_ADDR, WHO_AM_I_REG, &id);

    if (ret != 0 || id != 0x70) {
        printk("Sensor identification failed: %d ID=0x%02X\n",
               ret, id);
        return 0;
    }

    printk("LSM6DSV16X detected at 0x%02X\n", SENSOR_ADDR);

    // High-performance mode, 120 Hz accelerometer ODR
    ret = i2c_reg_write_byte(bus, SENSOR_ADDR, CTRL1_REG, 0x06);

    if (ret != 0) {
        printk("Accelerometer configuration failed: %d\n", ret);
        return 0;
    }

    printk("Accelerometer enabled at 120 Hz\n");

    while (1) {
        uint8_t data[6];

        ret = i2c_burst_read(
            bus, SENSOR_ADDR, OUTX_L_A_REG, data, sizeof(data)
        );

        if (ret == 0) {
            int16_t x = (int16_t)((uint16_t)data[0] |
                                   ((uint16_t)data[1] << 8));
            int16_t y = (int16_t)((uint16_t)data[2] |
                                   ((uint16_t)data[3] << 8));
            int16_t z = (int16_t)((uint16_t)data[4] |
                                   ((uint16_t)data[5] << 8));

            printk("X: %d  Y: %d  Z: %d\n", x, y, z);
        } else {
            printk("Acceleration read failed: %d\n", ret);
        }

        k_sleep(K_MSEC(250));
    }

    return 0;
}