#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>
#include <stdbool.h>
#include <stdint.h>
#include <errno.h>

#define I2C_BUS_NODE        DT_NODELABEL(i2c1)
#define SENSOR_ADDR         0x6B

/* Sensor registers */
#define WHO_AM_I_REG        0x0F
#define CTRL1_REG           0x10
#define CTRL2_REG           0x11
#define CTRL3_REG           0x12
#define CTRL8_REG           0x17
#define OUTX_L_A_REG        0x28
#define HAODR_CFG_REG       0x62

/* Sensor identity */
#define SENSOR_ID           0x70

/* Accelerometer configuration */
#define XL_MODE_HAODR       (0x01U << 4)
#define XL_ODR_4000         0x0B
#define XL_FS_MASK          0x03
#define XL_FS_4G            0x01

/* Gyroscope configuration */
#define G_MODE_HAODR        (0x01U << 4)

/* High-accuracy frequency family */
#define HAODR_FAMILY_4000   0x01

/* Interface configuration */
#define CTRL3_BDU           (1U << 6)
#define CTRL3_IF_INC        (1U << 2)

/* FIFO registers */
#define FIFO_CTRL1_REG          0x07
#define FIFO_CTRL2_REG          0x08
#define FIFO_CTRL3_REG          0x09
#define FIFO_CTRL4_REG          0x0A

#define FIFO_STATUS1_REG        0x1B
#define FIFO_STATUS2_REG        0x1C

#define FIFO_DATA_OUT_TAG_REG   0x78

/* FIFO operating modes */
#define FIFO_MODE_BYPASS        0x00
#define FIFO_MODE_CONTINUOUS    0x06

/* FIFO batching configuration */
#define FIFO_BDR_XL_4000        0x0B
#define FIFO_WATERMARK          32U

/* FIFO status flags */
#define FIFO_STATUS_WTM         (1U << 7)
#define FIFO_STATUS_OVR         (1U << 6)
#define FIFO_STATUS_FULL        (1U << 5)
#define FIFO_STATUS_OVR_LATCHED (1U << 3)

/* FIFO data format */
#define FIFO_ENTRY_SIZE         7U
#define FIFO_TAG_ACCEL          0x02

struct fifo_status {
    uint16_t level;
    bool watermark;
    bool overrun;
    bool full;
    bool overrun_latched;
};

struct fifo_accel_sample {
    int16_t x;
    int16_t y;
    int16_t z;
};

static int sensor_configure(const struct device *bus)
{
    int ret;

    /* Power down accelerometer */
    ret = i2c_reg_update_byte(
        bus, SENSOR_ADDR, CTRL1_REG, 0x0F, 0x00
    );

    if (ret != 0) {
        return ret;
    }

    /* Power down gyroscope */
    ret = i2c_reg_update_byte(
        bus, SENSOR_ADDR, CTRL2_REG, 0x0F, 0x00
    );

    if (ret != 0) {
        return ret;
    }

    k_sleep(K_MSEC(1));

    /* Accelerometer HAODR mode, powered down */
    ret = i2c_reg_write_byte(
        bus, SENSOR_ADDR, CTRL1_REG, XL_MODE_HAODR
    );

    if (ret != 0) {
        return ret;
    }

    /* Gyroscope HAODR mode, powered down */
    ret = i2c_reg_write_byte(
        bus, SENSOR_ADDR, CTRL2_REG, G_MODE_HAODR
    );

    if (ret != 0) {
        return ret;
    }

    /* Select high-accuracy frequency family */
    ret = i2c_reg_write_byte(
        bus, SENSOR_ADDR,
        HAODR_CFG_REG, HAODR_FAMILY_4000
    );

    if (ret != 0) {
        return ret;
    }

    /* Configure accelerometer range */
    ret = i2c_reg_update_byte(
        bus, SENSOR_ADDR,
        CTRL8_REG, XL_FS_MASK, XL_FS_4G
    );

    if (ret != 0) {
        return ret;
    }

    /* Enable BDU and register auto-increment */
    ret = i2c_reg_update_byte(
        bus, SENSOR_ADDR, CTRL3_REG,
        CTRL3_BDU | CTRL3_IF_INC,
        CTRL3_BDU | CTRL3_IF_INC
    );

    if (ret != 0) {
        return ret;
    }

    /* Enable accelerometer at 4000 Hz */
    ret = i2c_reg_write_byte(
        bus, SENSOR_ADDR, CTRL1_REG,
        XL_MODE_HAODR | XL_ODR_4000
    );

    if (ret != 0) {
        return ret;
    }

    k_sleep(K_MSEC(100));

    return 0;
}

static int sensor_verify_config(const struct device *bus)
{
    const uint8_t registers[] = {
        CTRL1_REG,
        CTRL2_REG,
        CTRL3_REG,
        CTRL8_REG,
        HAODR_CFG_REG
    };

    for (size_t i = 0; i < ARRAY_SIZE(registers); i++) {
        uint8_t value;

        int ret = i2c_reg_read_byte(
            bus, SENSOR_ADDR, registers[i], &value
        );

        if (ret != 0) {
            return ret;
        }

        printk("Register 0x%02X = 0x%02X\n",
               registers[i], value);
    }

    return 0;
}

static int fifo_configure(const struct device *bus)
{
    int ret;

    /* Disable and clear FIFO */
    ret = i2c_reg_write_byte(
        bus, SENSOR_ADDR,
        FIFO_CTRL4_REG, FIFO_MODE_BYPASS
    );

    if (ret != 0) {
        return ret;
    }

    /* Configure watermark lower 8 bits */
    ret = i2c_reg_write_byte(
        bus, SENSOR_ADDR,
        FIFO_CTRL1_REG, FIFO_WATERMARK & 0xFF
    );

    if (ret != 0) {
        return ret;
    }

    /* Configure watermark upper bit.
     * Other FIFO options remain disabled.
     */
    ret = i2c_reg_write_byte(
        bus, SENSOR_ADDR,
        FIFO_CTRL2_REG,
        (FIFO_WATERMARK >> 8) & 0x01
    );

    if (ret != 0) {
        return ret;
    }

    /* Enable accelerometer batching only */
    ret = i2c_reg_write_byte(
        bus, SENSOR_ADDR,
        FIFO_CTRL3_REG, FIFO_BDR_XL_4000
    );

    if (ret != 0) {
        return ret;
    }

    /* Enable continuous FIFO operation */
    ret = i2c_reg_write_byte(
        bus, SENSOR_ADDR,
        FIFO_CTRL4_REG, FIFO_MODE_CONTINUOUS
    );

    return ret;
}

static int fifo_get_status(
    const struct device *bus,
    struct fifo_status *status
)
{
    uint8_t data[2];
    int ret;

    if (status == NULL) {
        return -EINVAL;
    }

    ret = i2c_burst_read(
        bus,
        SENSOR_ADDR,
        FIFO_STATUS1_REG,
        data,
        sizeof(data)
    );

    if (ret != 0) {
        return ret;
    }

    status->level = (uint16_t)data[0] |
                    ((uint16_t)(data[1] & 0x01) << 8);

    status->watermark =
        (data[1] & FIFO_STATUS_WTM) != 0;

    status->overrun =
        (data[1] & FIFO_STATUS_OVR) != 0;

    status->full =
        (data[1] & FIFO_STATUS_FULL) != 0;

    status->overrun_latched =
        (data[1] & FIFO_STATUS_OVR_LATCHED) != 0;

    return 0;
}

static int fifo_read_sample(
    const struct device *bus,
    struct fifo_accel_sample *sample
)
{
    uint8_t data[FIFO_ENTRY_SIZE];
    uint8_t tag;
    int ret;

    if (sample == NULL) {
        return -EINVAL;
    }

    ret = i2c_burst_read(
        bus,
        SENSOR_ADDR,
        FIFO_DATA_OUT_TAG_REG,
        data,
        sizeof(data)
    );

    if (ret != 0) {
        return ret;
    }

    tag = data[0] >> 3;

    if (tag != FIFO_TAG_ACCEL) {
        printk("Unexpected FIFO tag: 0x%02X\n", tag);
        return -ENODATA;
    }

    sample->x = (int16_t)(
        (uint16_t)data[1] |
        ((uint16_t)data[2] << 8)
    );

    sample->y = (int16_t)(
        (uint16_t)data[3] |
        ((uint16_t)data[4] << 8)
    );

    sample->z = (int16_t)(
        (uint16_t)data[5] |
        ((uint16_t)data[6] << 8)
    );

    return 0;
}

int main(void)
{

    k_sleep(K_SECONDS(5));
    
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

    ret = sensor_configure(bus);

    if (ret != 0) {
        printk("Sensor configuration failed: %d\n", ret);
        return 0;
    }

    printk("Accelerometer configured at 4000 Hz, +/-4g\n");

    ret = sensor_verify_config(bus);

    if (ret != 0) {
        printk("Configuration readback failed: %d\n", ret);
        return 0;
    }

    ret = fifo_configure(bus);

    if (ret != 0) {
        printk("FIFO configuration failed: %d\n", ret);
        return 0;
    }

    printk("FIFO configured successfully\n");

    while (1) {
        struct fifo_status status;
        struct fifo_accel_sample sample;

        ret = fifo_get_status(bus, &status);

        if (ret != 0) {
            printk("FIFO status read failed: %d\n", ret);
            k_sleep(K_MSEC(100));
            continue;
        }

        printk(
            "FIFO: level=%u watermark=%u "
            "overrun=%u full=%u latched=%u\n",
            status.level,
            status.watermark,
            status.overrun,
            status.full,
            status.overrun_latched
        );

        if (status.level > 0) {
            ret = fifo_read_sample(bus, &sample);

            if (ret == 0) {
                printk(
                    "X: %d  Y: %d  Z: %d\n",
                    sample.x,
                    sample.y,
                    sample.z
                );
            } else {
                printk("FIFO read failed: %d\n", ret);
            }
        }

        k_sleep(K_MSEC(10));
    }

    return 0;
}