#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "lsm6dso.h"

/*
 * A fake LSM6DSO on a fake SPI bus. It behaves like the datasheet
 * describes: bit 7 of the first byte selects read, the address
 * auto-increments, and a software reset takes a few polls to finish.
 */
typedef struct {
    uint8_t regs[128];
    int reset_polls_remaining;
    int reset_never_finishes;
    int fail_bus;
    int transfers;
    int writes;
    size_t last_len;
} FakeImu;

static void fake_init(FakeImu *fake)
{
    memset(fake, 0, sizeof(*fake));
    fake->regs[LSM6DSO_WHO_AM_I] = LSM6DSO_DEVICE_ID;
    fake->regs[LSM6DSO_CTRL3_C] = LSM6DSO_CTRL3_IF_INC; /* reset value */
}

static int fake_transfer(void *context, const uint8_t *tx, uint8_t *rx, size_t len)
{
    FakeImu *fake = context;

    fake->transfers++;
    fake->last_len = len;

    if (fake->fail_bus) {
        return -1;
    }

    uint8_t address = tx[0] & 0x7Fu;
    int is_read = (tx[0] & LSM6DSO_SPI_READ) != 0;

    rx[0] = 0xFF;

    for (size_t i = 1; i < len; i++) {
        uint8_t reg = (uint8_t)((address + i - 1) & 0x7Fu);

        if (is_read) {
            rx[i] = fake->regs[reg];

            if (reg == LSM6DSO_CTRL3_C &&
                (fake->regs[reg] & LSM6DSO_CTRL3_SW_RESET) &&
                !fake->reset_never_finishes &&
                --fake->reset_polls_remaining <= 0) {
                fake->regs[reg] = LSM6DSO_CTRL3_IF_INC;
            }
        } else {
            fake->writes++;
            fake->regs[reg] = tx[i];

            if (reg == LSM6DSO_CTRL3_C && (tx[i] & LSM6DSO_CTRL3_SW_RESET)) {
                fake->reset_polls_remaining = 3;
            }
        }
    }

    return 0;
}

static Lsm6dsoBus fake_bus(FakeImu *fake)
{
    Lsm6dsoBus bus = { fake_transfer, fake };
    return bus;
}

static void put_int16(FakeImu *fake, uint8_t reg, int16_t value)
{
    fake->regs[reg] = (uint8_t)((uint16_t)value & 0xFFu);
    fake->regs[reg + 1] = (uint8_t)((uint16_t)value >> 8);
}

static int nearly_equal(float a, float b, float tolerance)
{
    return fabsf(a - b) < tolerance;
}

static void test_init_configures_registers(void)
{
    FakeImu fake;
    fake_init(&fake);

    Lsm6dso imu;
    Lsm6dsoConfig config = lsm6dso_default_config();

    assert(lsm6dso_init(&imu, fake_bus(&fake), &config) == LSM6DSO_OK);

    /* 833 Hz = 0111 in the top nibble; ±8 g = 11, ±2000 °/s = 11. */
    assert(fake.regs[LSM6DSO_CTRL1_XL] == 0x7C);
    assert(fake.regs[LSM6DSO_CTRL2_G] == 0x7C);
    assert(fake.regs[LSM6DSO_CTRL3_C] == 0x44);
    assert(fake.regs[LSM6DSO_CTRL4_C] == 0x04);
    assert(fake.regs[LSM6DSO_INT1_CTRL] == 0x02);
}

static void test_range_encoding(void)
{
    /* The accelerometer encoding is not in numeric order. */
    struct { Lsm6dsoAccelRange range; uint8_t bits; } accel[] = {
        { LSM6DSO_ACCEL_2G, 0x0 }, { LSM6DSO_ACCEL_4G, 0x8 },
        { LSM6DSO_ACCEL_8G, 0xC }, { LSM6DSO_ACCEL_16G, 0x4 }
    };

    for (int i = 0; i < 4; i++) {
        FakeImu fake;
        fake_init(&fake);

        Lsm6dsoConfig config = lsm6dso_default_config();
        config.odr = LSM6DSO_ODR_416_HZ;
        config.accel_range = accel[i].range;
        config.gyro_range = LSM6DSO_GYRO_500_DPS;

        Lsm6dso imu;
        assert(lsm6dso_init(&imu, fake_bus(&fake), &config) == LSM6DSO_OK);
        assert(fake.regs[LSM6DSO_CTRL1_XL] == (0x60 | accel[i].bits));
        assert(fake.regs[LSM6DSO_CTRL2_G] == 0x64);
    }
}

static void test_wrong_id_stops_before_configuring(void)
{
    FakeImu fake;
    fake_init(&fake);
    fake.regs[LSM6DSO_WHO_AM_I] = 0x00; /* typical of a wiring fault */

    Lsm6dso imu;
    assert(lsm6dso_init(&imu, fake_bus(&fake), 0) == LSM6DSO_ERR_WRONG_ID);
    assert(imu.last_id == 0x00);
    assert(fake.writes == 0);

    ImuSample sample;
    assert(lsm6dso_read(&imu, &sample, 0) == LSM6DSO_ERR_NOT_INITIALISED);
}

static void test_reset_timeout_is_reported(void)
{
    FakeImu fake;
    fake_init(&fake);
    fake.reset_never_finishes = 1;

    Lsm6dso imu;
    assert(lsm6dso_init(&imu, fake_bus(&fake), 0) == LSM6DSO_ERR_RESET_TIMEOUT);
}

static void test_bus_failure_is_reported(void)
{
    FakeImu fake;
    fake_init(&fake);
    fake.fail_bus = 1;

    Lsm6dso imu;
    assert(lsm6dso_init(&imu, fake_bus(&fake), 0) == LSM6DSO_ERR_BUS);
}

static void test_read_converts_units(void)
{
    FakeImu fake;
    fake_init(&fake);

    Lsm6dso imu;
    assert(lsm6dso_init(&imu, fake_bus(&fake), 0) == LSM6DSO_OK);

    /* ±2000 °/s: 70 mdps per count. ±8 g: 0.244 mg per count. */
    put_int16(&fake, LSM6DSO_OUTX_L_G + 0, 1000);   /*  70 °/s  */
    put_int16(&fake, LSM6DSO_OUTX_L_G + 2, -500);   /* -35 °/s  */
    put_int16(&fake, LSM6DSO_OUTX_L_G + 4, 0);
    put_int16(&fake, LSM6DSO_OUTX_L_A + 0, 0);
    put_int16(&fake, LSM6DSO_OUTX_L_A + 2, -2049);  /* -0.5 g */
    put_int16(&fake, LSM6DSO_OUTX_L_A + 4, 4098);   /*  1.0 g */
    fake.regs[LSM6DSO_STATUS_REG] = LSM6DSO_STATUS_XLDA | LSM6DSO_STATUS_GDA;

    ImuSample sample;
    Lsm6dsoRaw raw;
    assert(lsm6dso_read(&imu, &sample, &raw) == LSM6DSO_OK);

    assert(raw.gyro[1] == -500);
    assert(raw.accel[2] == 4098);

    assert(nearly_equal(sample.gyro_x, 70.0f, 0.001f));
    assert(nearly_equal(sample.gyro_y, -35.0f, 0.001f));
    assert(nearly_equal(sample.gyro_z, 0.0f, 0.001f));
    assert(nearly_equal(sample.accel_y, -0.5f * 9.80665f, 0.01f));
    assert(nearly_equal(sample.accel_z, 9.80665f, 0.01f));
}

static void test_read_is_one_burst(void)
{
    FakeImu fake;
    fake_init(&fake);

    Lsm6dso imu;
    assert(lsm6dso_init(&imu, fake_bus(&fake), 0) == LSM6DSO_OK);
    fake.regs[LSM6DSO_STATUS_REG] = LSM6DSO_STATUS_XLDA | LSM6DSO_STATUS_GDA;

    int before = fake.transfers;
    ImuSample sample;
    assert(lsm6dso_read(&imu, &sample, 0) == LSM6DSO_OK);

    /* One status read, then all twelve data bytes in one transfer. */
    assert(fake.transfers - before == 2);
    assert(fake.last_len == 13);
}

static void test_no_new_data_leaves_sample_unchanged(void)
{
    FakeImu fake;
    fake_init(&fake);

    Lsm6dso imu;
    assert(lsm6dso_init(&imu, fake_bus(&fake), 0) == LSM6DSO_OK);

    /* Only the accelerometer is ready. */
    fake.regs[LSM6DSO_STATUS_REG] = LSM6DSO_STATUS_XLDA;

    ImuSample sample = { 1, 2, 3, 4, 5, 6 };
    assert(lsm6dso_read(&imu, &sample, 0) == LSM6DSO_ERR_NO_NEW_DATA);
    assert(sample.gyro_x == 1 && sample.accel_z == 6);
}

static void test_mounting_rotates_axes(void)
{
    FakeImu fake;
    fake_init(&fake);

    /*
     * Board turned 90° on the frame: sensor y points to the aircraft's
     * front, sensor x points to its left.
     */
    Lsm6dsoConfig config = lsm6dso_default_config();
    config.accel_range = LSM6DSO_ACCEL_2G;
    config.mounting.body_axis[0] = 1;
    config.mounting.body_axis[1] = 0;
    config.mounting.body_axis[2] = 2;
    config.mounting.sign[0] = 1;
    config.mounting.sign[1] = -1;
    config.mounting.sign[2] = 1;

    Lsm6dso imu;
    assert(lsm6dso_init(&imu, fake_bus(&fake), &config) == LSM6DSO_OK);

    put_int16(&fake, LSM6DSO_OUTX_L_A + 0, 8197);   /* sensor x: 0.5 g */
    put_int16(&fake, LSM6DSO_OUTX_L_A + 2, 0);
    put_int16(&fake, LSM6DSO_OUTX_L_A + 4, 16393);  /* sensor z: 1 g */
    fake.regs[LSM6DSO_STATUS_REG] = LSM6DSO_STATUS_XLDA | LSM6DSO_STATUS_GDA;

    ImuSample sample;
    assert(lsm6dso_read(&imu, &sample, 0) == LSM6DSO_OK);

    assert(nearly_equal(sample.accel_x, 0.0f, 0.01f));
    assert(nearly_equal(sample.accel_y, -0.5f * 9.80665f, 0.01f));
    assert(nearly_equal(sample.accel_z, 9.80665f, 0.01f));
}

static void test_temperature(void)
{
    FakeImu fake;
    fake_init(&fake);

    Lsm6dso imu;
    assert(lsm6dso_init(&imu, fake_bus(&fake), 0) == LSM6DSO_OK);

    put_int16(&fake, LSM6DSO_OUT_TEMP_L, 256 * 3); /* 25 + 3 °C */

    float celsius = 0.0f;
    assert(lsm6dso_read_temperature(&imu, &celsius) == LSM6DSO_OK);
    assert(nearly_equal(celsius, 28.0f, 0.001f));
}

static void test_null_arguments(void)
{
    Lsm6dsoBus no_bus = { 0, 0 };
    Lsm6dso imu;

    assert(lsm6dso_init(0, no_bus, 0) == LSM6DSO_ERR_NULL);
    assert(lsm6dso_init(&imu, no_bus, 0) == LSM6DSO_ERR_NULL);
    assert(lsm6dso_read(0, 0, 0) == LSM6DSO_ERR_NULL);
}

int main(void)
{
    test_init_configures_registers();
    test_range_encoding();
    test_wrong_id_stops_before_configuring();
    test_reset_timeout_is_reported();
    test_bus_failure_is_reported();
    test_read_converts_units();
    test_read_is_one_burst();
    test_no_new_data_leaves_sample_unchanged();
    test_mounting_rotates_axes();
    test_temperature();
    test_null_arguments();

    printf("All LSM6DSO driver tests passed.\n");
    return 0;
}
