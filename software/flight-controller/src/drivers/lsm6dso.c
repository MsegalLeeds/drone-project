#include "lsm6dso.h"

#include <string.h>

#define STANDARD_GRAVITY 9.80665f

/* How many times to poll CTRL3_C for the end of a software reset. */
#define RESET_POLL_LIMIT 100

/* Largest single transfer: address byte + 12 data bytes. */
#define MAX_TRANSFER 13

/* Datasheet sensitivities. */
static const float ACCEL_MG_PER_LSB[] = { 0.061f, 0.122f, 0.244f, 0.488f };
static const float GYRO_MDPS_PER_LSB[] = { 8.75f, 17.5f, 35.0f, 70.0f };

/*
 * CTRL1_XL FS_XL bits [3:2]. The encoding is not in order:
 * 00 = ±2 g, 10 = ±4 g, 11 = ±8 g, 01 = ±16 g.
 */
static const uint8_t ACCEL_FS_BITS[] = { 0x0u, 0x8u, 0xCu, 0x4u };

/* CTRL2_G FS_G bits [3:2]: 00 = 250, 01 = 500, 10 = 1000, 11 = 2000 °/s. */
static const uint8_t GYRO_FS_BITS[] = { 0x0u, 0x4u, 0x8u, 0xCu };

Lsm6dsoConfig lsm6dso_default_config(void)
{
    Lsm6dsoConfig config = {
        .odr = LSM6DSO_ODR_833_HZ,
        .accel_range = LSM6DSO_ACCEL_8G,
        .gyro_range = LSM6DSO_GYRO_2000_DPS,
        .mounting = {
            .body_axis = { 0, 1, 2 },
            .sign = { 1, 1, 1 }
        },
        .enable_data_ready_interrupt = 1
    };

    return config;
}

static Lsm6dsoStatus read_registers(
    Lsm6dso *dev,
    uint8_t first_register,
    uint8_t *data,
    size_t count
)
{
    uint8_t tx[MAX_TRANSFER] = { 0 };
    uint8_t rx[MAX_TRANSFER] = { 0 };

    if (count + 1 > MAX_TRANSFER) {
        return LSM6DSO_ERR_BUS;
    }

    tx[0] = (uint8_t)(first_register | LSM6DSO_SPI_READ);

    if (dev->bus.transfer(dev->bus.context, tx, rx, count + 1) != 0) {
        return LSM6DSO_ERR_BUS;
    }

    memcpy(data, &rx[1], count);
    return LSM6DSO_OK;
}

static Lsm6dsoStatus write_register(
    Lsm6dso *dev,
    uint8_t reg,
    uint8_t value
)
{
    uint8_t tx[2] = { (uint8_t)(reg & 0x7Fu), value };
    uint8_t rx[2] = { 0 };

    if (dev->bus.transfer(dev->bus.context, tx, rx, 2) != 0) {
        return LSM6DSO_ERR_BUS;
    }

    return LSM6DSO_OK;
}

Lsm6dsoStatus lsm6dso_read_id(Lsm6dso *dev, uint8_t *id)
{
    if (dev == 0 || id == 0 || dev->bus.transfer == 0) {
        return LSM6DSO_ERR_NULL;
    }

    return read_registers(dev, LSM6DSO_WHO_AM_I, id, 1);
}

#define TRY(call)                         \
    do {                                  \
        Lsm6dsoStatus status_ = (call);   \
        if (status_ != LSM6DSO_OK) {      \
            return status_;               \
        }                                 \
    } while (0)

Lsm6dsoStatus lsm6dso_init(
    Lsm6dso *dev,
    Lsm6dsoBus bus,
    const Lsm6dsoConfig *config
)
{
    if (dev == 0 || bus.transfer == 0) {
        return LSM6DSO_ERR_NULL;
    }

    memset(dev, 0, sizeof(*dev));
    dev->bus = bus;
    dev->config = config != 0 ? *config : lsm6dso_default_config();

    /* 1. Is the right chip answering? */
    TRY(lsm6dso_read_id(dev, &dev->last_id));

    if (dev->last_id != LSM6DSO_DEVICE_ID) {
        return LSM6DSO_ERR_WRONG_ID;
    }

    /* 2. Start from a known state. */
    TRY(write_register(dev, LSM6DSO_CTRL3_C, LSM6DSO_CTRL3_SW_RESET));

    int reset_done = 0;

    for (int i = 0; i < RESET_POLL_LIMIT; i++) {
        uint8_t ctrl3 = 0;
        TRY(read_registers(dev, LSM6DSO_CTRL3_C, &ctrl3, 1));

        if ((ctrl3 & LSM6DSO_CTRL3_SW_RESET) == 0) {
            reset_done = 1;
            break;
        }
    }

    if (!reset_done) {
        return LSM6DSO_ERR_RESET_TIMEOUT;
    }

    /*
     * 3. Keep sample bytes together, allow burst reads, and turn off
     * the I²C interface so SPI traffic cannot be misread as I²C.
     */
    TRY(write_register(dev, LSM6DSO_CTRL3_C,
                       LSM6DSO_CTRL3_BDU | LSM6DSO_CTRL3_IF_INC));
    TRY(write_register(dev, LSM6DSO_CTRL4_C, LSM6DSO_CTRL4_I2C_DISABLE));

    /* 4. Rates and ranges. */
    uint8_t odr_bits = (uint8_t)((dev->config.odr & 0xFu) << 4);

    TRY(write_register(dev, LSM6DSO_CTRL1_XL,
                       (uint8_t)(odr_bits | ACCEL_FS_BITS[dev->config.accel_range])));
    TRY(write_register(dev, LSM6DSO_CTRL2_G,
                       (uint8_t)(odr_bits | GYRO_FS_BITS[dev->config.gyro_range])));

    if (dev->config.enable_data_ready_interrupt) {
        TRY(write_register(dev, LSM6DSO_INT1_CTRL, LSM6DSO_INT1_DRDY_G));
    }

    dev->accel_ms2_per_lsb =
        ACCEL_MG_PER_LSB[dev->config.accel_range] * 0.001f * STANDARD_GRAVITY;
    dev->gyro_dps_per_lsb =
        GYRO_MDPS_PER_LSB[dev->config.gyro_range] * 0.001f;

    dev->initialised = 1;
    return LSM6DSO_OK;
}

static int16_t little_endian_16(const uint8_t *bytes)
{
    return (int16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
}

ImuSample lsm6dso_convert(const Lsm6dso *dev, const Lsm6dsoRaw *raw)
{
    float gyro[3];
    float accel[3];

    for (int i = 0; i < 3; i++) {
        gyro[i] = raw->gyro[i] * dev->gyro_dps_per_lsb;
        accel[i] = raw->accel[i] * dev->accel_ms2_per_lsb;
    }

    const Lsm6dsoMounting *m = &dev->config.mounting;

    ImuSample sample = {
        .gyro_x = m->sign[0] * gyro[m->body_axis[0]],
        .gyro_y = m->sign[1] * gyro[m->body_axis[1]],
        .gyro_z = m->sign[2] * gyro[m->body_axis[2]],
        .accel_x = m->sign[0] * accel[m->body_axis[0]],
        .accel_y = m->sign[1] * accel[m->body_axis[1]],
        .accel_z = m->sign[2] * accel[m->body_axis[2]]
    };

    return sample;
}

Lsm6dsoStatus lsm6dso_read(
    Lsm6dso *dev,
    ImuSample *out,
    Lsm6dsoRaw *raw
)
{
    if (dev == 0 || out == 0) {
        return LSM6DSO_ERR_NULL;
    }

    if (!dev->initialised) {
        return LSM6DSO_ERR_NOT_INITIALISED;
    }

    uint8_t status = 0;
    TRY(read_registers(dev, LSM6DSO_STATUS_REG, &status, 1));

    uint8_t both = LSM6DSO_STATUS_XLDA | LSM6DSO_STATUS_GDA;

    if ((status & both) != both) {
        return LSM6DSO_ERR_NO_NEW_DATA;
    }

    /* Gyro (0x22-0x27) and accelerometer (0x28-0x2D) in one burst. */
    uint8_t bytes[12];
    TRY(read_registers(dev, LSM6DSO_OUTX_L_G, bytes, sizeof(bytes)));

    Lsm6dsoRaw counts;

    for (int i = 0; i < 3; i++) {
        counts.gyro[i] = little_endian_16(&bytes[2 * i]);
        counts.accel[i] = little_endian_16(&bytes[6 + 2 * i]);
    }

    if (raw != 0) {
        *raw = counts;
    }

    *out = lsm6dso_convert(dev, &counts);
    return LSM6DSO_OK;
}

Lsm6dsoStatus lsm6dso_read_temperature(Lsm6dso *dev, float *celsius)
{
    if (dev == 0 || celsius == 0) {
        return LSM6DSO_ERR_NULL;
    }

    if (!dev->initialised) {
        return LSM6DSO_ERR_NOT_INITIALISED;
    }

    uint8_t bytes[2];
    TRY(read_registers(dev, LSM6DSO_OUT_TEMP_L, bytes, sizeof(bytes)));

    /* 256 LSB per °C, 0 = 25 °C. */
    *celsius = 25.0f + little_endian_16(bytes) / 256.0f;
    return LSM6DSO_OK;
}
