#ifndef LSM6DSO_H
#define LSM6DSO_H

#include <stddef.h>
#include <stdint.h>

#include "imu.h"

/*
 * Driver for the ST LSM6DSO 6-axis IMU (SparkFun Qwiic 6DoF breakout).
 *
 * The driver never touches STM32 registers. The board code supplies one
 * function that performs a full-duplex SPI transfer with chip select held
 * low for the whole transfer. That keeps the driver testable on the Mac
 * with a fake sensor, and portable to any board.
 *
 * Register addresses and bit meanings are from the LSM6DSO datasheet
 * (DS12140). Check them against the datasheet revision you have before
 * flight.
 */

/* Registers used by this driver. */
#define LSM6DSO_INT1_CTRL   0x0Du
#define LSM6DSO_WHO_AM_I    0x0Fu
#define LSM6DSO_CTRL1_XL    0x10u
#define LSM6DSO_CTRL2_G     0x11u
#define LSM6DSO_CTRL3_C     0x12u
#define LSM6DSO_CTRL4_C     0x13u
#define LSM6DSO_STATUS_REG  0x1Eu
#define LSM6DSO_OUT_TEMP_L  0x20u
#define LSM6DSO_OUTX_L_G    0x22u
#define LSM6DSO_OUTX_L_A    0x28u

#define LSM6DSO_DEVICE_ID   0x6Cu

/* SPI: set bit 7 of the address byte to read. */
#define LSM6DSO_SPI_READ    0x80u

/* CTRL3_C bits. */
#define LSM6DSO_CTRL3_BDU       0x40u /* hold both bytes of a sample together */
#define LSM6DSO_CTRL3_IF_INC    0x04u /* auto-increment address in bursts */
#define LSM6DSO_CTRL3_SW_RESET  0x01u

/* CTRL4_C bits. */
#define LSM6DSO_CTRL4_I2C_DISABLE 0x04u

/* STATUS_REG bits. */
#define LSM6DSO_STATUS_XLDA 0x01u /* new accelerometer sample */
#define LSM6DSO_STATUS_GDA  0x02u /* new gyro sample */

/* INT1_CTRL bits. */
#define LSM6DSO_INT1_DRDY_G 0x02u

/*
 * Returns 0 on success, anything else on a bus failure.
 * tx and rx are both len bytes long.
 */
typedef int (*Lsm6dsoTransfer)(
    void *context,
    const uint8_t *tx,
    uint8_t *rx,
    size_t len
);

typedef struct {
    Lsm6dsoTransfer transfer;
    void *context;
} Lsm6dsoBus;

/* Output data rate, written to the top four bits of CTRL1_XL/CTRL2_G. */
typedef enum {
    LSM6DSO_ODR_104_HZ  = 0x4,
    LSM6DSO_ODR_208_HZ  = 0x5,
    LSM6DSO_ODR_416_HZ  = 0x6,
    LSM6DSO_ODR_833_HZ  = 0x7,
    LSM6DSO_ODR_1660_HZ = 0x8,
    LSM6DSO_ODR_3330_HZ = 0x9,
    LSM6DSO_ODR_6660_HZ = 0xA
} Lsm6dsoOdr;

typedef enum {
    LSM6DSO_ACCEL_2G,
    LSM6DSO_ACCEL_4G,
    LSM6DSO_ACCEL_8G,
    LSM6DSO_ACCEL_16G
} Lsm6dsoAccelRange;

typedef enum {
    LSM6DSO_GYRO_250_DPS,
    LSM6DSO_GYRO_500_DPS,
    LSM6DSO_GYRO_1000_DPS,
    LSM6DSO_GYRO_2000_DPS
} Lsm6dsoGyroRange;

/*
 * How the sensor is mounted. body_axis[i] = which sensor axis
 * (0 = x, 1 = y, 2 = z) becomes aircraft axis i, and sign[i] = +1 or -1.
 *
 * The project convention (see imu.c) is that a level aircraft reads
 * +9.81 m/s² on z, and rolling right side down makes accel_y positive.
 * Confirm the mounting by resting the board on each face.
 */
typedef struct {
    uint8_t body_axis[3];
    int8_t sign[3];
} Lsm6dsoMounting;

typedef struct {
    Lsm6dsoOdr odr;
    Lsm6dsoAccelRange accel_range;
    Lsm6dsoGyroRange gyro_range;
    Lsm6dsoMounting mounting;
    int enable_data_ready_interrupt; /* gyro data-ready on INT1 */
} Lsm6dsoConfig;

typedef enum {
    LSM6DSO_OK = 0,
    LSM6DSO_ERR_NULL,
    LSM6DSO_ERR_BUS,
    LSM6DSO_ERR_WRONG_ID,
    LSM6DSO_ERR_RESET_TIMEOUT,
    LSM6DSO_ERR_NOT_INITIALISED,
    LSM6DSO_ERR_NO_NEW_DATA
} Lsm6dsoStatus;

typedef struct {
    Lsm6dsoBus bus;
    Lsm6dsoConfig config;
    float gyro_dps_per_lsb;
    float accel_ms2_per_lsb;
    uint8_t last_id;
    int initialised;
} Lsm6dso;

/* Raw two's-complement counts straight from the sensor. */
typedef struct {
    int16_t gyro[3];
    int16_t accel[3];
} Lsm6dsoRaw;

/*
 * 833 Hz, ±8 g, ±2000 °/s, sensor axes = aircraft axes, data-ready on
 * INT1. A wide range suits a drone: vibration and flips saturate small
 * ranges.
 */
Lsm6dsoConfig lsm6dso_default_config(void);

/*
 * Checks WHO_AM_I, resets the sensor and applies the configuration.
 * On LSM6DSO_ERR_WRONG_ID, dev->last_id holds what was read: 0x00 or
 * 0xFF usually means wiring, power or chip select.
 */
Lsm6dsoStatus lsm6dso_init(
    Lsm6dso *dev,
    Lsm6dsoBus bus,
    const Lsm6dsoConfig *config
);

/* Reads WHO_AM_I only. */
Lsm6dsoStatus lsm6dso_read_id(Lsm6dso *dev, uint8_t *id);

/*
 * Reads one gyro + accelerometer sample if both are new.
 * Returns LSM6DSO_ERR_NO_NEW_DATA, leaving out unchanged, otherwise.
 * raw may be NULL; when given it receives the unconverted counts in
 * sensor axes, which is what you want to log for calibration and ML.
 */
Lsm6dsoStatus lsm6dso_read(
    Lsm6dso *dev,
    ImuSample *out,
    Lsm6dsoRaw *raw
);

/* Die temperature in °C. */
Lsm6dsoStatus lsm6dso_read_temperature(Lsm6dso *dev, float *celsius);

/* Conversion used by lsm6dso_read(), exposed for replaying raw logs. */
ImuSample lsm6dso_convert(const Lsm6dso *dev, const Lsm6dsoRaw *raw);

#endif
