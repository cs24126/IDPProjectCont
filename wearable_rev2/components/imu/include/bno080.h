/**
 * @file bno080.h
 * @brief High-Performance ESP-IDF Driver for BNO080 IMU over I2C with Hardware Interrupt.
 * 
 * Implements SHTP (Sensor Hub Transport Protocol) and SH-2 report decoding.
 * Uses the configured report interval without busy-waiting by utilizing GPIO INT notification.
 */

#ifndef BNO080_H
#define BNO080_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "imu_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Default Hardware Assignments */
#define BNO080_DEFAULT_I2C_ADDR_A    0x4A  /* SA0 = 0 (GND) */
#define BNO080_DEFAULT_I2C_ADDR_B    0x4B  /* SA0 = 1 (VDD) */
#define BNO080_DEFAULT_SCL_PIN       GPIO_NUM_18
#define BNO080_DEFAULT_SDA_PIN       GPIO_NUM_20
#define BNO080_DEFAULT_INT_PIN       GPIO_NUM_21
#define BNO080_DEFAULT_RST_PIN       GPIO_NUM_2

#define BNO080_BUS_HZ 400000
unsigned bno080_irq_edges(void);
unsigned bno080_reset_reports(void);

/* SHTP Protocol Channels */
#define SHTP_CHAN_COMMAND            0
#define SHTP_CHAN_EXECUTABLE         1
#define SHTP_CHAN_CONTROL            2
#define SHTP_CHAN_REPORTS            3
#define SHTP_CHAN_WAKE_REPORTS       4
#define SHTP_CHAN_GYRO_ROTATION      5

/* SH-2 Report IDs */
#define SENSOR_REPORT_ACCELEROMETER          0x01
#define SENSOR_REPORT_GYROSCOPE              0x02
#define SENSOR_REPORT_MAGNETIC_FIELD         0x03
#define SENSOR_REPORT_LINEAR_ACCELERATION    0x04
#define SENSOR_REPORT_ROTATION_VECTOR        0x05
#define SENSOR_REPORT_GRAVITY                0x06
#define SENSOR_REPORT_GAME_ROTATION_VECTOR   0x08
#define SENSOR_REPORT_COMMAND_RESPONSE       0xF1
#define SENSOR_REPORT_COMMAND_REQUEST        0xF2

/* SHTP Command IDs */
#define SH2_CMD_ERRORS                       1
#define SH2_CMD_COUNTER                      2
#define SH2_CMD_TARE                         3
#define SH2_CMD_INITIALIZE                   4
#define SH2_CMD_SAVE_DCD                     6
#define SH2_CMD_ME_CALIBRATE                 7
#define SH2_CMD_DCD_PERIOD_SAVE              9

typedef struct {
    uint8_t i2c_addr;
    i2c_port_t i2c_port;
    gpio_num_t sda_pin;
    gpio_num_t scl_pin;
    gpio_num_t int_pin;
    gpio_num_t rst_pin;
    uint32_t i2c_freq_hz;
    TaskHandle_t notification_task;
} bno080_config_t;

/**
 * @brief Initializes I2C bus and BNO080 sensor in interrupt-driven mode.
 */
esp_err_t bno080_init(const bno080_config_t *config);

/**
 * @brief Configures the Rotation Vector report interval in microseconds.
 */
esp_err_t bno080_enable_rotation_vector(uint32_t report_interval_us);

/**
 * @brief Configures a Game Rotation Vector report (no magnetometer).
 *
 * This is the report used by the Kinetism Physio_A reference firmware.
 */
esp_err_t bno080_enable_game_rotation_vector(uint32_t report_interval_us);

/**
 * @brief Reads the next available IMU sample. Blocks until sample ready or timeout.
 */
esp_err_t bno080_read_sample(imu_sample_raw_t *out_sample, int64_t *time_us, TickType_t timeout_ticks);

/**
 * @brief Initiates BNO080 ME (MotionEngine) calibration for accel, gyro, mag.
 */
esp_err_t bno080_start_calibration(bool cal_accel, bool cal_gyro, bool cal_mag);

/**
 * @brief Saves Dynamic Calibration Data (DCD) to sensor non-volatile flash.
 */
esp_err_t bno080_save_dcd(void);

/**
 * @brief Hardware resets the BNO080 using the RST pin.
 */
esp_err_t bno080_hardware_reset(void);
esp_err_t bno080_sleep(void);

/**
 * @brief Checks if data is ready to read (INT pin low).
 */
bool bno080_data_available(void);

#ifdef __cplusplus
}
#endif

#endif /* BNO080_H */
