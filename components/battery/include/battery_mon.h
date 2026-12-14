/**
 * @file battery_mon.h
 * @brief Battery Voltage ADC Monitoring and Charger Status for ESP32-C6.
 */

#ifndef BATTERY_MON_H
#define BATTERY_MON_H

#include <stdint.h>
#include "esp_err.h"
#include "driver/gpio.h"
#include "imu_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BATTERY_ADC_CHANNEL        ADC_CHANNEL_1      /* GPIO1 on ESP32-C6 */
#define DEFAULT_CHARGER_STATUS_PIN GPIO_NUM_2         /* Configurable charger status input */

typedef struct {
    gpio_num_t charger_pin;
    float divider_ratio;       /* e.g. 2.0f for equal resistor divider */
} battery_config_t;

/**
 * @brief Initializes ADC1 channel 1 and charger status pin.
 */
esp_err_t battery_mon_init(const battery_config_t *config);

/**
 * @brief Measures battery voltage in millivolts.
 */
uint16_t battery_mon_get_voltage_mv(void);

/**
 * @brief Estimates battery percentage (0 - 100%) based on LiPo discharge profile.
 */
uint8_t battery_mon_percentage(uint16_t mv);

/**
 * @brief Gets hardware charging state.
 */
charging_state_t battery_mon_get_charging_state(uint8_t pct);

#ifdef __cplusplus
}
#endif

#endif /* BATTERY_MON_H */
