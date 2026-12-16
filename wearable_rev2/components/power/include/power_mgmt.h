/**
 * @file power_mgmt.h
 * @brief Power Management and Deep Sleep Control for ESP32-C6.
 */

#ifndef POWER_MGMT_H
#define POWER_MGMT_H

#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

#define POWER_SWITCH_GPIO   GPIO_NUM_0

typedef void (*power_down_callback_t)(void);

/**
 * @brief Initializes power switch monitoring and registers graceful shutdown callback.
 */
esp_err_t power_mgmt_init(power_down_callback_t callback);

/**
 * @brief Initiates graceful entry into ESP32-C6 Deep Sleep.
 */
void power_mgmt_enter_deep_sleep(void);

/**
 * @brief Checks if device just woke up from deep sleep via GPIO0.
 */
bool power_mgmt_is_gpio_wakeup(void);

#ifdef __cplusplus
}
#endif

#endif /* POWER_MGMT_H */
