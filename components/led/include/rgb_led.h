/**
 * @file rgb_led.h
 * @brief Non-Blocking RGB LED State Machine for ESP32-C6.
 */

#ifndef RGB_LED_H
#define RGB_LED_H

#include <stdbool.h>
#include "led_level.h"
#include "esp_err.h"
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LED_RED_GPIO    GPIO_NUM_18
#define LED_GREEN_GPIO  GPIO_NUM_20
#define LED_BLUE_GPIO   GPIO_NUM_19

typedef struct {
    bool common_anode;      /**< true if active LOW, false if active HIGH */
} led_config_t;

/**
 * @brief Initializes RGB LED GPIOs and starts non-blocking animation timer.
 */
esp_err_t rgb_led_init(const led_config_t *config);

/**
 * @brief Sets the active LED visual pattern.
 */
void rgb_led_set_mode(led_mode_t mode);

#ifdef __cplusplus
}
#endif

#endif /* RGB_LED_H */
