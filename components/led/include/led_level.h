#pragma once
#include <stdbool.h>

typedef enum {
    LED_MODE_OFF = 0,
    LED_MODE_SEARCHING,     /**< Red search pulse */
    LED_MODE_CONNECTED,     /**< Green connected pulse */
    LED_MODE_CHARGING       /**< Solid red (Highest priority) */
} led_mode_t;

typedef struct {
    bool red, green, blue;
} led_levels_t;

// The wearable uses a common-anode LED. LOW sinks current and lights the channel.
static inline bool led_gpio_level(bool common_anode, bool on)
{
    return common_anode ? !on : on;
}

static inline led_levels_t led_levels(led_mode_t mode, bool pulse, bool common_anode)
{
    return (led_levels_t){
        .red = led_gpio_level(common_anode, mode == LED_MODE_CHARGING || (mode == LED_MODE_SEARCHING && pulse)),
        .green = led_gpio_level(common_anode, mode == LED_MODE_CONNECTED && pulse),
        .blue = led_gpio_level(common_anode, false),
    };
}
