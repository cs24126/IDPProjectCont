/**
 * @file rgb_led.c
 * @brief Non-Blocking RGB LED Driver using FreeRTOS Timer.
 */

#include "rgb_led.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/timers.h"

static const char *TAG = "RGB_LED";

static led_config_t s_cfg;
static led_mode_t s_current_mode = LED_MODE_OFF;
static TimerHandle_t s_led_timer = NULL;
static unsigned blink_phase;
static portMUX_TYPE mode_lock = portMUX_INITIALIZER_UNLOCKED;

static void apply_mode(led_mode_t mode, bool pulse)
{
    led_levels_t levels = led_levels(mode, pulse, s_cfg.common_anode);
    gpio_set_level(LED_RED_GPIO, levels.red);
    gpio_set_level(LED_GREEN_GPIO, levels.green);
    gpio_set_level(LED_BLUE_GPIO, levels.blue);
}

static void led_timer_callback(TimerHandle_t xTimer)
{
    taskENTER_CRITICAL(&mode_lock);
    bool pulse=(blink_phase++ % 10)==0;
    apply_mode(s_current_mode, pulse);
    taskEXIT_CRITICAL(&mode_lock);
}

esp_err_t rgb_led_init(const led_config_t *config)
{
    s_cfg = *config;

    // Preload inactive latches before enabling the output drivers.
    apply_mode(LED_MODE_OFF, false);
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << LED_RED_GPIO) | (1ULL << LED_GREEN_GPIO) | (1ULL << LED_BLUE_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    esp_err_t ret = gpio_config(&io_conf);
    if (ret != ESP_OK) return ret;

    apply_mode(LED_MODE_OFF, false);

    // Create 200 ms non-blocking update timer
    s_led_timer = xTimerCreate("led_timer", pdMS_TO_TICKS(200), pdTRUE, NULL, led_timer_callback);
    if (!s_led_timer || xTimerStart(s_led_timer, 0) != pdPASS) return ESP_ERR_NO_MEM;

    ESP_LOGI(TAG, "RGB LED initialized (Common Anode: %d).", s_cfg.common_anode);
    return ESP_OK;
}

void rgb_led_set_mode(led_mode_t mode)
{
    taskENTER_CRITICAL(&mode_lock);
    s_current_mode = mode;
    if (mode==LED_MODE_OFF) apply_mode(LED_MODE_OFF, false);
    taskEXIT_CRITICAL(&mode_lock);
}
