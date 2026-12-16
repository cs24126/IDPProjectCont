/**
 * @file power_mgmt.c
 * @brief Power Management & Deep Sleep Implementation for ESP32-C6.
 */

#include "power_mgmt.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_idf_version.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/rtc_io.h"

static const char *TAG = "PowerMgmt";
static power_down_callback_t s_shutdown_callback = NULL;

static void power_switch_monitor_task(void *pvParameters)
{
    ESP_LOGI(TAG, "Power switch monitor active on GPIO %d", POWER_SWITCH_GPIO);
    while (1) {
        int level = gpio_get_level(POWER_SWITCH_GPIO);
        if (level == 0) {
            vTaskDelay(pdMS_TO_TICKS(40));
            if (gpio_get_level(POWER_SWITCH_GPIO)) continue; // Switch turned to LOW -> Enter Deep Sleep
            ESP_LOGW(TAG, "Power switch turned OFF (LOW). Initiating graceful shutdown...");
            power_mgmt_enter_deep_sleep();
        }
        vTaskDelay(pdMS_TO_TICKS(100)); // Poll at 10 Hz with debounce
    }
}

esp_err_t power_mgmt_init(power_down_callback_t callback)
{
    s_shutdown_callback = callback;
    rtc_gpio_deinit(POWER_SWITCH_GPIO);

    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << POWER_SWITCH_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    esp_err_t ret = gpio_config(&io_conf);
    if (ret != ESP_OK) return ret;

    if (xTaskCreate(power_switch_monitor_task,"pwr_mon_task",4096,NULL,5,NULL)!=pdPASS) return ESP_ERR_NO_MEM;
    return ESP_OK;
}

void power_mgmt_enter_deep_sleep(void)
{
    // EXT1 uses LP GPIO0 on ESP32-C6. Check wake setup while peripherals still run.
    esp_err_t rc=esp_sleep_enable_ext1_wakeup_io(1ULL<<POWER_SWITCH_GPIO,ESP_EXT1_WAKEUP_ANY_HIGH);
    if (rc!=ESP_OK) {
        ESP_LOGE(TAG,"Wake setup failed: %s",esp_err_to_name(rc));
        return;
    }
    if (gpio_get_level(POWER_SWITCH_GPIO)) return;
    if (s_shutdown_callback) s_shutdown_callback();
    rtc_gpio_init(POWER_SWITCH_GPIO);
    rtc_gpio_set_direction(POWER_SWITCH_GPIO,RTC_GPIO_MODE_INPUT_ONLY);
    rtc_gpio_pullup_en(POWER_SWITCH_GPIO);
    rtc_gpio_pulldown_dis(POWER_SWITCH_GPIO);
    esp_deep_sleep_start();
}

bool power_mgmt_is_gpio_wakeup(void)
{
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
    uint32_t causes = esp_sleep_get_wakeup_causes();
    return (causes & ((1U << ESP_SLEEP_WAKEUP_EXT1) | (1U << ESP_SLEEP_WAKEUP_GPIO))) != 0;
#else
    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    return (cause == ESP_SLEEP_WAKEUP_EXT1 || cause == ESP_SLEEP_WAKEUP_GPIO);
#endif
}
