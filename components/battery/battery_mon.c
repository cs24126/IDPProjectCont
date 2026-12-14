/**
 * @file battery_mon.c
 * @brief Battery Voltage ADC & Charging State Driver for ESP32-C6.
 */

#include "battery_mon.h"
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

static const char *TAG = "BatteryMon";

static adc_oneshot_unit_handle_t s_adc_handle = NULL;
static adc_cali_handle_t s_cali_handle = NULL;
static bool s_cali_enabled = false;
static battery_config_t s_cfg;

// LiPo voltage lookup table (mV vs SOC %)
static const struct {
    uint16_t mv;
    uint8_t  soc;
} LIPO_LUT[] = {
    {4200, 100},
    {4060, 90},
    {3980, 80},
    {3920, 70},
    {3870, 60},
    {3820, 50},
    {3790, 40},
    {3770, 30},
    {3740, 20},
    {3680, 10},
    {3450, 5},
    {3300, 0}
};

esp_err_t battery_mon_init(const battery_config_t *config)
{
    s_cfg = *config;

    // Configure ADC1
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    esp_err_t ret = adc_oneshot_new_unit(&init_config, &s_adc_handle);
    if (ret != ESP_OK) return ret;

    adc_oneshot_chan_cfg_t chan_config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    ret = adc_oneshot_config_channel(s_adc_handle, BATTERY_ADC_CHANNEL, &chan_config);
    if (ret != ESP_OK) return ret;

    // Configure calibration if supported
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = ADC_UNIT_1,
        .chan = BATTERY_ADC_CHANNEL,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_config, &s_cali_handle) == ESP_OK) {
        s_cali_enabled = true;
    }
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    adc_cali_line_fitting_config_t cali_config = {
        .unit_id = ADC_UNIT_1,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    if (adc_cali_create_scheme_line_fitting(&cali_config, &s_cali_handle) == ESP_OK) {
        s_cali_enabled = true;
    }
#endif

    // Configure Charger Status GPIO if valid
    if (s_cfg.charger_pin != GPIO_NUM_NC) {
        gpio_config_t io_conf = {
            .pin_bit_mask = (1ULL << s_cfg.charger_pin),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE
        };
        gpio_config(&io_conf);
        ESP_LOGI(TAG, "Charger status pin configured on GPIO %d", s_cfg.charger_pin);
    }

    ESP_LOGI(TAG, "Battery monitor initialized successfully.");
    return ESP_OK;
}

uint16_t battery_mon_get_voltage_mv(void)
{
    if (!s_adc_handle || !s_cali_enabled) return 0;

    int raw = 0;
    // Discard the first conversion after the five-second idle interval.
    if (adc_oneshot_read(s_adc_handle,BATTERY_ADC_CHANNEL,&raw)!=ESP_OK) return 0;
    esp_err_t ret = adc_oneshot_read(s_adc_handle, BATTERY_ADC_CHANNEL, &raw);
    if (ret != ESP_OK) return 0;

    int voltage_mv = 0;
    if (adc_cali_raw_to_voltage(s_cali_handle, raw, &voltage_mv)!=ESP_OK) return 0;

    float bat_mv = (float)voltage_mv * (s_cfg.divider_ratio > 0 ? s_cfg.divider_ratio : 2.0f);
    return (uint16_t)bat_mv;
}

uint8_t battery_mon_percentage(uint16_t mv)
{
    if (mv >= LIPO_LUT[0].mv) return 100;
    if (mv <= LIPO_LUT[sizeof(LIPO_LUT)/sizeof(LIPO_LUT[0]) - 1].mv) return 0;

    for (size_t i = 0; i < (sizeof(LIPO_LUT)/sizeof(LIPO_LUT[0]) - 1); i++) {
        if (mv <= LIPO_LUT[i].mv && mv >= LIPO_LUT[i+1].mv) {
            float span_mv = LIPO_LUT[i].mv - LIPO_LUT[i+1].mv;
            float span_soc = LIPO_LUT[i].soc - LIPO_LUT[i+1].soc;
            float ratio = (float)(mv - LIPO_LUT[i+1].mv) / span_mv;
            return (uint8_t)(LIPO_LUT[i+1].soc + ratio * span_soc);
        }
    }
    return 50;
}

charging_state_t battery_mon_get_charging_state(uint8_t pct)
{
    if (s_cfg.charger_pin == GPIO_NUM_NC) {
        return CHG_UNKNOWN;
    }
    // Most charge ICs pull STAT pin LOW while charging
    int level = gpio_get_level(s_cfg.charger_pin);
    if (level == 0) {
        return CHG_CHARGING;
    } else {
        if (pct>100) return CHG_UNKNOWN;
        return (pct >= 95) ? CHG_FULL : CHG_DISCHARGING;
    }
}
