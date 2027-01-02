/**
 * @file main.c
 * @brief Application Entry Point for ESP32-C6 Multi-Node IMU Tracking System.
 *
 * Paired profiles share acquisition, transport and power tasks. The Main
 * advertises Physio_A and receives timestamped orientation from the Sensor.
 */

#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include <stdio.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>

#include "battery_mon.h"
#include "ble_network.h"
#include "bno080.h"
#include "clock_sync.h"
#include "device_config.h"
#include "election.h"
#include "esp_system.h"
#include "power_mgmt.h"
#include "rgb_led.h"
#include "tracking.h"
#include "stream_diagnostics.h"

static const char *TAG = "AppMain";

static sample_queue_t samples;
static portMUX_TYPE samples_lock = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t samples_ready;
static uint8_t s_device_id = CONFIG_IMU_DEVICE_ID;

static device_role_t s_active_role = ROLE_UNASSIGNED;

static EventGroupHandle_t shutdown_events;
enum { STOP_REQUEST = 1, TX_STOPPED = 2, IMU_STOPPED = 4 };

#if CONFIG_WEARABLE_POWER_SWITCH
/* Graceful shutdown callback invoked when power switch turns to LOW */
static void on_graceful_shutdown(void)
{
    ESP_LOGI(TAG, "Graceful shutdown hook triggered. Flushing peripherals...");
    rgb_led_set_mode(LED_MODE_OFF);
    xEventGroupSetBits(shutdown_events, STOP_REQUEST);
    xEventGroupWaitBits(shutdown_events, TX_STOPPED | IMU_STOPPED, pdFALSE, pdTRUE, portMAX_DELAY);
    ble_network_deinit();
}

#endif

static QueueHandle_t commands;
static QueueHandle_t calibration_events;
static int64_t last_sample_us;
static timed_sample_t latest_local;
static int64_t last_pair_us;
static atomic_int setup_result = ESP_ERR_NOT_FINISHED;
static atomic_uint pairs, unpaired;
static atomic_uint jitter_peak_us;
static atomic_uint acquired, dropped, invalid, errors, timeouts, sent;
static uint8_t battery_pct = 255; // unknown until a valid ADC reading
static void on_command_received(const control_command_t *cmd)
{
    if (commands && xQueueSend(commands, cmd, 0) != pdTRUE)
        ESP_LOGW(TAG, "Control queue full");
}

static void process_command(const control_command_t *cmd)
{
    if (cmd->command_code == CMD_CALIBRATE_START) {
        ESP_LOGI(TAG, "Starting BNO080 dynamic calibration...");
        if (bno080_start_calibration(true, true, true)!=ESP_OK) {
            ESP_LOGW(TAG,"IMU rejected calibration write");
            return;
        }

        calibration_status_t st = {.cmd_id = cmd->cmd_id,
                                   .device_id = s_device_id,
                                   .state = CALIB_STATE_IN_PROGRESS,
                                   .accel_status = 1,
                                   .gyro_status = 1,
                                   .mag_status = 1,
                                   .duration_ms = 0};
        if (!xQueueSend(calibration_events,&st,0)) ESP_LOGW(TAG,"Calibration status queue full");
    } else if (cmd->command_code == CMD_SAVE_DCD) {
        bno080_save_dcd();
    }
}

/* -------------------------------------------------------------------------- */
/* TASK 1: Interrupt-driven IMU Acquisition Task (Highest Priority)                    */
/* -------------------------------------------------------------------------- */
static void imu_acquisition_task(void *pvParameters)
{
    // Wait for setup to complete before attaching the interrupt handler.
    bno080_config_t cfg = {.i2c_addr = CONFIG_BNO080_I2C_ADDR,
                           .i2c_port = I2C_NUM_0,
                           .sda_pin = BNO080_DEFAULT_SDA_PIN,
                           .scl_pin = BNO080_DEFAULT_SCL_PIN,
                           .int_pin = BNO080_DEFAULT_INT_PIN,
                           .rst_pin = BNO080_DEFAULT_RST_PIN,
                           .i2c_freq_hz = BNO080_BUS_HZ,
                           .notification_task = xTaskGetCurrentTaskHandle()};
    ESP_LOGI(TAG, "Board V2 role=%s ID=%u IMU=%dHz SCL=%d SDA=%d INT=%d RST=%d bus=%luHz",
             s_active_role == ROLE_MAIN ? "MAIN" : "SENSOR", s_device_id, CONFIG_IMU_RATE_HZ,
             cfg.scl_pin, cfg.sda_pin, cfg.int_pin, cfg.rst_pin, (unsigned long)cfg.i2c_freq_hz);
    esp_err_t rc = bno080_init(&cfg);
    if (rc == ESP_OK) {
#if CONFIG_PHYSIO_COMPAT_ENABLE
        rc = bno080_enable_game_rotation_vector(1000000 / CONFIG_IMU_RATE_HZ);
#else
        rc = bno080_enable_rotation_vector(1000000 / CONFIG_IMU_RATE_HZ);
#endif
    }
    setup_result = rc;
    if (rc != ESP_OK) {
        ESP_LOGE(TAG, "IMU setup failed: %s", esp_err_to_name(rc));
        xEventGroupSetBits(shutdown_events, IMU_STOPPED);
        vTaskSuspend(NULL);
        return;
    }
    while (true) {
        if (xEventGroupGetBits(shutdown_events) & STOP_REQUEST) {
            if (bno080_sleep()!=ESP_OK) ESP_LOGW(TAG,"IMU sleep request failed");
            xEventGroupSetBits(shutdown_events, IMU_STOPPED);
            vTaskSuspend(NULL);
        }
        control_command_t cmd;
        if (xQueueReceive(commands, &cmd, 0))
            process_command(&cmd);
        timed_sample_t sample;
        rc = bno080_read_sample(&sample.raw, &sample.us, pdMS_TO_TICKS(1000 / CONFIG_IMU_RATE_HZ));
        if (rc == ESP_ERR_TIMEOUT) {
            timeouts++;
            continue;
        }
        if (rc == ESP_ERR_NOT_FOUND)
            continue;
        if (rc != ESP_OK) {
            errors++;
            vTaskDelay(1);
            continue;
        }
        if (!tracking_normalize(&sample.raw)) {
            invalid++;
            continue;
        }
        if (last_sample_us) {
            unsigned jitter = (unsigned)llabs(sample.us - last_sample_us - 1000000 / CONFIG_IMU_RATE_HZ);
            if (jitter > jitter_peak_us)
                jitter_peak_us = jitter;
        }
        last_sample_us = sample.us;
        taskENTER_CRITICAL(&samples_lock);
        acquired++;
        latest_local = sample;
        if (!sample_queue_push(&samples, sample))
            dropped++;
        taskEXIT_CRITICAL(&samples_lock);
        xSemaphoreGive(samples_ready);
    }
}

static void data_transmission_task(void *arg)
{
    timed_sample_t pending = {0};
#if CONFIG_PHYSIO_COMPAT_ENABLE
    timed_sample_t previous = {0};
#endif
    uint16_t frame_id = 0;
#if CONFIG_PHYSIO_COMPAT_ENABLE
    int64_t last_csv = 0;
#endif
    while (true) {
        if (xEventGroupGetBits(shutdown_events) & STOP_REQUEST) {
            xEventGroupSetBits(shutdown_events, TX_STOPPED);
            vTaskSuspend(NULL);
        }
        timed_sample_t sample;
        calibration_status_t status;
        if (xQueueReceive(calibration_events,&status,0)) ble_network_send_calibration_status(&status);
        taskENTER_CRITICAL(&samples_lock);
        bool available = sample_queue_pop(&samples, &sample);
        taskEXIT_CRITICAL(&samples_lock);
        if (!available) {
            xSemaphoreTake(samples_ready, pdMS_TO_TICKS(50));
            continue;
        }
        if (s_active_role == ROLE_SENSOR) {
            node_data_packet_t pkt = {.magic = PROTOCOL_MAGIC_NODE,
                                      .device_id = s_device_id,
                                      .battery_pct = battery_pct,
                                      .base_time_us = (uint32_t)sample.us,
                                      .sample_count = 1};
            pkt.samples[0] = sample.raw;
            if (ble_network_send_node_data(&pkt) == ESP_OK)
                sent++;
            continue;
        }
        // Allow a late BLE notification to supply the right interpolation endpoint.
        timed_sample_t upper = pending;
        pending = sample;
#if CONFIG_PHYSIO_COMPAT_ENABLE
        timed_sample_t delayed = previous;
        previous = upper;
        upper = delayed;
#endif
        if (!upper.us)
            continue;
        struct {
            combined_frame_header_t header;
            combined_sample_entry_t samples[2];
        } frame = {.header = {.magic = PROTOCOL_MAGIC_COMBINED,
                              .frame_id = frame_id++,
                              .sync_time_us = (uint32_t)upper.us,
                              .active_mask = 1 << s_device_id,
                              .frag_total = 1,
                              .sample_count = 1}};
        frame.samples[0] = (combined_sample_entry_t){s_device_id, upper.raw};
#if CONFIG_PHYSIO_COMPAT_ENABLE
        timed_sample_t forearm;
        bool paired = ble_network_pair(upper.us, &forearm);
        taskENTER_CRITICAL(&samples_lock);
        last_pair_us = paired ? upper.us : 0;
        taskEXIT_CRITICAL(&samples_lock);
        if (paired) {
            pairs++;
            frame.samples[1] = (combined_sample_entry_t){device_config.peer_id, forearm.raw};
            int64_t base = upper.us < forearm.us ? upper.us : forearm.us;
            frame.header.sync_time_us = (uint32_t)base;
            frame.samples[0].sample.time_offset_us = upper.us - base;
            frame.samples[1].sample.time_offset_us = forearm.us - base;
            frame.header.sample_count++;
            frame.header.active_mask |= 1 << device_config.peer_id;
        } else {
            unpaired++;
        }
        if (tracking_sample_fresh(esp_timer_get_time(), upper.us, 1000000 / CONFIG_IMU_RATE_HZ) &&
            upper.us - last_csv >= CONFIG_PHYSIO_STREAM_INTERVAL_MS * 1000 - 500) {
            last_csv = upper.us;
            if (ble_network_send_physio_frame(&upper.raw, paired ? &forearm.raw : NULL) == ESP_OK)
                sent++;
        }
#endif
        ble_network_send_combined_frame(
            (uint8_t *)&frame, sizeof(frame.header) + frame.header.sample_count * sizeof(frame.samples[0]));
    }
}

/* -------------------------------------------------------------------------- */
/* TASK 3: Battery & Telemetry Monitor Task (5-second summaries)                            */
/* -------------------------------------------------------------------------- */
static void diagnostic_task(void *arg)
{
    TickType_t tick = xTaskGetTickCount();
    unsigned prior_samples = 0, prior_sent = 0;
    while (true) {
        xTaskDelayUntil(&tick, pdMS_TO_TICKS(1000));
        if (xEventGroupGetBits(shutdown_events) & STOP_REQUEST) vTaskSuspend(NULL);
        taskENTER_CRITICAL(&samples_lock);
        timed_sample_t local = latest_local;
        int64_t paired_us = last_pair_us;
        unsigned count = acquired;
        taskEXIT_CRITICAL(&samples_lock);
        ble_stream_stats_t ble = ble_network_stream_stats();
        char line[384];
        bool is_main = s_active_role == ROLE_MAIN;
        format_stream_diagnostics(line, sizeof(line), is_main, s_device_id, local, esp_timer_get_time(),
                                  1000000 / CONFIG_IMU_RATE_HZ, ble, count, prior_samples, prior_sent,
                                  pairs, unpaired, paired_us);
        ESP_LOGI(TAG, "%s setup_rc=%d local_seq=%u", line, setup_result, local.raw.seq_num);
        prior_sent = is_main ? ble.phone_sent : ble.node_sent;
        prior_samples = count;
    }
}

#define SERIAL_IMU_STREAM_PERIOD_MS 50

/*
 * Publish the latest locally acquired orientation over the configured
 * USB Serial/JTAG console. The acquisition task remains the sole owner of
 * the BNO080 I2C bus; this task only snapshots its latest sample.
 *
 * Record format:
 *   IMU20,<sample_time_us>,<sequence>,<qx>,<qy>,<qz>,<qw>
 */
static void serial_imu_stream_task(void *arg)
{
    (void)arg;
    TickType_t wake_tick = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(SERIAL_IMU_STREAM_PERIOD_MS);

    while (true) {
        vTaskDelayUntil(&wake_tick, period_ticks);

        timed_sample_t sample;
        taskENTER_CRITICAL(&samples_lock);
        sample = latest_local;
        taskEXIT_CRITICAL(&samples_lock);

        int64_t now_us = esp_timer_get_time();
        if (!tracking_sample_fresh(now_us, sample.us, 1000000 / CONFIG_IMU_RATE_HZ)) {
            continue;
        }

        printf("IMU20,%lld,%u,%.5f,%.5f,%.5f,%.5f\r\n",
               (long long)sample.us,
               (unsigned)sample.raw.seq_num,
               sample.raw.quat_x / 16384.0,
               sample.raw.quat_y / 16384.0,
               sample.raw.quat_z / 16384.0,
               sample.raw.quat_w / 16384.0);
        fflush(stdout);
    }
}

static void telemetry_task(void *pvParameters)
{
    ESP_LOGI(TAG, "Telemetry & Battery Monitor Task started.");
    unsigned previous = 0;
    int64_t previous_us = esp_timer_get_time();
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        int64_t now = esp_timer_get_time();
        unsigned total = acquired;
        double hz = (total - previous) * 1000000.0 / (now - previous_us);
        previous = total;
        previous_us = now;
        ESP_LOGI(TAG, "Acquired %.2f Hz", hz);

        if (xEventGroupGetBits(shutdown_events) & STOP_REQUEST)
            vTaskSuspend(NULL);
        ble_network_log_stats();
        uint16_t bat_mv = battery_mon_get_voltage_mv();
        uint8_t bat_pct = battery_pct = bat_mv ? battery_mon_percentage(bat_mv) : 255;
        charging_state_t chg = battery_mon_get_charging_state(bat_pct);

        // Update LED pattern based on priority: Charging has highest priority
        if (chg == CHG_CHARGING) {
            rgb_led_set_mode(LED_MODE_CHARGING);
        } else if (ble_network_is_connected()) {
            rgb_led_set_mode(LED_MODE_CONNECTED);
        } else {
            rgb_led_set_mode(LED_MODE_SEARCHING);
        }

        ESP_LOGI(TAG, "peak interval jitter=%uus", jitter_peak_us);
        ESP_LOGI(TAG, "reports=%u valid_queued=%u sent=%u drops=%u invalid=%u i2c/parser=%u timeouts=%u", acquired + invalid, acquired, sent,
                 dropped, invalid, errors, timeouts);
        ESP_LOGI(TAG, "Telemetry: Bat=%d mV (%d%%), Chg=%d, Conns=%d", bat_mv, bat_pct, chg,
                 ble_network_get_active_connections_count());
    }
}

/* -------------------------------------------------------------------------- */
/* APPLICATION MAIN                                                           */
/* -------------------------------------------------------------------------- */
void app_main(void)
{
    ESP_LOGI(TAG, "==================================================");
    ESP_LOGI(TAG, "  ESP32-C6 Multi-Node IMU Tracking System v1.0.0  ");
    ESP_LOGI(TAG, "==================================================");

    // 1. Initialize NVS
    ESP_LOGI(TAG, "Reset reason %d", esp_reset_reason());
    // XIAO ESP32-C6 RF switch: active-low enable, LOW selects the ceramic antenna.
    const gpio_num_t rf_enable = GPIO_NUM_3;
    const gpio_num_t antenna_select = GPIO_NUM_14;
    ESP_ERROR_CHECK(gpio_set_level(rf_enable, 0));
    ESP_ERROR_CHECK(gpio_set_level(antenna_select, 0));
    const gpio_config_t rf_pins = {
        .pin_bit_mask = (1ULL << rf_enable) | (1ULL << antenna_select),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&rf_pins));
    ESP_LOGI(TAG, "XIAO onboard antenna selected, BLE default TX %d dBm",
             CONFIG_BT_LE_DFT_TX_POWER_LEVEL_DBM_EFF);

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // 2. Initialize RGB LED
    led_config_t led_cfg = {
#ifdef CONFIG_LED_COMMON_ANODE
        .common_anode = true
#else
        .common_anode = false
#endif
    };
    ESP_ERROR_CHECK(rgb_led_init(&led_cfg));
    rgb_led_set_mode(LED_MODE_SEARCHING); // Start with searching animation

    // 3. Initialize Power Management (GPIO0 switch)
    shutdown_events = xEventGroupCreate();
    ESP_ERROR_CHECK(shutdown_events ? ESP_OK : ESP_ERR_NO_MEM);

    // 4. Initialize Battery Monitoring
    battery_config_t bat_cfg = {.charger_pin = GPIO_NUM_NC,
                                .divider_ratio = 2.0f};
    if (battery_mon_init(&bat_cfg) != ESP_OK)
        ESP_LOGW(TAG, "Battery monitor unavailable");

    // 5. Initialize Clock Synchronization
    clock_sync_init();

    // 6. Create bounded FreeRTOS queue for IMU samples
    samples_ready = xSemaphoreCreateBinary();

    commands = xQueueCreate(4, sizeof(control_command_t));
    calibration_events=xQueueCreate(4,sizeof(calibration_status_t));
    ESP_ERROR_CHECK(commands && calibration_events && samples_ready ? ESP_OK : ESP_ERR_NO_MEM);
#if CONFIG_PHYSIO_COMPAT_ENABLE
    s_device_id = device_config.device_id;
    s_active_role = device_config.role;
#else
    election_init(s_device_id, CONFIG_IMU_ELECTION_PRIORITY);
    election_start_campaign();
    s_active_role = election_evaluate_winner();
#endif
    // 8. Initialize BLE Network Layer
    ble_network_config_t ble_cfg = {
        .device_id = s_device_id, .initial_role = s_active_role, .cmd_cb = on_command_received};
    // Keep per-notification INFO traffic off the USB console at 50 Hz.
    esp_log_level_set("NimBLE", ESP_LOG_WARN);
    ESP_ERROR_CHECK(ble_network_init(&ble_cfg));

    // 9. Initialize BNO080 Sensor
    ESP_ERROR_CHECK(xTaskCreate(imu_acquisition_task, "imu_acq", 4096, NULL, 10, NULL) == pdPASS
                        ? ESP_OK
                        : ESP_ERR_NO_MEM);
    // 10. Start Worker Tasks
    ESP_ERROR_CHECK(xTaskCreate(data_transmission_task, "data_tx_task", 4096, NULL, 6, NULL) == pdPASS
                        ? ESP_OK
                        : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(
        xTaskCreate(telemetry_task, "telem_task", 4096, NULL, 3, NULL) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    ESP_ERROR_CHECK(xTaskCreate(diagnostic_task, "imu_diag", 4096, NULL, 2, NULL) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreate(serial_imu_stream_task, "imu_serial", 3072, NULL, 1, NULL) == pdPASS
                        ? ESP_OK
                        : ESP_ERR_NO_MEM);
#if CONFIG_WEARABLE_POWER_SWITCH
    ESP_ERROR_CHECK(power_mgmt_init(on_graceful_shutdown));
#endif
    ESP_LOGI(TAG, "Firmware ready. Device %u, role %s",s_device_id,s_active_role==ROLE_MAIN ? "MAIN" : "SENSOR");
}
