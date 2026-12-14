/**
 * @file ble_network.h
 * @brief NimBLE Bluetooth Low Energy Multi-Connection Engine for ESP32-C6.
 */

#ifndef BLE_NETWORK_H
#define BLE_NETWORK_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "tracking.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*on_command_received_cb_t)(const control_command_t *cmd);

typedef struct {
    uint8_t device_id;
    device_role_t initial_role;
    on_command_received_cb_t cmd_cb;
} ble_network_config_t;

/**
 * @brief Initializes NimBLE stack and GATT service/client based on role.
 */
esp_err_t ble_network_init(const ble_network_config_t *config);

void ble_network_deinit(void);

/**
 * @brief (Main) Sends combined frame notification to Python desktop.
 */
esp_err_t ble_network_send_combined_frame(const uint8_t *frame_bytes, size_t len);

/**
 * @brief (Sensor Node) Sends batched IMU samples to Main.
 */
esp_err_t ble_network_send_node_data(const node_data_packet_t *pkt);

/**
 * @brief (Main/Node) Sends calibration status notification.
 */
esp_err_t ble_network_send_calibration_status(const calibration_status_t *status);

#include "stream_state.h"

ble_stream_stats_t ble_network_stream_stats(void);
// A NULL forearm is encoded as the Android parser's missing-orientation sentinel.
void ble_network_log_stats(void);
bool ble_network_pair(int64_t upper_us, timed_sample_t *forearm);
esp_err_t ble_network_send_physio_frame(const imu_sample_raw_t *upper_sample, const imu_sample_raw_t *forearm);

/**
 * @brief Checks if device is currently connected over BLE.
 */
bool ble_network_is_connected(void);

/**
 * @brief Returns number of active BLE connections on Main.
 */
uint8_t ble_network_get_active_connections_count(void);

#ifdef __cplusplus
}
#endif

#endif /* BLE_NETWORK_H */
