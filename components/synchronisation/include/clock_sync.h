/**
 * @file clock_sync.h
 * @brief Microsecond Timestamp Synchronization Engine for Multi-Node IMU.
 */

#ifndef CLOCK_SYNC_H
#define CLOCK_SYNC_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_timer.h"
#include "imu_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int64_t clock_offset_us;     /**< Estimated offset: t_main = t_local + offset */
    uint32_t rtt_us;             /**< Last measured round trip time */
    uint32_t jitter_us;          /**< Sync uncertainty */
    bool is_synchronized;
} node_sync_state_t;

/**
 * @brief Initializes the clock synchronization subsystem.
 */
void clock_sync_init(void);

/**
 * @brief Gets current monotonic microsecond timestamp from local hardware timer.
 */
static inline int64_t clock_sync_get_local_us(void)
{
    return esp_timer_get_time();
}

/**
 * @brief Converts a local timestamp to the synchronized network time base.
 */
int64_t clock_sync_to_network_time(int64_t local_us);

/**
 * @brief (On Sensor Node) Initiates a time synchronization request packet.
 */
void clock_sync_create_request(time_sync_packet_t *pkt, uint8_t device_id);

/**
 * @brief (On Main) Handles incoming request and crafts response.
 */
void clock_sync_process_request_on_main(time_sync_packet_t *pkt);

/**
 * @brief (On Sensor Node) Completes sync exchange and updates offset filter.
 */
void clock_sync_process_response_on_node(const time_sync_packet_t *pkt);

/**
 * @brief Retrieves current synchronization state.
 */
void clock_sync_get_state(node_sync_state_t *out_state);

#ifdef __cplusplus
}
#endif

#endif /* CLOCK_SYNC_H */
