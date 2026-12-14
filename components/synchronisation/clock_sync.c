/**
 * @file clock_sync.c
 * @brief Microsecond Clock Synchronization Implementation.
 */

#include "clock_sync.h"
#include <string.h>
#include "esp_log.h"

static const char *TAG = "ClockSync";
static node_sync_state_t s_sync_state = {0};

void clock_sync_init(void)
{
    memset(&s_sync_state, 0, sizeof(s_sync_state));
    ESP_LOGI(TAG, "Clock synchronization initialized.");
}

int64_t clock_sync_to_network_time(int64_t local_us)
{
    return local_us + s_sync_state.clock_offset_us;
}

void clock_sync_create_request(time_sync_packet_t *pkt, uint8_t device_id)
{
    pkt->magic = PROTOCOL_MAGIC_SYNC;
    pkt->sync_phase = 1; // REQ
    pkt->device_id = device_id;
    pkt->t1_local_us = esp_timer_get_time();
    pkt->t2_remote_us = 0;
    pkt->t3_remote_us = 0;
    pkt->t4_local_us = 0;
}

void clock_sync_process_request_on_main(time_sync_packet_t *pkt)
{
    int64_t t2 = esp_timer_get_time();
    pkt->t2_remote_us = t2;
    pkt->sync_phase = 2; // RESP
    pkt->t3_remote_us = esp_timer_get_time(); // Departure timestamp
}

void clock_sync_process_response_on_node(const time_sync_packet_t *pkt)
{
    int64_t t4 = esp_timer_get_time();
    int64_t t1 = pkt->t1_local_us;
    int64_t t2 = pkt->t2_remote_us;
    int64_t t3 = pkt->t3_remote_us;

    // RTT = (T4 - T1) - (T3 - T2)
    int64_t rtt = (t4 - t1) - (t3 - t2);
    if (rtt < 0) rtt = 0;

    // Offset = ((T2 - T1) + (T3 - T4)) / 2
    int64_t offset = ((t2 - t1) + (t3 - t4)) / 2;

    if (!s_sync_state.is_synchronized) {
        // Initial convergence
        s_sync_state.clock_offset_us = offset;
        s_sync_state.is_synchronized = true;
    } else {
        // Exponential Moving Average filter to track drift without step jumps
        s_sync_state.clock_offset_us = (s_sync_state.clock_offset_us * 7 + offset) / 8;
    }

    s_sync_state.rtt_us = (uint32_t)rtt;
    s_sync_state.jitter_us = (uint32_t)(rtt / 2);

    ESP_LOGD(TAG, "Sync update: Offset: %lld us, RTT: %lu us",
             s_sync_state.clock_offset_us, (unsigned long)s_sync_state.rtt_us);
}

void clock_sync_get_state(node_sync_state_t *out_state)
{
    *out_state = s_sync_state;
}
