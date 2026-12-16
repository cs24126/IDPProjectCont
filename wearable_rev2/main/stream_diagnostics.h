#pragma once
#include "stream_state.h"
#include <stdio.h>

static inline bool describe_sample(char *dst, size_t size, timed_sample_t sample, int64_t now, int period_us)
{
    if (!tracking_sample_fresh(now, sample.us, period_us)) {
        snprintf(dst, size, "unavailable");
        return false;
    }
    snprintf(dst, size, "%.3f,%.3f,%.3f,%.3f", sample.raw.quat_x / 16384.,
             sample.raw.quat_y / 16384., sample.raw.quat_z / 16384., sample.raw.quat_w / 16384.);
    return true;
}

static inline void format_stream_diagnostics(char *dst, size_t size, bool is_main, unsigned device_id,
                                             timed_sample_t local, int64_t now, int period_us,
                                             ble_stream_stats_t ble, unsigned count, unsigned previous_samples,
                                             unsigned prior_sent, unsigned pairs, unsigned unpaired, int64_t paired_us)
{
    char local_text[48], peer_text[48];
    bool valid = describe_sample(local_text, sizeof(local_text), local, now, period_us);
    if (is_main) {
        bool fresh = describe_sample(peer_text, sizeof(peer_text), ble.forearm, now, period_us);
        bool paired = fresh && tracking_sample_fresh(now, paired_us, period_us);
        snprintf(dst, size, "[IMU 1Hz] ROLE=MAIN ID=%u UPPER_XYZW=%s FOREARM_XYZW=%s FOREARM_VALID=%d "
                 "SYNC=%d PAIR_FRESH=%d GATT_CLIENTS=%u PHONE_CONNECTED=%d PHONE_NOTIFY=%d SENT=%d attempts=%u ok=%u errors=%u "
                 "mtu_errors=%u last_rc=%d node_rx=%u paired=%u unpaired=%u",
                 device_id, local_text, peer_text, fresh, ble.sync, paired, ble.clients, ble.phone_connected, ble.phone_notify,
                 prior_sent != ble.phone_sent, ble.phone_attempts, ble.phone_sent, ble.phone_errors,
                 ble.mtu_errors, ble.last_error, ble.node_rx, pairs, unpaired);
    } else {
        snprintf(dst, size, "[IMU 1Hz] ROLE=SENSOR ID=%u LOCAL_XYZW=%s VALID=%d PRODUCING=%d "
                 "GATT_CLIENTS=%u MAIN_CONNECTED=%d NODE_NOTIFY=%d SENT=%d node_tx=%u", device_id, local_text,
                 valid, count != previous_samples, ble.clients, ble.main_connected, ble.node_notify,
                 prior_sent != ble.node_sent, ble.node_sent);
    }
}
