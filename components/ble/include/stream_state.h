#pragma once
#include "tracking.h"

enum { SUB_PHONE=1, SUB_NODE=2, SUB_COMBINED=4, SUB_CALIB=8, SUB_SYNC=16 };

typedef struct {
    uint8_t current, seen;
} client_subscriptions_t;

static inline void update_subscription(client_subscriptions_t *client, uint8_t mask, bool enabled)
{
    if (enabled) {
        client->current |= mask;
        client->seen |= mask;
    } else {
        client->current &= ~mask;
    }
}

typedef struct {
    unsigned clients, phone_attempts, phone_sent, phone_errors, mtu_errors, node_sent, node_rx;
    int last_error;
    bool phone_connected, main_connected, phone_notify, node_notify, sync;
    timed_sample_t forearm;
} ble_stream_stats_t;

