#pragma once

#include "imu_protocol.h"
#include <string.h>

// This state belongs to the NimBLE host task. Each connection starts with
// fresh deadlines, even when the controller reuses a connection handle.
typedef struct {
    int64_t connected_us;
    int64_t subscribed_us;
    int64_t last_exchange_us;
    int64_t last_node_us;
    int64_t request_us;
    uint8_t request_phase;
} peer_session_t;

static inline bool peer_name_matches(const uint8_t *name, size_t length, uint8_t peer_id)
{
    // The paired profiles use single-digit node IDs 1..3.
    const size_t prefix = sizeof(PHYSIO_NODE_NAME_PREFIX) - 1;
    return name && length == prefix + 1 &&
           memcmp(name, PHYSIO_NODE_NAME_PREFIX, prefix) == 0 &&
           name[prefix] == '0' + peer_id;
}

static inline const char *peer_timeout(const peer_session_t *session, int64_t now)
{
    if (!session->subscribed_us)
        return now - session->connected_us >= 8000000 ? "GATT setup timeout" : NULL;

    int64_t sync = session->last_exchange_us ? session->last_exchange_us : session->subscribed_us;
    int64_t node = session->last_node_us ? session->last_node_us : session->subscribed_us;
    if (now - sync >= 5000000) return "FE66 clock reply timeout";
    if (now - node >= 10000000) return "FE62 motion timeout";
    return NULL;
}

static inline bool peer_make_probe(peer_session_t *session, uint8_t peer_id, int64_t now,
                                   time_sync_packet_t *probe)
{
    if (!session->subscribed_us ||
        (session->request_us && now - session->request_us < 250000)) return false;

    // Prefer phases 3/4. An older Sensor can answer only phases 1/2.
    // Alternate only while awaiting a first reply, then use the working phase.
    if (!session->last_exchange_us) {
        bool try_legacy = now - session->subscribed_us >= 1000000 && session->request_phase == 3;
        session->request_phase = try_legacy ? 1 : 3;
    }
    session->request_us = now;
    *probe = (time_sync_packet_t){.magic = PROTOCOL_MAGIC_SYNC, .device_id = peer_id,
                                  .sync_phase = session->request_phase, .t1_local_us = now};
    return true;
}

static inline bool peer_matches_reply(const peer_session_t *session, const time_sync_packet_t *reply,
                                      uint8_t peer_id, int64_t now)
{
    return session->request_us > 0 && reply->magic == PROTOCOL_MAGIC_SYNC &&
           reply->device_id == peer_id && reply->sync_phase == session->request_phase + 1 &&
           reply->t1_local_us == (uint64_t)session->request_us &&
           now >= session->request_us && now - session->request_us < 250000 &&
           reply->t2_remote_us > 0 && reply->t3_remote_us <= INT64_MAX &&
           reply->t3_remote_us >= reply->t2_remote_us &&
           reply->t3_remote_us - reply->t2_remote_us <= (uint64_t)(now - session->request_us);
}
