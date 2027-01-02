/**
 * @file ble_network.c
 * @brief NimBLE Multi-Link Engine for ESP32-C6.
 */

#include "ble_network.h"
#include "peer_session.h"
#include <string.h>
#include <stdatomic.h>
#include "tracking.h"
#include "device_config.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_hs_adv.h"
#include "host/util/util.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_uuid.h"
#include "os/os_mbuf.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "clock_sync.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "BLE_Network";

#define MAX_CONNS 4
// Only Main initiates a connection and subscribes to a forearm.
#define PAIRED_MAIN (CONFIG_PHYSIO_COMPAT_ENABLE && CONFIG_IMU_DEVICE_ID == MAIN_DEVICE_ID)

static atomic_bool s_shutting_down;
static bool s_ble_initialized = false;

static ble_stream_stats_t stream_stats;
static atomic_uint notify_failures;
static ble_network_config_t s_cfg;
static uint16_t s_conn_handles[MAX_CONNS];
static client_subscriptions_t subscriptions[MAX_CONNS];
static portMUX_TYPE clients_lock=portMUX_INITIALIZER_UNLOCKED;
static uint8_t  s_active_conns = 0;
static bool     s_is_connected = false;

// Characteristic value handles on Main
static uint16_t s_combined_val_handle = 0;
static uint16_t s_node_stream_val_handle = 0;
static uint16_t s_ctrl_cmd_val_handle = 0;
static uint16_t s_dev_status_val_handle = 0;
static uint16_t s_calib_status_val_handle = 0;
static uint16_t s_time_sync_val_handle = 0;

#if CONFIG_PHYSIO_COMPAT_ENABLE
static uint16_t s_physio_val_handle = 0;
static struct ble_npl_callout maintenance;
static void maintain_links(struct ble_npl_event *event);
#endif

#if PAIRED_MAIN
static uint16_t s_forearm_conn = BLE_HS_CONN_HANDLE_NONE;
static peer_session_t peer;
static bool peer_closing;
static uint16_t s_forearm_svc_start = 0;
static uint16_t s_forearm_svc_end = 0;
static uint16_t s_forearm_node_val_handle = 0;
static sample_history_t history;
static clock_model_t model;
static offset_bounds_t bounds;
static bool fit_valid;
static double clock_error;
static int64_t last_mapped;
static uint16_t sync_handle, node_cccd, sync_cccd;
static uint16_t node_end;
static int64_t last_rtt;
static unsigned packet_count, rx_count, invalid_peer;
static atomic_uint stale_count, sync_rejected;


static bool s_forearm_valid = false;
static portMUX_TYPE s_forearm_mux = portMUX_INITIALIZER_UNLOCKED;
#endif

// UUID definitions (128-bit)
static const ble_uuid128_t s_svc_uuid =
    BLE_UUID128_INIT(0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0x60, 0xfe, 0x00, 0x00);
static const ble_uuid128_t s_char_combined_uuid =
    BLE_UUID128_INIT(0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0x61, 0xfe, 0x00, 0x00);
static const ble_uuid128_t s_char_node_stream_uuid =
    BLE_UUID128_INIT(0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0x62, 0xfe, 0x00, 0x00);
static const ble_uuid128_t s_char_ctrl_cmd_uuid =
    BLE_UUID128_INIT(0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0x63, 0xfe, 0x00, 0x00);
static const ble_uuid128_t s_char_dev_status_uuid =
    BLE_UUID128_INIT(0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0x64, 0xfe, 0x00, 0x00);
static const ble_uuid128_t s_char_calib_status_uuid =
    BLE_UUID128_INIT(0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0x65, 0xfe, 0x00, 0x00);
static const ble_uuid128_t s_char_time_sync_uuid =
    BLE_UUID128_INIT(0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00, 0x66, 0xfe, 0x00, 0x00);

static void start_advertising(void);

#if CONFIG_PHYSIO_COMPAT_ENABLE
// Kinetism Flutter app compatibility service and characteristic.
static const ble_uuid128_t s_physio_svc_uuid =
    BLE_UUID128_INIT(0x4b, 0x91, 0x31, 0xc3, 0xc9, 0xc5, 0xcc, 0x8f,
                     0x9e, 0x45, 0xb5, 0x1f, 0x01, 0xc2, 0xaf, 0x4f);
static const ble_uuid128_t s_physio_chr_uuid =
    BLE_UUID128_INIT(0xa8, 0x26, 0x1b, 0x36, 0x07, 0xea, 0xf5, 0xb7,
                     0x88, 0x46, 0xe1, 0x36, 0x3e, 0x48, 0xb5, 0xbe);
#endif

#if PAIRED_MAIN
static void start_forearm_scan(void);
static int central_event_cb(struct ble_gap_event *event, void *arg);
#endif



static int gatt_svr_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                              struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (attr_handle == s_ctrl_cmd_val_handle && ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        if (OS_MBUF_PKTLEN(ctxt->om) == sizeof(control_command_t)) {
            control_command_t cmd;
            if (ble_hs_mbuf_to_flat(ctxt->om,&cmd,sizeof(cmd),NULL) ||
                cmd.magic!=PROTOCOL_MAGIC_CMD || cmd.param_len>sizeof(cmd.params))
                return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            if (cmd.target_dev_id!=s_cfg.device_id && cmd.target_dev_id!=255) return 0;
            ESP_LOGI(TAG, "GATT Server received command: 0x%02X", cmd.command_code);
            if (s_cfg.cmd_cb) {
                s_cfg.cmd_cb(&cmd);
            }
        }
        return 0;
    }

    if (attr_handle == s_node_stream_val_handle && ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        // Node data incoming from a connected Sensor Node
        return 0;
    }

    if (attr_handle == s_time_sync_val_handle && ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        time_sync_packet_t sync_pkt;
        if (OS_MBUF_PKTLEN(ctxt->om)!=sizeof(sync_pkt) ||
            ble_hs_mbuf_to_flat(ctxt->om,&sync_pkt,sizeof(sync_pkt),NULL) ||
            sync_pkt.magic!=PROTOCOL_MAGIC_SYNC) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        if (sync_pkt.sync_phase==3 && s_cfg.initial_role==ROLE_SENSOR && sync_pkt.device_id==s_cfg.device_id) {
            sync_pkt.t2_remote_us=esp_timer_get_time();
            sync_pkt.sync_phase=4;
            sync_pkt.t3_remote_us=esp_timer_get_time();
            struct os_mbuf *reply=ble_hs_mbuf_from_flat(&sync_pkt,sizeof(sync_pkt));
            return reply && !ble_gatts_notify_custom(conn_handle,s_time_sync_val_handle,reply) ? 0 : BLE_ATT_ERR_UNLIKELY;
        }
        if (sync_pkt.sync_phase == 1) { // REQ
            clock_sync_process_request_on_main(&sync_pkt);
            // Respond with updated sync packet
            struct os_mbuf *om = ble_hs_mbuf_from_flat(&sync_pkt, sizeof(time_sync_packet_t));
            if (!om || ble_gatts_notify_custom(conn_handle,s_time_sync_val_handle,om)) return BLE_ATT_ERR_UNLIKELY;
        }
        return 0;
    }

    return 0;
}

static const struct ble_gatt_svc_def s_gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &s_char_combined_uuid.u,
                .access_cb = gatt_svr_access_cb,
                .val_handle = &s_combined_val_handle,
                .flags = BLE_GATT_CHR_F_NOTIFY,
            },
            {
                .uuid = &s_char_node_stream_uuid.u,
                .access_cb = gatt_svr_access_cb,
                .val_handle = &s_node_stream_val_handle,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_NOTIFY,
            },
            {
                .uuid = &s_char_ctrl_cmd_uuid.u,
                .access_cb = gatt_svr_access_cb,
                .val_handle = &s_ctrl_cmd_val_handle,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid = &s_char_dev_status_uuid.u,
                .access_cb = gatt_svr_access_cb,
                .val_handle = &s_dev_status_val_handle,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
            },
            {
                .uuid = &s_char_calib_status_uuid.u,
                .access_cb = gatt_svr_access_cb,
                .val_handle = &s_calib_status_val_handle,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
            },
            {
                .uuid = &s_char_time_sync_uuid.u,
                .access_cb = gatt_svr_access_cb,
                .val_handle = &s_time_sync_val_handle,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_NOTIFY,
            },
            {0}
        },
    },
#if CONFIG_PHYSIO_COMPAT_ENABLE
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_physio_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &s_physio_chr_uuid.u,
                .access_cb = gatt_svr_access_cb,
                .val_handle = &s_physio_val_handle,
                .flags = BLE_GATT_CHR_F_NOTIFY,
            },
            {0}
        },
    },
#endif
    {0}
};

static unsigned peripheral_capacity(void)
{
#if CONFIG_PHYSIO_COMPAT_ENABLE
    return device_config.serves_phone ? MAX_CONNS-1 : 1;
#else
    return MAX_CONNS;
#endif
}

static int gap_event_cb(struct ble_gap_event *event, void *arg)
{
    switch (event->type) {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                if (s_active_conns < MAX_CONNS) {
                    taskENTER_CRITICAL(&clients_lock);
                    subscriptions[s_active_conns] = (client_subscriptions_t){0};
                    s_conn_handles[s_active_conns++] = event->connect.conn_handle;
                    s_is_connected = true;
                    taskEXIT_CRITICAL(&clients_lock);
                    ESP_LOGI(TAG, "Peer connected! Conn handle: %d (Active total: %d/%d)",
                             event->connect.conn_handle, s_active_conns, MAX_CONNS);
                }
                // If more connection slots remain on Main, keep advertising
                if (s_cfg.initial_role == ROLE_MAIN && s_active_conns < peripheral_capacity()) {
                    start_advertising();
                }
            } else {
                ESP_LOGE(TAG, "Connection failed: status=%d", event->connect.status);
#if CONFIG_PHYSIO_COMPAT_ENABLE
                if (!s_shutting_down) {
                    start_advertising();
                }
#else
                if (s_cfg.initial_role == ROLE_MAIN) {
                    start_advertising();
                }
#endif
            }
            break;

        case BLE_GAP_EVENT_DISCONNECT:
            ESP_LOGW(TAG, "Peer disconnected: handle=%d, reason=%d",
                     event->disconnect.conn.conn_handle, event->disconnect.reason);
            // Remove connection handle
            for (uint8_t i = 0; i < s_active_conns; i++) {
                if (s_conn_handles[i] == event->disconnect.conn.conn_handle) {
                    taskENTER_CRITICAL(&clients_lock);
                    subscriptions[i]=subscriptions[s_active_conns-1];
                    s_conn_handles[i] = s_conn_handles[s_active_conns - 1];
                    s_active_conns--;
                    taskEXIT_CRITICAL(&clients_lock);
                    break;
                }
            }
            if (s_active_conns == 0) {
                s_is_connected = false;
            }
#if CONFIG_PHYSIO_COMPAT_ENABLE
            if (!s_shutting_down && s_active_conns < peripheral_capacity()) {
                start_advertising();
            }
#else
            if (s_cfg.initial_role == ROLE_MAIN && !s_shutting_down) {
                start_advertising();
            }
#endif
            break;

        case BLE_GAP_EVENT_SUBSCRIBE: {
            uint16_t h=event->subscribe.attr_handle;
            uint8_t mask=h==s_combined_val_handle ? SUB_COMBINED :
                         h==s_node_stream_val_handle ? SUB_NODE : h==s_calib_status_val_handle ? SUB_CALIB : 0;
#if CONFIG_PHYSIO_COMPAT_ENABLE
            if (h==s_physio_val_handle) mask=SUB_PHONE;
            if (h==s_time_sync_val_handle) mask=SUB_SYNC;
#endif
            taskENTER_CRITICAL(&clients_lock);
            for (unsigned i=0;i<s_active_conns;i++) {
                if (s_conn_handles[i]!=event->subscribe.conn_handle) continue;
                update_subscription(&subscriptions[i], mask, event->subscribe.cur_notify);
            }
            taskEXIT_CRITICAL(&clients_lock);
            ESP_LOGI(TAG, "CCCD conn=%u value_handle=%u mask=%u notify=%u", event->subscribe.conn_handle, h, mask, event->subscribe.cur_notify);
            break;
        }
        case BLE_GAP_EVENT_MTU:
            ESP_LOGI(TAG, "MTU updated on conn %d: %d bytes",
                     event->mtu.conn_handle, event->mtu.value);
            break;

        default:
            break;
    }
    return 0;
}

static void start_advertising(void)
{
    if (s_shutting_down || ble_gap_adv_active()) return;

    struct ble_gap_adv_params adv_params;
    struct ble_hs_adv_fields fields;
    memset(&adv_params, 0, sizeof(adv_params));
    memset(&fields, 0, sizeof(fields));

    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    char name[32];
#if CONFIG_PHYSIO_COMPAT_ENABLE
    if (s_cfg.initial_role == ROLE_MAIN) {
        snprintf(name, sizeof(name), "%s", PHYSIO_BLE_DEVICE_NAME);
    } else {
        snprintf(name, sizeof(name), "%s%d", PHYSIO_NODE_NAME_PREFIX, s_cfg.device_id);
    }
#else
    snprintf(name, sizeof(name), "ESP32C6_MAIN_%d", s_cfg.device_id);
#endif
    fields.name = (uint8_t *)name;
    fields.name_len = strlen(name);
    fields.name_is_complete = 1;

    // Advertise custom service UUID. This keeps the Python desktop app working.
    fields.uuids128 = (ble_uuid128_t *)&s_svc_uuid;
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to set advertising fields: %d", rc);
        return;
    }

#if CONFIG_PHYSIO_COMPAT_ENABLE
    if (s_cfg.initial_role == ROLE_MAIN) {
        // The Kinetism app connects by name, but other clients may filter by
        // service UUID. Put that UUID in the scan response so both fit in the
        // legacy 31-byte advertisement.
        struct ble_hs_adv_fields rsp;
        memset(&rsp, 0, sizeof(rsp));
        rsp.uuids128 = (ble_uuid128_t *)&s_physio_svc_uuid;
        rsp.num_uuids128 = 1;
        rsp.uuids128_is_complete = 1;
        rc = ble_gap_adv_rsp_set_fields(&rsp);
        if (rc != 0) {
            ESP_LOGW(TAG, "Failed to set scan response fields: %d", rc);
        }
    }
#endif

    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    adv_params.itvl_min = BLE_GAP_ADV_FAST_INTERVAL1_MIN;
    adv_params.itvl_max = BLE_GAP_ADV_FAST_INTERVAL1_MAX;

    rc = ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER, &adv_params, gap_event_cb, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGE(TAG, "Failed to start advertising: %d", rc);
        return;
    }
    ESP_LOGI(TAG, "BLE Connectable Advertising active: %s", name);
}

static void on_sync(void)
{
    ESP_LOGI(TAG, "NimBLE host synchronized.");
#if CONFIG_PHYSIO_COMPAT_ENABLE
    ble_npl_callout_reset(&maintenance,ble_npl_time_ms_to_ticks32(1000));
    // Both roles advertise: the Main is discovered by the phone/Python app,
    // and the forearm sensor is discovered by the Main's GATT client.
    start_advertising();
#if PAIRED_MAIN
    start_forearm_scan();
#endif
#else
    if (s_cfg.initial_role == ROLE_MAIN) {
        start_advertising();
    }
#endif
}

#if PAIRED_MAIN
static void reset_forearm(void)
{
    peer = (peer_session_t){0};
    s_forearm_svc_start = s_forearm_svc_end = 0;
    s_forearm_node_val_handle = node_end = 0;
    sync_handle = node_cccd = sync_cccd = 0;
    taskENTER_CRITICAL(&s_forearm_mux);
    s_forearm_valid = false;
    history=(sample_history_t){0};
    model=(clock_model_t){0};
    bounds=(offset_bounds_t){0};
    fit_valid=false;
    last_mapped=0;
    clock_error=0;
    last_rtt=0;
    taskEXIT_CRITICAL(&s_forearm_mux);
}

static bool current_forearm(uint16_t conn)
{
    return !s_shutting_down && !peer_closing && conn == s_forearm_conn;
}

static void close_forearm(void)
{
    // Termination is asynchronous. Ignore in-flight discovery callbacks and
    // wait for disconnect before starting another connection to this Sensor.
    int rc = ble_gap_terminate(s_forearm_conn, BLE_ERR_REM_USER_CONN_TERM);
    if (rc == BLE_HS_ENOTCONN) {
        s_forearm_conn = BLE_HS_CONN_HANDLE_NONE;
        peer_closing = false;
    } else if (rc && rc != BLE_HS_EALREADY) {
        ESP_LOGW(TAG, "Forearm disconnect failed: %d, will retry", rc);
    }
}

static void forearm_link_failed(const char *reason)
{
    ESP_LOGW(TAG, "Forearm link failed: %s", reason);
    peer_closing = true;
    reset_forearm();
    close_forearm();
}

static int subscribed(uint16_t conn, const struct ble_gatt_error *err, struct ble_gatt_attr *attr, void *arg)
{
    if (!current_forearm(conn))
        return 0;
    uint8_t enable[] = {1, 0};
    if (err->status) {
        ESP_LOGW(TAG, "FE%s subscription failed: %d", arg ? "66" : "62", err->status);
        forearm_link_failed("CCCD write");
    } else if (arg) {
        peer.subscribed_us = esp_timer_get_time();
        ESP_LOGI(TAG, "Forearm notifications enabled: FE62 and FE66");
        ble_npl_callout_reset(&maintenance, ble_npl_time_ms_to_ticks32(1));
    } else if (ble_gattc_write_flat(conn, sync_cccd, enable, 2, subscribed, (void *)1))
        forearm_link_failed("sync subscription");
    return 0;
}

static int descriptor(uint16_t conn, const struct ble_gatt_error *err, uint16_t chr,
                      const struct ble_gatt_dsc *dsc, void *arg)
{
    if (!current_forearm(conn))
        return 0;
    if (!err->status && ble_uuid_u16(&dsc->uuid.u) == 0x2902) {
        if (chr == s_forearm_node_val_handle)
            node_cccd = dsc->handle;
        if (chr == sync_handle)
            sync_cccd = dsc->handle;
    } else if (err->status == BLE_HS_EDONE) {
        if (!arg) {
            if (ble_gattc_disc_all_dscs(conn, sync_handle, s_forearm_svc_end, descriptor, (void *)1))
                forearm_link_failed("sync descriptor discovery");
            return 0;
        }
        uint8_t enable[] = {1, 0};
        if (!node_cccd || !sync_cccd || ble_gattc_write_flat(conn, node_cccd, enable, 2, subscribed, NULL))
            forearm_link_failed("stream subscription");
    } else if (err->status)
        forearm_link_failed("descriptor discovery");
    return 0;
}

static int on_forearm_chr(uint16_t conn_handle, const struct ble_gatt_error *error,
                          const struct ble_gatt_chr *chr, void *arg)
{
    (void)arg;
    if (!current_forearm(conn_handle)) return 0;

    if (error->status == 0 && chr != NULL) {
        if (s_forearm_node_val_handle && !node_end)
            node_end = chr->def_handle - 1;
        if (!ble_uuid_cmp(&chr->uuid.u, &s_char_time_sync_uuid.u))
            sync_handle = chr->val_handle;
        if (ble_uuid_cmp(&chr->uuid.u, &s_char_node_stream_uuid.u) == 0) {
            s_forearm_node_val_handle = chr->val_handle;
        }
        return 0;
    }

    if (error->status == BLE_HS_EDONE) {
        if (s_forearm_node_val_handle == 0) {
            forearm_link_failed("node-stream characteristic not found");
            return 0;
        }

        if (!sync_handle ||
            ble_gattc_disc_all_dscs(conn_handle, s_forearm_node_val_handle,
                                    node_end ? node_end : s_forearm_svc_end, descriptor, NULL))
            forearm_link_failed("stream descriptor discovery");
    } else if (error->status)
        forearm_link_failed("characteristic discovery");
    return 0;
}

static int on_forearm_svc(uint16_t conn_handle,
                          const struct ble_gatt_error *error,
                          const struct ble_gatt_svc *service,
                          void *arg)
{
    (void)arg;
    if (!current_forearm(conn_handle)) return 0;

    if (error->status == 0 && service != NULL) {
        if (ble_uuid_cmp(&service->uuid.u, &s_svc_uuid.u) == 0) {
            s_forearm_svc_start = service->start_handle;
            s_forearm_svc_end = service->end_handle;
        }
        return 0;
    }

    if (error->status == BLE_HS_EDONE) {
        if (s_forearm_svc_start == 0) {
            forearm_link_failed("IMU service not found");
            return 0;
        }

        int rc = ble_gattc_disc_all_chrs(conn_handle, s_forearm_svc_start,
                                         s_forearm_svc_end, on_forearm_chr, NULL);
        if (rc != 0) {
            forearm_link_failed("characteristic discovery failed");
        }
    }
    else if (error->status) {
        forearm_link_failed("service discovery interrupted");
    }
    return 0;
}

static int peer_mtu(uint16_t conn,const struct ble_gatt_error *err,uint16_t mtu,void *arg)
{
    if (!current_forearm(conn)) return 0;
    if (err->status || mtu<sizeof(node_data_packet_t)+3) forearm_link_failed("peer MTU too small");
    else if (ble_gattc_disc_all_svcs(conn,on_forearm_svc,NULL)) forearm_link_failed("service discovery");
    return 0;
}

static int central_event_cb(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    if (s_shutting_down) return 0;

    switch (event->type) {
        case BLE_GAP_EVENT_DISC: {
            struct ble_hs_adv_fields fields;
            if (ble_hs_adv_parse_fields(&fields, event->disc.data,
                                        event->disc.length_data) != 0) {
                break;
            }

            if (s_forearm_conn == BLE_HS_CONN_HANDLE_NONE && !ble_gap_conn_active() &&
                peer_name_matches(fields.name, fields.name_len, device_config.peer_id)) {
                ESP_LOGI(TAG, "Found forearm %s%u RSSI=%d dBm", PHYSIO_NODE_NAME_PREFIX,
                         device_config.peer_id, event->disc.rssi);
                int rc = ble_gap_disc_cancel();
                if (rc && rc != BLE_HS_EALREADY) {
                    ESP_LOGW(TAG, "Forearm scan cancel failed: %d", rc);
                    break;
                }
                struct ble_gap_conn_params timing = {
                    .scan_itvl = 16, .scan_window = 16, .itvl_min = 6, .itvl_max = 6,
                    .supervision_timeout = 200, .max_ce_len = 6
                };
                rc = ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &event->disc.addr,
                                     10000, &timing, central_event_cb, NULL);
                if (rc != 0) {
                    ESP_LOGW(TAG, "Forearm connect failed to start: %d", rc);
                }
            }
            break;
        }

        case BLE_GAP_EVENT_DISC_COMPLETE:
            start_forearm_scan();
            break;

        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                reset_forearm();
                s_forearm_conn = event->connect.conn_handle;
                peer.connected_us = esp_timer_get_time();
                ESP_LOGI(TAG, "Forearm sensor connected (conn=%d)", s_forearm_conn);

                int rc = ble_gattc_exchange_mtu(s_forearm_conn,peer_mtu,NULL);
                if (rc != 0) {
                    forearm_link_failed("MTU exchange failed to start");
                }
            } else {
                ESP_LOGW(TAG, "Forearm connection failed: status=%d",
                         event->connect.status);
                start_forearm_scan();
            }
            break;

        case BLE_GAP_EVENT_DISCONNECT:
            if (event->disconnect.conn.conn_handle == s_forearm_conn) {
                s_forearm_conn = BLE_HS_CONN_HANDLE_NONE;
                peer_closing = false;
                reset_forearm();
                ESP_LOGW(TAG, "Forearm sensor disconnected, reason=%d, rescanning",
                         event->disconnect.reason);
                start_forearm_scan();
            }
            break;

        case BLE_GAP_EVENT_NOTIFY_RX:
            if (!current_forearm(event->notify_rx.conn_handle) || !event->notify_rx.om)
                break;
            if (sync_handle && event->notify_rx.attr_handle == sync_handle) {
                time_sync_packet_t pkt;
                if (OS_MBUF_PKTLEN(event->notify_rx.om) != sizeof(pkt) ||
                    ble_hs_mbuf_to_flat(event->notify_rx.om, &pkt, sizeof(pkt), NULL) ||
                    pkt.magic != PROTOCOL_MAGIC_SYNC || pkt.device_id != device_config.peer_id)
                    break;
                if (pkt.sync_phase == 5) {
                    // Unlike FE62, this timestamp carries no acquisition or queue delay.
                    // It can narrow a live interval but cannot establish or renew sync.
                    double error;
                    int64_t mapped;
                    taskENTER_CRITICAL(&s_forearm_mux);
                    tracking_bound_sample(&bounds, pkt.t3_remote_us, esp_timer_get_time(),
                                          CONFIG_PAIR_ERROR_US, &mapped, &error);
                    taskEXIT_CRITICAL(&s_forearm_mux);
                    break;
                }
                int64_t t4 = esp_timer_get_time();
                if (!peer_matches_reply(&peer, &pkt, device_config.peer_id, t4)) break;
                if (!peer.last_exchange_us) {
                    ESP_LOGI(TAG, "Forearm clock reply FE66 phase %u", pkt.sync_phase);
                }
                peer.last_exchange_us = t4;
                peer.request_us = 0;
                taskENTER_CRITICAL(&s_forearm_mux);
                if (pkt.t1_local_us > (uint64_t)model.updated) {
                    if (bounds.received && pkt.t2_remote_us < (uint64_t)bounds.node) {
                        model=(clock_model_t){0};
                        history=(sample_history_t){0};
                        bounds=(offset_bounds_t){0};
                        fit_valid=false;
                        s_forearm_valid=false;
                    }
                    int64_t prior = model.updated;
                    last_rtt = t4 - pkt.t1_local_us - (pkt.t3_remote_us - pkt.t2_remote_us);
                    tracking_bound_exchange(&bounds, pkt.t1_local_us, pkt.t2_remote_us, pkt.t3_remote_us, t4);
                    bool accepted = tracking_sync(&model, pkt.t1_local_us, pkt.t2_remote_us, pkt.t3_remote_us,
                                                  t4, CONFIG_PAIR_ERROR_US);
                    if (model.updated != prior)
                        fit_valid = accepted;
                    if (!accepted)
                        sync_rejected++;
                }
                taskEXIT_CRITICAL(&s_forearm_mux);
                break;
            }
            if (event->notify_rx.attr_handle == s_forearm_node_val_handle) {
                taskENTER_CRITICAL(&s_forearm_mux);
                packet_count++;
                taskEXIT_CRITICAL(&s_forearm_mux);
                union {
                    node_data_packet_t pkt;
                    uint8_t raw[sizeof(node_data_packet_t)];
                } u;
                uint16_t len = 0;
                int rc = ble_hs_mbuf_to_flat(event->notify_rx.om, u.raw, sizeof(u.raw), &len);
                if (rc == 0 && len == sizeof(node_data_packet_t) && u.pkt.magic == PROTOCOL_MAGIC_NODE &&
                    u.pkt.device_id == device_config.peer_id &&
                    u.pkt.sample_count > 0 && u.pkt.sample_count <= NODE_MAX_BATCH_SAMPLES) {
                    peer.last_node_us = esp_timer_get_time();
                    taskENTER_CRITICAL(&s_forearm_mux);
                    if (bounds.received) {
                        int64_t base = tracking_extend_us(u.pkt.base_time_us, bounds.node);
                        int64_t receipt = esp_timer_get_time();
                        for (unsigned i = 0; i < u.pkt.sample_count; i++) {
                            timed_sample_t sample = {.raw = u.pkt.samples[i]};
                            if (!tracking_normalize(&sample.raw)) {
                                invalid_peer++;
                                continue;
                            }
                            int64_t node = base + sample.raw.time_offset_us;
                            s_forearm_valid = tracking_bound_sample(&bounds, node, receipt,
                                                   CONFIG_PAIR_ERROR_US, &sample.us, &clock_error);
                            if (!s_forearm_valid && fit_valid && receipt - model.updated < 3000000) {
                                sample.us = (int64_t)(model.slope * node + model.offset);
                                clock_error = model.uncertainty;
                                s_forearm_valid = true;
                            }
                            if (s_forearm_valid && tracking_store(&history, &sample)) {
                                last_mapped = receipt;
                                rx_count++;
                            }
                        }
                    }
                    taskEXIT_CRITICAL(&s_forearm_mux);
                }
            }
            break;

        case BLE_GAP_EVENT_MTU:
            ESP_LOGI(TAG, "Forearm link MTU updated on conn %d: %d bytes", event->mtu.conn_handle,
                     event->mtu.value);
            break;

        default:
            break;
    }
    return 0;
}

static void start_forearm_scan(void)
{
    if (s_shutting_down || !device_config.subscribes_to_node) {
        return;
    }
    if (s_forearm_conn != BLE_HS_CONN_HANDLE_NONE || ble_gap_conn_active() || ble_gap_disc_active()) {
        return;
    }

    struct ble_gap_disc_params params;
    memset(&params, 0, sizeof(params));
    params.filter_duplicates = 1;
    params.passive = 0;

    int rc = ble_gap_disc(BLE_OWN_ADDR_PUBLIC, 5000, &params, central_event_cb, NULL);
    if (rc == 0) {
        ESP_LOGI(TAG, "Scanning for forearm sensor %s%d",
                 PHYSIO_NODE_NAME_PREFIX, device_config.peer_id);
    } else if (rc != BLE_HS_EALREADY) {
        ESP_LOGW(TAG, "Forearm scan failed to start: %d", rc);
    }
}
#endif

static void nimble_host_task(void *param)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

esp_err_t ble_network_init(const ble_network_config_t *config)
{
    s_cfg = *config;
    s_active_conns = 0;
    s_is_connected = false;

    esp_err_t ret = nimble_port_init();
    if (ret != ESP_OK) return ret;

#if CONFIG_PHYSIO_COMPAT_ENABLE
    if (ble_npl_callout_init(&maintenance,nimble_port_get_dflt_eventq(),maintain_links,NULL)) return ESP_FAIL;
#endif
    ble_hs_cfg.sync_cb = on_sync;

    // Initialize GATT Server services
    ble_svc_gap_init();
    ble_svc_gatt_init();

    int rc = ble_gatts_count_cfg(s_gatt_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gatts_count_cfg failed: %d", rc);
        return ESP_FAIL;
    }

    rc = ble_gatts_add_svcs(s_gatt_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gatts_add_svcs failed: %d", rc);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Custom GATT services queued for registration.");

    // Set preferred MTU to 256
    ble_att_set_preferred_mtu(256);

    nimble_port_freertos_init(nimble_host_task);
    s_ble_initialized = true;
    ESP_LOGI(TAG, "NimBLE network layer initialized.");
    return ESP_OK;
}

void ble_network_deinit(void)
{
    if (!s_ble_initialized) {
        ESP_LOGI(TAG, "BLE stack not initialized; skipping BLE shutdown.");
        return;
    }

    ESP_LOGI(TAG, "Shutting down BLE stack before deep sleep...");
    s_shutting_down = true;
#if CONFIG_PHYSIO_COMPAT_ENABLE
    ble_npl_callout_stop(&maintenance);
#endif

    if (ble_gap_adv_active()) {
        ble_gap_adv_stop();
    }

    for (uint8_t i = 0; i < s_active_conns; i++) {
        ble_gap_terminate(s_conn_handles[i], BLE_ERR_REM_USER_CONN_TERM);
    }
#if PAIRED_MAIN
    if (s_forearm_conn != BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_terminate(s_forearm_conn, BLE_ERR_REM_USER_CONN_TERM);
    }
#endif

    int rc = nimble_port_stop();
    if (rc == 0) {
#if CONFIG_PHYSIO_COMPAT_ENABLE
        ble_npl_callout_deinit(&maintenance);
#endif
        nimble_port_deinit();
    } else {
        ESP_LOGW(TAG, "nimble_port_stop returned %d", rc);
    }

    s_ble_initialized = false;
}

static esp_err_t notify_subscribers(uint8_t mask, uint16_t handle, const void *data, size_t len)
{
    uint16_t targets[MAX_CONNS];
    unsigned count = 0;
    taskENTER_CRITICAL(&clients_lock);
    if (!s_shutting_down)
        for (unsigned i = 0; i < s_active_conns; i++)
            if (subscriptions[i].current & mask)
                targets[count++] = s_conn_handles[i];
    taskEXIT_CRITICAL(&clients_lock);
    bool delivered = false;
    for (unsigned i = 0; i < count; i++) {
        int rc = BLE_HS_EMSGSIZE;
        if (tracking_fits_att(ble_att_mtu(targets[i]), len)) {
            struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
            rc = om ? ble_gatts_notify_custom(targets[i], handle, om) : BLE_HS_ENOMEM;
        }
        taskENTER_CRITICAL(&clients_lock);
        if (rc) notify_failures++;
        if (mask == SUB_PHONE) {
            stream_stats.phone_attempts++;
            if (rc) {
                stream_stats.phone_errors++;
                if (rc == BLE_HS_EMSGSIZE) stream_stats.mtu_errors++;
                stream_stats.last_error = rc;
            } else {
                stream_stats.phone_sent++;
            }
        }
        if (mask == SUB_NODE && !rc) stream_stats.node_sent++;
        taskEXIT_CRITICAL(&clients_lock);
        if (!rc) delivered = true;
    }
    return delivered ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t ble_network_send_combined_frame(const uint8_t *frame, size_t len)
{
    return notify_subscribers(SUB_COMBINED, s_combined_val_handle, frame, len);
}
esp_err_t ble_network_send_node_data(const node_data_packet_t *pkt)
{
    return notify_subscribers(SUB_NODE, s_node_stream_val_handle, pkt, sizeof(*pkt));
}
esp_err_t ble_network_send_calibration_status(const calibration_status_t *status)
{
    return notify_subscribers(SUB_CALIB, s_calib_status_val_handle, status, sizeof(*status));
}

ble_stream_stats_t ble_network_stream_stats(void)
{
    taskENTER_CRITICAL(&clients_lock);
    ble_stream_stats_t result = stream_stats;
    result.clients = s_active_conns;
    for (unsigned i = 0; i < s_active_conns; ++i) {
        result.phone_connected |= (subscriptions[i].seen & SUB_PHONE) != 0;
        result.main_connected |= (subscriptions[i].seen & SUB_NODE) != 0;
        result.phone_notify |= (subscriptions[i].current & SUB_PHONE) != 0;
        result.node_notify |= (subscriptions[i].current & SUB_NODE) != 0;
    }
    taskEXIT_CRITICAL(&clients_lock);
#if PAIRED_MAIN
    int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&s_forearm_mux);
    result.node_rx = packet_count;
    result.sync = s_forearm_valid && now - last_mapped < 3000000;
    if (result.sync && history.count)
        result.forearm = history.samples[(history.next + 7) % 8];
    taskEXIT_CRITICAL(&s_forearm_mux);
#endif
    return result;
}

void ble_network_log_stats(void)
{
#if PAIRED_MAIN
    taskENTER_CRITICAL(&s_forearm_mux);
    unsigned duplicates = history.duplicates, reordered = history.reordered, gaps = history.gaps;
    unsigned received = rx_count, invalid = invalid_peer;
    double error = clock_error;
    int rtt = (int)last_rtt;
    taskEXIT_CRITICAL(&s_forearm_mux);
    ESP_LOGI(TAG,
             "peer rx=%u invalid=%u duplicates=%u reordered=%u missing=%u sync uncertainty=%.0fus "
             "last_rtt=%dus fit_rejected=%u unpaired=%u",
             received, invalid, duplicates, reordered, gaps, error, rtt, sync_rejected, stale_count);
#endif
    ESP_LOGI(TAG, "notification failures=%u", notify_failures);
}

#if CONFIG_PHYSIO_COMPAT_ENABLE
static void log_link_rssi(const char *link, uint16_t handle)
{
    int8_t rssi;
    // HCI Read RSSI returns 127 when the controller has no measurement.
    if (ble_gap_conn_rssi(handle, &rssi) == 0 && rssi != 127)
        ESP_LOGI(TAG, "RSSI link=%s conn=%u dBm=%d", link, handle, rssi);
}

static void maintain_links(struct ble_npl_event *event)
{
    if (s_shutting_down) return;
    // Read handles on the host task, before timestamping any clock probes.
    static int64_t next_rssi_us;
    int64_t now_us = esp_timer_get_time();
    if (now_us >= next_rssi_us) {
        next_rssi_us = now_us + 1000000;
#if PAIRED_MAIN
        if (s_forearm_conn != BLE_HS_CONN_HANDLE_NONE && !peer_closing)
            log_link_rssi("forearm", s_forearm_conn);
#endif
        for (unsigned i = 0; i < s_active_conns; i++)
            log_link_rssi(PAIRED_MAIN ? "client" : "main", s_conn_handles[i]);
    }
    if (s_active_conns < peripheral_capacity() && !ble_gap_adv_active()) start_advertising();
#if PAIRED_MAIN
    unsigned period_ms = peer.subscribed_us ? 113 : 1000;
    ble_npl_callout_reset(&maintenance, ble_npl_time_ms_to_ticks32(period_ms));
    if (s_forearm_conn == BLE_HS_CONN_HANDLE_NONE) {
        start_forearm_scan();
        return;
    }
    if (peer_closing) {
        close_forearm();
        return;
    }
    int64_t now = esp_timer_get_time();
    const char *timeout = peer_timeout(&peer, now);
    if (timeout) {
        forearm_link_failed(timeout);
        return;
    }
    time_sync_packet_t probe;
    if (!peer_make_probe(&peer, device_config.peer_id, now, &probe)) return;
    if (ble_gattc_write_flat(s_forearm_conn, sync_handle, &probe, sizeof(probe), NULL, NULL)) {
        peer.request_us = 0;
        sync_rejected++;
    }
#else
    ble_npl_callout_reset(&maintenance, ble_npl_time_ms_to_ticks32(s_active_conns ? 89 : 1000));
    if (s_active_conns) {
        time_sync_packet_t beacon = {.magic = PROTOCOL_MAGIC_SYNC, .sync_phase = 5,
                                     .device_id = s_cfg.device_id, .t3_remote_us = esp_timer_get_time()};
        notify_subscribers(SUB_SYNC, s_time_sync_val_handle, &beacon, sizeof(beacon));
    }
#endif
}
#endif

bool ble_network_pair(int64_t upper_us, timed_sample_t *forearm)
{
#if PAIRED_MAIN
    int64_t now = esp_timer_get_time();
    sample_history_t snapshot;
    taskENTER_CRITICAL(&s_forearm_mux);
    bool fresh = s_forearm_valid && now - last_mapped < 3000000 &&
                 tracking_sample_fresh(now, upper_us, 1000000 / CONFIG_IMU_RATE_HZ);
    if (fresh)
        snapshot = history;
    taskEXIT_CRITICAL(&s_forearm_mux);
    bool ok = fresh &&
              tracking_pair(&snapshot, upper_us, CONFIG_PAIR_ERROR_US, 1000000 / CONFIG_IMU_RATE_HZ, forearm);
    if (!ok)
        stale_count++;
    return ok;
#else
    return false;
#endif
}

// TODO: future phone anatomical calibration, start/stop and calibration status.
// The current service starts automatically and exposes notifications only.
esp_err_t ble_network_send_physio_frame(const imu_sample_raw_t *upper, const imu_sample_raw_t *forearm)
{
#if PAIRED_MAIN
    char payload[PHYSIO_CSV_MAX_LEN];
    int len = tracking_csv(payload, sizeof(payload), *upper, forearm);
    if (len < 0)
        return ESP_ERR_INVALID_ARG;
    return notify_subscribers(SUB_PHONE, s_physio_val_handle, payload, len);
#else
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

bool ble_network_is_connected(void)
{
    return s_is_connected;
}

uint8_t ble_network_get_active_connections_count(void)
{
    return s_active_conns;
}
