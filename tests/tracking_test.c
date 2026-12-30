#include "sh2_rotation.h"
#include "led_level.h"
#include "stream_diagnostics.h"
#include "../components/ble/peer_session.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void reports_and_csv(void)
{
    uint8_t report[] = {8, 17, 1, 3, 0, 0xc0, 0, 0, 0, 0, 0, 0};
    imu_sample_raw_t sample;
    int64_t t;
    assert(sh2_rotation(report, 11, 0, 0, &sample, &t) == 0);
    assert(sh2_rotation(report, 12, 90000, 17, &sample, &t) == 12);
    assert(t == 90300 && sample.quat_x == -16384 && sample.seq_num == 17);
    uint8_t packet[57] = {0x55, 0xaa, 1, 95, 0x78, 0x56, 0x34, 0x12, 1, 17, 0, 0, 0, 0, 0, 0, 0xc0};
    node_data_packet_t node;
    memcpy(&node, packet, sizeof(node));
    assert(node.magic == PROTOCOL_MAGIC_NODE && node.base_time_us == 0x12345678 &&
           node.samples[0].quat_x == sample.quat_x && node.samples[0].seq_num == 17);
    char csv[96];
    imu_sample_raw_t identity = {.quat_w = 16000}, zero = {0};
    assert(tracking_csv(csv, sizeof(csv), sample, &identity) > 0);
    assert(strcmp(csv, "-1.000,0.000,0.000,0.000,0.000,0.000,0.000,1.000") == 0);
    assert(tracking_csv(csv, 8, sample, &identity) < 0);
    assert(tracking_csv(csv, sizeof(csv), sample, NULL) == 48);
    assert(strcmp(csv, "-1.000,0.000,0.000,0.000,0.000,0.000,0.000,0.000") == 0);
    assert(tracking_csv(csv, sizeof(csv), sample, &zero) < 0);
    assert(tracking_csv(csv, sizeof(csv), zero, NULL) < 0);
    assert(!tracking_normalize(&zero));
}

static void forearm_session(void)
{
    const uint8_t sensor_name[] = "PHYS_N1";
    assert(peer_name_matches(sensor_name, sizeof(sensor_name) - 1, 1));
    assert(!peer_name_matches(NULL, 0, 1));
    assert(!peer_name_matches(sensor_name, sizeof(sensor_name) - 1, 2));
    assert(!peer_name_matches(sensor_name, sizeof(sensor_name), 1));

    peer_session_t peer = {.connected_us = 1000};
    time_sync_packet_t probe;
    assert(!peer_make_probe(&peer, 1, 2000, &probe));
    assert(peer_timeout(&peer, 8000999) == NULL);
    assert(!strcmp(peer_timeout(&peer, 8001000), "GATT setup timeout"));

    peer.subscribed_us = 10000;
    assert(peer_make_probe(&peer, 1, 10001, &probe));
    assert(probe.sync_phase == 3 && probe.device_id == 1);
    assert(!peer_make_probe(&peer, 1, 123001, &probe));
    time_sync_packet_t reply = probe;
    reply.sync_phase = 4;
    reply.t2_remote_us = 4000;
    reply.t3_remote_us = 4100;
    assert(peer_matches_reply(&peer, &reply, 1, 20000));
    assert(!peer_matches_reply(&peer, &reply, 2, 20000));
    assert(!peer_matches_reply(&peer, &reply, 1, 10050));
    assert(!peer_matches_reply(&peer, &reply, 1, 260001));

    // A missed exchange permits a legacy probe, but never a stale reply.
    assert(peer_make_probe(&peer, 1, 1010000, &probe) && probe.sync_phase == 1);
    assert(!peer_matches_reply(&peer, &reply, 1, 1015000));
    reply.t1_local_us = probe.t1_local_us;
    assert(!peer_matches_reply(&peer, &reply, 1, 1015000));
    reply.sync_phase = 2;
    assert(peer_matches_reply(&peer, &reply, 1, 1015000));
    peer.last_exchange_us = 1015000;
    peer.request_us = 0;
    assert(peer_make_probe(&peer, 1, 1123000, &probe) && probe.sync_phase == 1);
    assert(!strcmp(peer_timeout(&peer, 6015000), "FE66 clock reply timeout"));
    peer.last_exchange_us = 9999999;
    assert(!strcmp(peer_timeout(&peer, 10010000), "FE62 motion timeout"));

    // A replacement starts in current protocol mode with no prior timestamps.
    peer = (peer_session_t){.connected_us = 12000000, .subscribed_us = 12010000};
    assert(!peer_matches_reply(&peer, &reply, 1, 12011000));
    assert(peer_make_probe(&peer, 1, 12011000, &probe) && probe.sync_phase == 3);
}

static void clock_and_pairing(void)
{
    offset_bounds_t bounds = {0};
    int64_t mapped;
    double bound_error;
    // A 15 ms BLE exchange fails the midpoint gate. An independent fast
    // FE62 arrival bounds the reverse direction without assuming symmetry.
    assert(tracking_bound_exchange(&bounds, 1098000, 1000000, 1000100, 1113100));
    assert(!tracking_bound_sample(&bounds, 1020000, 1133000, 5000, &mapped, &bound_error));
    assert(tracking_bound_sample(&bounds, 1040000, 1142000, 5000, &mapped, &bound_error));
    assert(llabs(mapped - 1140000) <= bound_error && bound_error < 5000);
    assert(!tracking_bound_sample(&bounds, 1040000, 5010000, 5000, &mapped, &bound_error));
    // A good bound must survive several high-latency exchanges at either
    // extreme of the active-clock drift budget without understating error.
    for (int sign = -1; sign <= 1; sign += 2) {
        offset_bounds_t drift = {0};
        assert(tracking_bound_exchange(&drift, 1096000, 1000000, 1000000, 1104000));
        for (int i = 1; i <= 20; i++) {
            int64_t node = 1000000 + i * 100000;
            int64_t actual = node + 100000 + sign * i * 25;
            assert(tracking_bound_exchange(&drift, actual - 8000, node, node, actual + 8000));
            assert(tracking_bound_sample(&drift, node, actual + 8000, 5000, &mapped, &bound_error));
            assert(llabs(mapped - actual) <= bound_error + 1);
        }
    }
    clock_model_t clock = {0};
    for (int i = 0; i < 12; i++) {
        int64_t node = 10000000 + i * 1000000;
        int64_t main = node + 300000 + i * 100;
        bool ready = tracking_sync(&clock, main - 1500, node, node + 100, main + 1600, 5000);
        assert(ready == (i > 0));
    }
    assert(fabs(clock.slope - 1.0001) < 0.000001 && clock.uncertainty < 1600);
    assert(!tracking_sync(&clock, 100, 200, 300, 100000, 5000));
    sample_history_t history = {0};
    timed_sample_t a = {.us = 100000, .raw = {.seq_num = 65535, .quat_w = 16384}};
    timed_sample_t b = {.us = 120000, .raw = {.seq_num = 0, .quat_z = -16384}}, out;
    assert(tracking_store(&history, &a));
    assert(!tracking_store(&history, &a));
    assert(tracking_store(&history, &b));
    assert(!tracking_store(&history, &a));
    assert(tracking_pair(&history, 103000, 5000, 20000, &out) && out.us == 100000);
    assert(tracking_pair(&history, 110000, 5000, 20000, &out) && out.us == 110000);
    assert(abs(out.raw.quat_w - 11585) < 2 && abs(out.raw.quat_z + 11585) < 2);
    assert(!tracking_pair(&history, 180000, 5000, 20000, &out));
    b.raw.seq_num = 2;
    b.us = 140000;
    assert(tracking_store(&history, &b));
    assert(!tracking_pair(&history, 130000, 5000, 20000, &out));
    assert(history.duplicates == 1 && history.reordered == 1 && history.gaps == 1);
}

static void overflow(void)
{
    sample_queue_t queue = {0};
    timed_sample_t sample = {0};
    for (unsigned i = 0; i < SAMPLE_QUEUE_CAPACITY + 3; i++) {
        sample.us = i;
        assert(sample_queue_push(&queue, sample) == (i < SAMPLE_QUEUE_CAPACITY));
    }
    for (unsigned i = 3; i < SAMPLE_QUEUE_CAPACITY + 3; i++) {
        assert(sample_queue_pop(&queue, &sample) && sample.us == i);
    }
    assert(!sample_queue_pop(&queue, &sample));
}

// Two hours at 50 Hz crosses the 16-bit sample and 32-bit timestamp rollovers.
static void two_hour_stream(void)
{
    clock_model_t clock = {0};
    sample_history_t history = {0};
    bool locked = false;
    unsigned paired = 0;
    for (unsigned i = 0; i < 360000; i++) {
        int64_t node_us = 4000000000LL + (int64_t)i * 20000;
        int64_t main_us = node_us + 720000 + 2 * (int64_t)i;
        if (i % 50 == 0) {
            locked = tracking_sync(&clock, main_us - 1000, node_us, node_us + 100,
                                   main_us + 1100, 5000);
        }
        if (!locked) continue;
        int64_t anchor = (int64_t)clock.node[(clock.next + 7) % 8];
        int64_t extended = tracking_extend_us((uint32_t)node_us, anchor);
        assert(extended == node_us);
        timed_sample_t sensor = {.us = (int64_t)(clock.slope * extended + clock.offset),
                                 .raw = {.seq_num = (uint16_t)i, .quat_w = 16384}};
        assert(llabs(sensor.us - main_us) <= 1);
        assert(tracking_store(&history, &sensor));
        if (history.count > 1) {
            timed_sample_t result;
            assert(tracking_pair(&history, main_us - 10000, 5000, 20000, &result));
            assert(result.us == main_us - 10000 && result.raw.quat_w == 16384);
            paired++;
        }
    }
    assert(paired == 359949 && history.gaps == 0);
}

int main(int argc, char **argv)
{
    if (argc == 2 && !strcmp(argv[1], "--csv")) {
        char csv[96];
        imu_sample_raw_t upper = {.quat_x = -16384}, peer = {.quat_z = 16384};
        for (int i = 0; i < 3; ++i) {
            assert(tracking_csv(csv, sizeof(csv), upper, i == 1 ? NULL : &peer) > 0);
            puts(csv);
        }
        return 0;
    }
    assert(led_gpio_level(true, false) && !led_gpio_level(true, true));
    for (int pulse = 0; pulse <= 1; pulse++) {
        led_levels_t off = led_levels(LED_MODE_OFF, pulse, true);
        led_levels_t charging = led_levels(LED_MODE_CHARGING, pulse, true);
        led_levels_t searching = led_levels(LED_MODE_SEARCHING, pulse, true);
        led_levels_t connected = led_levels(LED_MODE_CONNECTED, pulse, true);
        assert(off.red && off.green && off.blue);
        assert(!charging.red && charging.green && charging.blue);
        assert(searching.red == !pulse && searching.green && searching.blue);
        assert(connected.red && connected.green == !pulse && connected.blue);
    }
    client_subscriptions_t sub = {0};
    update_subscription(&sub, SUB_PHONE, true);
    update_subscription(&sub, SUB_COMBINED, true);
    update_subscription(&sub, SUB_PHONE, false);
    assert(sub.seen == (SUB_PHONE | SUB_COMBINED) && sub.current == SUB_COMBINED);
    ble_stream_stats_t ble = {.forearm = {.us = 100, .raw = {.quat_z = 16384}}, .sync = true};
    timed_sample_t local = {.us = 50000, .raw = {.quat_x = -16384}};
    char line[384];
    format_stream_diagnostics(line, sizeof(line), true, 0, local, 50100, 20000, ble, 1, 0, 0, 1, 2, 0);
    assert(strstr(line, "ROLE=MAIN ID=0 UPPER_XYZW=-1.000"));
    assert(strstr(line, "FOREARM_XYZW=unavailable FOREARM_VALID=0"));
    assert(strstr(line, "PAIR_FRESH=0"));
    ble.forearm.us = local.us;
    format_stream_diagnostics(line, sizeof(line), true, 0, local, 50100, 20000, ble, 1, 0, 0, 2, 2, 50000);
    assert(strstr(line, "FOREARM_VALID=1 SYNC=1 PAIR_FRESH=1"));
    ble.node_sent = 4;
    format_stream_diagnostics(line, sizeof(line), false, 1, local, 50100, 20000, ble, 1, 0, 3, 0, 0, 0);
    assert(strstr(line, "ROLE=SENSOR ID=1") && strstr(line, "VALID=1 PRODUCING=1"));
    assert(strstr(line, "SENT=1 node_tx=4"));
    assert(tracking_extend_us(12,4294967290LL)==4294967308LL);
    assert(tracking_extend_us(0xfffffffe,4294967308LL)==4294967294LL);
    assert(!tracking_fits_att(23,47) && !tracking_fits_att(59,57));
    assert(tracking_fits_att(60,57) && tracking_fits_att(247,55));
    reports_and_csv();
    forearm_session();
    clock_and_pairing();
    overflow();
    two_hour_stream();
    puts("PASS: SH-2, timestamps, packets, Q14, CSV, clock drift, pairing, rollover and queue");
    return 0;
}
