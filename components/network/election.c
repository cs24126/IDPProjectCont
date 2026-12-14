/**
 * @file election.c
 * @brief Dynamic Network Formation & Deterministic Election Implementation.
 */

#include "election.h"
#include <string.h>
#include "esp_log.h"
#include "esp_mac.h"
#include "nvs_flash.h"
#include "nvs.h"

static const char *TAG = "Election";

#define NVS_NAMESPACE       "imu_net"
#define NVS_KEY_EPOCH       "epoch"
#define MAX_CANDIDATES      8

static election_candidate_t s_local_candidate;
static election_candidate_t s_candidates[MAX_CANDIDATES];
static size_t s_candidate_count = 0;
static device_role_t s_current_role = ROLE_UNASSIGNED;

esp_err_t election_init(uint8_t device_id, uint8_t priority)
{
    s_local_candidate.device_id = device_id;
    s_local_candidate.election_priority = priority;
    s_local_candidate.election_epoch = 1;
    esp_read_mac(s_local_candidate.mac_address, ESP_MAC_BT);

    // Load persistent epoch from NVS
    nvs_handle_t nvs;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs) == ESP_OK) {
        uint32_t saved_epoch = 0;
        if (nvs_get_u32(nvs, NVS_KEY_EPOCH, &saved_epoch) == ESP_OK) {
            s_local_candidate.election_epoch = saved_epoch + 1;
            nvs_set_u32(nvs, NVS_KEY_EPOCH, s_local_candidate.election_epoch);
            nvs_commit(nvs);
        }
        nvs_close(nvs);
    }

    ESP_LOGI(TAG, "Election init: DevID=%d, Priority=%d, Epoch=%lu, MAC=%02X:%02X:%02X:%02X:%02X:%02X",
             s_local_candidate.device_id, s_local_candidate.election_priority,
             (unsigned long)s_local_candidate.election_epoch,
             s_local_candidate.mac_address[0], s_local_candidate.mac_address[1],
             s_local_candidate.mac_address[2], s_local_candidate.mac_address[3],
             s_local_candidate.mac_address[4], s_local_candidate.mac_address[5]);

    return ESP_OK;
}

void election_start_campaign(void)
{
    s_candidate_count = 0;
    // Self-register
    s_candidates[s_candidate_count++] = s_local_candidate;
    s_current_role = ROLE_CANDIDATE;
    ESP_LOGI(TAG, "Election campaign started. Collecting candidate proposals...");
}

void election_register_candidate(const election_candidate_t *candidate)
{
    if (s_candidate_count >= MAX_CANDIDATES) return;

    // Check if candidate already registered
    for (size_t i = 0; i < s_candidate_count; i++) {
        if (memcmp(s_candidates[i].mac_address, candidate->mac_address, 6) == 0) {
            return; // Duplicate
        }
    }

    s_candidates[s_candidate_count++] = *candidate;
    ESP_LOGI(TAG, "Registered candidate: DevID=%d, Priority=%d", candidate->device_id, candidate->election_priority);
}

device_role_t election_evaluate_winner(void)
{
    election_candidate_t *winner = &s_candidates[0];

    for (size_t i = 1; i < s_candidate_count; i++) {
        election_candidate_t *c = &s_candidates[i];

        // 1. Compare election priority (Higher wins)
        if (c->election_priority > winner->election_priority) {
            winner = c;
        } else if (c->election_priority == winner->election_priority) {
            // 2. Deterministic tie-breaker: Compare MAC addresses (Lexicographically lower wins)
            if (memcmp(c->mac_address, winner->mac_address, 6) < 0) {
                winner = c;
            }
        }
    }

    if (memcmp(winner->mac_address, s_local_candidate.mac_address, 6) == 0) {
        s_current_role = ROLE_MAIN;
        ESP_LOGI(TAG, ">>> ELECTION WON! This device is the MAIN HUB. <<<");
    } else {
        s_current_role = ROLE_SENSOR;
        ESP_LOGI(TAG, ">>> ELECTION CONCLUDED: Operating as SENSOR NODE. <<<");
    }

    return s_current_role;
}

device_role_t election_get_current_role(void)
{
    return s_current_role;
}

bool election_should_step_down(uint8_t remote_priority, const uint8_t *remote_mac, uint32_t remote_epoch)
{
    if (s_current_role != ROLE_MAIN) return false;

    // If remote has higher epoch or higher priority, step down to prevent split-brain
    if (remote_epoch > s_local_candidate.election_epoch) {
        ESP_LOGW(TAG, "Split-brain detected: Remote has higher epoch (%lu > %lu). Stepping down.",
                 (unsigned long)remote_epoch, (unsigned long)s_local_candidate.election_epoch);
        s_current_role = ROLE_SENSOR;
        return true;
    }

    if (remote_priority > s_local_candidate.election_priority) {
        ESP_LOGW(TAG, "Split-brain detected: Remote has higher priority (%d > %d). Stepping down.",
                 remote_priority, s_local_candidate.election_priority);
        s_current_role = ROLE_SENSOR;
        return true;
    }

    if (remote_priority == s_local_candidate.election_priority) {
        if (memcmp(remote_mac, s_local_candidate.mac_address, 6) < 0) {
            ESP_LOGW(TAG, "Split-brain detected: Remote MAC wins tie-breaker. Stepping down.");
            s_current_role = ROLE_SENSOR;
            return true;
        }
    }

    return false;
}
