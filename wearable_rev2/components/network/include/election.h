/**
 * @file election.h
 * @brief Dynamic Network Election and Split-Brain Resolution for Multi-Node IMU.
 */

#ifndef ELECTION_H
#define ELECTION_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "imu_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t  device_id;
    uint8_t  election_priority; /**< 0 - 255 (Higher wins) */
    uint32_t election_epoch;    /**< Monotonic network generation */
    uint8_t  mac_address[6];
} election_candidate_t;

typedef enum {
    ELECTION_STATE_IDLE = 0,
    ELECTION_STATE_LISTENING,
    ELECTION_STATE_EVALUATING,
    ELECTION_STATE_ELECTED_MAIN,
    ELECTION_STATE_ELECTED_SENSOR
} election_state_t;

/**
 * @brief Initializes election subsystem, loads persistent epoch/priority from NVS.
 */
esp_err_t election_init(uint8_t device_id, uint8_t priority);

/**
 * @brief Begins election discovery window.
 */
void election_start_campaign(void);

/**
 * @brief Records a received candidate advertisement during discovery.
 */
void election_register_candidate(const election_candidate_t *candidate);

/**
 * @brief Evaluates collected candidates and determines role.
 * @return Assigned device_role_t (ROLE_MAIN or ROLE_SENSOR).
 */
device_role_t election_evaluate_winner(void);

/**
 * @brief Returns current elected role.
 */
device_role_t election_get_current_role(void);

/**
 * @brief Resolves split-brain conflict when another Main is observed.
 * @return true if local node should step down to Sensor Node.
 */
bool election_should_step_down(uint8_t remote_priority, const uint8_t *remote_mac, uint32_t remote_epoch);

#ifdef __cplusplus
}
#endif

#endif /* ELECTION_H */
