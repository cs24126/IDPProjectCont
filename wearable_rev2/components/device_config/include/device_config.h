#pragma once
#include "imu_protocol.h"
#include "sdkconfig.h"
#if CONFIG_PHYSIO_COMPAT_ENABLE
_Static_assert(CONFIG_IMU_DEVICE_ID >= 0 && CONFIG_IMU_DEVICE_ID < TOTAL_DEVICES,
               "Device ID must fit the internal device mask");
typedef struct {
    uint8_t device_id;
    uint8_t peer_id;
    device_role_t role;
    bool serves_phone;
    bool subscribes_to_node;
} device_config_t;

extern const device_config_t device_config;
#endif
