#include "device_config.h"

#if CONFIG_PHYSIO_COMPAT_ENABLE
#define IS_UPPER_ARM (CONFIG_IMU_DEVICE_ID == MAIN_DEVICE_ID)
const device_config_t device_config = {
    .device_id = CONFIG_IMU_DEVICE_ID,
    .peer_id = IS_UPPER_ARM ? CONFIG_PHYSIO_FOREARM_DEVICE_ID : MAIN_DEVICE_ID,
    .role = IS_UPPER_ARM ? ROLE_MAIN : ROLE_SENSOR,
    .serves_phone = IS_UPPER_ARM,
    .subscribes_to_node = IS_UPPER_ARM,
};
#endif
