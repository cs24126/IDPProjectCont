#pragma once
#include "tracking.h"
static inline uint16_t le16(const uint8_t *p) { return p[0] | ((uint16_t)p[1] << 8); }
static inline unsigned sh2_rotation(const uint8_t *r, unsigned available, int64_t base, uint16_t seq,
                                    imu_sample_raw_t *out, int64_t *time_us)
{

    unsigned size = available && r[0] == 0x08 ? 12 : available && r[0] == 0x05 ? 14 : 0;
    if (!size || available < size)
        return 0;
    *out = (imu_sample_raw_t){.seq_num = seq,
                              .quat_x = (int16_t)le16(r + 4),
                              .quat_y = (int16_t)le16(r + 6),
                              .quat_z = (int16_t)le16(r + 8),
                              .quat_w = (int16_t)le16(r + 10),
                              .status_flags = r[2] & 3};
    *time_us = base + (int64_t)(((r[2] & 0xfc) << 6) | r[3]) * 100;
    return size;
}
