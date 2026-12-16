/**
 * @file imu_protocol.h
 * @brief Shared Binary Protocol Definition for ESP32-C6 Multi-Node IMU Tracking System
 * @version 1.0.0
 * 
 * Synchronized with Python companion decoder (protocol.py).
 * All multi-byte integers are serialized in Little-Endian byte order.
 */

#ifndef IMU_PROTOCOL_H
#define IMU_PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/* BLE GATT UUID DEFINITIONS (128-bit)                                        */
/* ========================================================================== */

#define IMU_SERVICE_UUID_STR             "0000fe60-0000-1000-8000-00805f9b34fb"
#define IMU_CHAR_COMBINED_STREAM_STR     "0000fe61-0000-1000-8000-00805f9b34fb"
#define IMU_CHAR_NODE_STREAM_STR         "0000fe62-0000-1000-8000-00805f9b34fb"
#define IMU_CHAR_CONTROL_CMD_STR         "0000fe63-0000-1000-8000-00805f9b34fb"
#define IMU_CHAR_DEVICE_STATUS_STR       "0000fe64-0000-1000-8000-00805f9b34fb"
#define IMU_CHAR_CALIBRATION_STATUS_STR  "0000fe65-0000-1000-8000-00805f9b34fb"
#define IMU_CHAR_TIME_SYNC_STR           "0000fe66-0000-1000-8000-00805f9b34fb"

/*
 * Kinetism Flutter app compatibility interface.
 * The app scans for the advertised name "Physio_A", then subscribes to this
 * characteristic and parses an ASCII CSV payload of two quaternions:
 * upper.x,upper.y,upper.z,upper.w,forearm.x,forearm.y,forearm.z,forearm.w
 */
#define PHYSIO_SERVICE_UUID_STR          "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define PHYSIO_TELEMETRY_CHAR_UUID_STR   "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define PHYSIO_BLE_DEVICE_NAME           "Physio_A"
#define PHYSIO_NODE_NAME_PREFIX          "PHYS_N"
#define PHYSIO_CSV_MAX_LEN               96

/* Protocol Framing Constants */
#define PROTOCOL_VERSION                 1
#define PROTOCOL_MAGIC_NODE              0xAA55  /* Sensor Node -> Main packet */
#define PROTOCOL_MAGIC_COMBINED          0xAA56  /* Main -> Python combined frame */
#define PROTOCOL_MAGIC_SYNC              0xAA57  /* Time sync packet */
#define PROTOCOL_MAGIC_CMD               0xAA58  /* Command / Response packet */

/* System Topology Limits */
#define MAX_SENSOR_NODES                 3
#define TOTAL_DEVICES                    4       /* 1 Main (DevID 0) + 3 Sensors (DevID 1..3) */
#define MAIN_DEVICE_ID                   0
#define BROADCAST_DEVICE_ID              0xFF

/* Maximum samples packed in a single BLE transmission */
#define NODE_MAX_BATCH_SAMPLES           3       /* Node batches 3 samples (~33 Hz BLE TX) */
#define COMBINED_MAX_SAMPLES             16      /* Main batches ~13 samples (~30 Hz BLE TX) */

/* Q14 Fixed-Point Quaternion Scaling Factor */
/* Range: [-1.0, +1.0] -> [-16384, +16384] */
#define Q14_SCALE                        16384.0f
#define FLOAT_TO_Q14(f)                  ((int16_t)((f) * Q14_SCALE))
#define Q14_TO_FLOAT(q)                  (((float)(q)) / Q14_SCALE)

/* Linear Acceleration Scaling (mg per LSB) */
#define ACCEL_SCALE_MG                   16.0f   /* 1 LSB = 16 mg -> int8 range +-2.048g */

/* ========================================================================== */
/* ENUMS & FLAGS                                                              */
/* ========================================================================== */

typedef enum {
    ROLE_UNASSIGNED = 0,
    ROLE_MAIN       = 1,
    ROLE_SENSOR     = 2,
    ROLE_CANDIDATE  = 3
} device_role_t;

typedef enum {
    CONN_DISCONNECTED = 0,
    CONN_SEARCHING    = 1,
    CONN_CONNECTING   = 2,
    CONN_CONNECTED    = 3,
    CONN_RECONNECTING = 4
} conn_state_t;

typedef enum {
    CHG_UNKNOWN     = 0,
    CHG_DISCHARGING = 1,
    CHG_CHARGING    = 2,
    CHG_FULL        = 3
} charging_state_t;

typedef enum {
    CALIB_STATE_IDLE        = 0,
    CALIB_STATE_INITIATED   = 1,
    CALIB_STATE_IN_PROGRESS = 2,
    CALIB_STATE_COMPLETED   = 3,
    CALIB_STATE_FAILED      = 4,
    CALIB_STATE_TIMED_OUT   = 5
} calib_state_t;

typedef enum {
    CMD_CALIBRATE_START   = 0x01,  /* Initiates BNO080 dynamic calibration */
    CMD_RESET_ZERO_POSE   = 0x02,  /* Stores current orientation as zero */
    CMD_SAVE_DCD          = 0x03,  /* Persists dynamic calibration to BNO080 flash */
    CMD_ENTER_DEEP_SLEEP  = 0x04,  /* Forces device into deep sleep */
    CMD_REBOOT            = 0x05,  /* Soft reboot */
    CMD_SET_STREAM_RATE   = 0x06   /* Adjusts reporting frequency */
} command_code_t;

/* Status flags for individual IMU sample (1 byte) */
#define SAMPLE_FLAG_ACCURACY_MASK        0x03  /* Bits 0..1: BNO080 accuracy (0=Unrel, 3=High) */
#define SAMPLE_FLAG_CALIBRATING          0x04  /* Bit 2: Sensor currently calibrating */
#define SAMPLE_FLAG_BUFFERED_LATE        0x08  /* Bit 3: Sample arrived late from buffer */
#define SAMPLE_FLAG_RESERVED             0xF0

/* ========================================================================== */
/* PACKET STRUCTURES (PACKED)                                                 */
/* ========================================================================== */

#pragma pack(push, 1)

/**
 * @brief Compact 16-byte single IMU sample.
 * Sized to maximize BLE bandwidth efficiency.
 */
typedef struct {
    uint16_t seq_num;        /**< Device-local monotonic sample counter */
    uint16_t time_offset_us; /**< Microseconds offset relative to packet base_time_us */
    int16_t  quat_w;         /**< Q14 fixed point: w component */
    int16_t  quat_x;         /**< Q14 fixed point: x component */
    int16_t  quat_y;         /**< Q14 fixed point: y component */
    int16_t  quat_z;         /**< Q14 fixed point: z component */
    int8_t   accel_x;        /**< Scaled linear acceleration X (+-2g / 16mg) */
    int8_t   accel_y;        /**< Scaled linear acceleration Y */
    int8_t   accel_z;        /**< Scaled linear acceleration Z */
    uint8_t  status_flags;   /**< Sample accuracy (0-3) and state bitmask */
} imu_sample_raw_t;

/**
 * @brief Sensor Node -> Main Data Packet (Characteristic 0xFE62)
 * Packed size is 9 + 3 * 16 = 57 bytes. Requires ATT MTU >= 60.
 */
typedef struct {
    uint16_t magic;          /**< PROTOCOL_MAGIC_NODE (0xAA55) */
    uint8_t  device_id;      /**< 1, 2, or 3 */
    uint8_t  battery_pct;    /**< 0 - 100% */
    uint32_t base_time_us;   /**< Monotonic microsecond timestamp of first sample */
    uint8_t  sample_count;   /**< Number of samples following (usually 2-3) */
    imu_sample_raw_t samples[NODE_MAX_BATCH_SAMPLES];
} node_data_packet_t;

/**
 * @brief Sample entry inside the combined frame.
 * 1 byte device ID + 16-byte raw sample = 17 bytes.
 */
typedef struct {
    uint8_t device_id;       /**< 0 (Main), 1, 2, or 3 */
    imu_sample_raw_t sample;
} combined_sample_entry_t;

/**
 * @brief Main -> Python Combined IMU Frame Header (Characteristic 0xFE61)
 */
typedef struct {
    uint16_t magic;          /**< PROTOCOL_MAGIC_COMBINED (0xAA56) */
    uint16_t frame_id;       /**< Monotonic frame sequence from Main */
    uint32_t sync_time_us;   /**< Synchronized reference monotonic us timestamp */
    uint8_t  active_mask;    /**< Bitmask of active devices (Bit 0: Main, Bit 1..3: Nodes) */
    uint8_t  frag_index;     /**< Fragment index (0 if unfragmented) */
    uint8_t  frag_total;     /**< Total fragments (1 if unfragmented) */
    uint8_t  sample_count;   /**< Number of samples in this frame fragment */
} combined_frame_header_t;

/**
 * @brief Control Command Packet (Characteristic 0xFE63)
 */
typedef struct {
    uint16_t magic;          /**< PROTOCOL_MAGIC_CMD (0xAA58) */
    uint16_t cmd_id;         /**< Monotonic command sequence ID */
    uint8_t  target_dev_id;  /**< 0..3 or 0xFF (Broadcast) */
    uint8_t  command_code;   /**< command_code_t */
    uint8_t  param_len;      /**< Length of optional payload */
    uint8_t  params[16];     /**< Optional parameter buffer */
} control_command_t;

/**
 * @brief Calibration Status Packet (Characteristic 0xFE65)
 */
typedef struct {
    uint16_t cmd_id;         /**< Matches initiating command ID */
    uint8_t  device_id;      /**< Originating device */
    uint8_t  state;          /**< calib_state_t */
    uint8_t  accel_status;   /**< 0 (uncalibrated) to 3 (fully calibrated) */
    uint8_t  gyro_status;    /**< 0 to 3 */
    uint8_t  mag_status;     /**< 0 to 3 */
    uint8_t  reserved;
    uint32_t duration_ms;    /**< Elapsed calibration time in ms */
} calibration_status_t;

/**
 * @brief Microsecond Clock Synchronization Packet (Characteristic 0xFE66)
 * Follows classic two-way time transfer (PTP/NTP variant).
 */
typedef struct {
    uint16_t magic;          /**< PROTOCOL_MAGIC_SYNC (0xAA57) */
    uint8_t  sync_phase;     /**< 1/2 legacy Node request/Main reply, 3/4 Main request/Sensor reply, 5 Sensor send-time beacon; local means initiator */
    uint8_t  device_id;      /**< Sensor Node ID */
    uint64_t t1_local_us;    /**< Node departure timestamp */
    uint64_t t2_remote_us;   /**< Main arrival timestamp */
    uint64_t t3_remote_us;   /**< Main departure timestamp */
    uint64_t t4_local_us;    /**< Node arrival timestamp */
} time_sync_packet_t;

/**
 * @brief Device Telemetry Status Packet (Characteristic 0xFE64)
 */
typedef struct {
    uint8_t  device_id;
    uint8_t  role;           /**< device_role_t */
    uint8_t  conn_state;     /**< conn_state_t */
    uint8_t  battery_pct;    /**< 0 - 100% */
    uint16_t battery_mv;     /**< Measured millivolts */
    uint8_t  charging_state; /**< charging_state_t */
    uint8_t  imu_ok;         /**< 1 = OK, 0 = Sensor Fault */
    float    sample_rate_hz; /**< Instantaneous acquisition rate */
    float    packet_loss_pct;/**< Sequence loss rate */
    uint32_t uptime_sec;     /**< Monotonic uptime in seconds */
} device_telemetry_t;

#pragma pack(pop)

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(node_data_packet_t)==57 && sizeof(imu_sample_raw_t)==16 && sizeof(combined_frame_header_t)==12 && sizeof(combined_sample_entry_t)==17 && sizeof(control_command_t)==23 && sizeof(time_sync_packet_t)==36 && sizeof(device_telemetry_t)==20, "Wire layout mismatch");
#endif

#ifdef __cplusplus
}
#endif

#endif /* IMU_PROTOCOL_H */
