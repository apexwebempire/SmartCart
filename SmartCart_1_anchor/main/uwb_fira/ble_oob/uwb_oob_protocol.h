/*
 * uwb_oob_protocol.h  --  Phase 3: BLE out-of-band (OOB) messages between the Android app and the
 * ESP32 + BU03 responder.
 *
 * This is a PROJECT-DEFINED protocol (fields chosen by the board owner), not a Jetpack UWB or FiRa
 * OOB specification. No Jetpack/FiRa OOB file was uploaded, so nothing here claims compatibility
 * with Google's or FiRa's OOB formats. The Android app must use exactly these UUIDs and layouts.
 *
 * Encoding rules
 *   - All structs are packed, no padding.
 *   - Multi-byte INTEGER fields (session_id, ranging_interval_ms, distance_cm, ...) are little-endian.
 *   - BYTE ARRAYS (MAC addresses, vendor_id, static_sts_iv) are carried in the same byte order the
 *     Android API uses for them (UwbAddress bytes, FiraOpenSessionParams.getVendorId() /
 *     getStaticStsIV()). Note that FiraEncoder.java (line 93-95) byte-reverses VENDOR_ID when it
 *     builds the UCI TLV but sends STATIC_STS_IV as-is; Phase 5 must apply the same rule.
 *
 * Values are grounded in FiraParams.java / FiraOpenSessionParams.java:
 *   PROTOCOL_VERSION_1_1 = (1, 1)                         FiraParams.java:39
 *   RANGING_DEVICE_TYPE_CONTROLEE = 0                     FiraParams.java:121
 *   RANGING_DEVICE_ROLE_RESPONDER = 0                     FiraParams.java:130
 *   MAC_ADDRESS_MODE_2_BYTES = 0  (builder default)       FiraParams.java:332, FiraOpenSessionParams.java:740
 *   UWB_CHANNEL_9, UWB_PREAMBLE_CODE_INDEX_10 (defaults)  FiraOpenSessionParams.java:750-752
 *   STS_CONFIG_STATIC: vendorId 2 bytes, staticStsIV 6 bytes   FiraOpenSessionParams.java:1258-1261
 *   slotDurationRstu 2400 x slotsPerRangingRound 30 (defaults) FiraOpenSessionParams.java:725-727
 */

#ifndef UWB_OOB_PROTOCOL_H_
#define UWB_OOB_PROTOCOL_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------------------------------
 * GATT UUIDs (128-bit, project-specific, randomly generated base)
 *   Service         CD170001-FEDE-4BB9-B23B-88E7EA9F38B2
 *   Device Info     CD170002-FEDE-4BB9-B23B-88E7EA9F38B2   READ            -> uwb_oob_device_info_t
 *   Session Config  CD170003-FEDE-4BB9-B23B-88E7EA9F38B2   WRITE, WRITE_NR <- uwb_oob_session_config_t
 *   Status          CD170004-FEDE-4BB9-B23B-88E7EA9F38B2   READ, NOTIFY    -> uwb_oob_status_t
 *   Phone Pose      CD170005-FEDE-4BB9-B23B-88E7EA9F38B2   WRITE, WRITE_NR <- uwb_oob_phone_pose_t
 *                   (SmartCart addition: the phone's own UWB distance/angle + compass heading)
 * The *_LE byte lists are the UUIDs in little-endian order, as NimBLE's BLE_UUID128_INIT wants.
 * ------------------------------------------------------------------------------------------------ */
#define UWB_OOB_UUID128_LE(b12, b13) \
    0xB2, 0x38, 0x9F, 0xEA, 0xE7, 0x88, 0x3B, 0xB2, 0xB9, 0x4B, 0xDE, 0xFE, (b12), (b13), 0x17, 0xCD

#define UWB_OOB_SVC_UUID_LE          UWB_OOB_UUID128_LE(0x01, 0x00)
#define UWB_OOB_CHR_DEVINFO_UUID_LE  UWB_OOB_UUID128_LE(0x02, 0x00)
#define UWB_OOB_CHR_SESSION_UUID_LE  UWB_OOB_UUID128_LE(0x03, 0x00)
#define UWB_OOB_CHR_STATUS_UUID_LE   UWB_OOB_UUID128_LE(0x04, 0x00)
#define UWB_OOB_CHR_POSE_UUID_LE     UWB_OOB_UUID128_LE(0x05, 0x00)

/* ------------------------------------------------------------------------------------------------
 * Constants
 * ------------------------------------------------------------------------------------------------ */
#define UWB_OOB_FIRA_VERSION_MAJOR    1u     /* PROTOCOL_VERSION_1_1 */
#define UWB_OOB_FIRA_VERSION_MINOR    1u

#define UWB_OOB_DEVICE_TYPE_CONTROLEE 0u     /* RANGING_DEVICE_TYPE_CONTROLEE */
#define UWB_OOB_DEVICE_ROLE_RESPONDER 0u     /* RANGING_DEVICE_ROLE_RESPONDER */

#define UWB_OOB_CONFIG_ID_1           1u
#define UWB_OOB_CONFIG_MASK(id)       ((uint8_t)(1u << (id)))   /* bit n = CONFIG_ID_n: CONFIG_ID_1 -> 0x02 */

#define UWB_OOB_CHANNEL               9u     /* UWB_CHANNEL_9 */
#define UWB_OOB_PREAMBLE_INDEX        10u    /* UWB_PREAMBLE_CODE_INDEX_10 */

/* Minimum ranging interval = one ranging round with the builder defaults:
 * 2400 RSTU * 30 slots = 72000 RSTU, 1 RSTU = 416/499.2 us (833.3 ns) -> 60 ms. */
#define UWB_OOB_MIN_RANGING_INTERVAL_MS 60u

#define UWB_OOB_CMD_STOP_RANGING      0u
#define UWB_OOB_CMD_START_RANGING     1u
#define UWB_OOB_CMD_START_SNIFF       2u     /* Phase 4 debug: receiver-only sniffer with this session's STS */

/* ------------------------------------------------------------------------------------------------
 * Device Info (ESP32 -> phone), READ. 8 bytes.
 * ------------------------------------------------------------------------------------------------ */
typedef struct __attribute__((packed)) {
    uint8_t fira_version_major;      /* 1                                                        */
    uint8_t fira_version_minor;      /* 1                                                        */
    uint8_t device_role;             /* UWB_OOB_DEVICE_ROLE_RESPONDER (0); device type is controlee */
    uint8_t supported_config_ids;    /* bitmask, bit n = CONFIG_ID_n -> 0x02 for CONFIG_ID_1     */
    uint8_t supported_channel;       /* 9                                                        */
    uint8_t mac_addr[2];             /* our 2-byte short UWB address (from ESP32 eFuse MAC)      */
    uint8_t supported_preamble_index;/* 10                                                       */
} uwb_oob_device_info_t;

/* ------------------------------------------------------------------------------------------------
 * Session Config (phone -> ESP32), WRITE / WRITE_NR. 20 bytes: fits the default 23-byte ATT MTU.
 * ------------------------------------------------------------------------------------------------ */
typedef struct __attribute__((packed)) {
    uint32_t session_id;             /* LE. FiRa session ID chosen by the controller (phone)     */
    uint8_t  config_id;              /* must be 1 (CONFIG_ID_1)                                  */
    uint8_t  channel;                /* must be 9                                                */
    uint8_t  preamble_index;         /* must be 10                                               */
    uint8_t  controller_mac_addr[2]; /* phone's 2-byte short UWB address                         */
    uint8_t  vendor_id[2];           /* static STS vendor ID (Android byte order)                */
    uint8_t  static_sts_iv[6];       /* static STS IV (Android byte order)                       */
    uint16_t ranging_interval_ms;    /* LE, >= UWB_OOB_MIN_RANGING_INTERVAL_MS (e.g. 200)         */
    uint8_t  command;                /* 1 = START_RANGING, 0 = STOP_RANGING, 2 = START_SNIFF     */
} uwb_oob_session_config_t;

/* ------------------------------------------------------------------------------------------------
 * Status / Ranging Result (ESP32 -> phone), READ + NOTIFY. 12 bytes.
 * Phase 3 uses state/last_error/session_id; Phase 5 fills seq/distance.
 * ------------------------------------------------------------------------------------------------ */
typedef enum {
    UWB_OOB_STATE_IDLE       = 0,    /* radio up in IDLE_PLL, no session                         */
    UWB_OOB_STATE_CONFIGURED = 1,    /* valid session config received, not ranging               */
    UWB_OOB_STATE_RANGING    = 2,    /* responder running; seq/distance_cm updated every round   */
    UWB_OOB_STATE_ERROR      = 3,
    UWB_OOB_STATE_SNIFFING   = 4,    /* Phase 4 debug sniffer running                            */
} uwb_oob_state_t;

typedef enum {
    UWB_OOB_ERR_NONE             = 0,
    UWB_OOB_ERR_BAD_LENGTH       = 1,
    UWB_OOB_ERR_BAD_CONFIG_ID    = 2,
    UWB_OOB_ERR_BAD_CHANNEL      = 3,
    UWB_OOB_ERR_BAD_PREAMBLE     = 4,
    UWB_OOB_ERR_BAD_SESSION_ID   = 5,
    UWB_OOB_ERR_BAD_INTERVAL     = 6,
    UWB_OOB_ERR_BAD_COMMAND      = 7,
    UWB_OOB_ERR_BAD_MAC          = 8,
    UWB_OOB_ERR_BUSY             = 9,  /* event queue to the UWB task was full                  */
    UWB_OOB_ERR_RADIO_NOT_READY  = 10, /* DW3000 bring-up not finished (or failed)              */
    UWB_OOB_ERR_PLL_UNLOCKED     = 11, /* START_RANGING refused: PLL lost lock (radio not IDLE_PLL) */
} uwb_oob_error_t;

typedef struct __attribute__((packed)) {
    uint8_t  state;                  /* uwb_oob_state_t                                          */
    uint8_t  last_error;             /* uwb_oob_error_t                                          */
    uint32_t session_id;             /* LE, 0 = none                                             */
    uint16_t seq;                    /* LE, successful ranging rounds since START               */
    uint16_t distance_cm;            /* LE, 0xFFFF = no measurement                             */
    int16_t  reserved;               /* AoA / quality later; 0 for now                           */
} uwb_oob_status_t;

#define UWB_OOB_DISTANCE_INVALID 0xFFFFu

/* ------------------------------------------------------------------------------------------------
 * Phone Pose (phone -> ESP32), WRITE / WRITE_NR. 12 bytes. SmartCart addition (Step 2).
 * Sent by the app after every Jetpack ranging result. All integers little-endian.
 *   azimuth / elevation: the phone's own AoA of the cart, in 0.1 degree (-900..900),
 *                        in the phone's frame (Android RangingPosition, range -90..90 degrees).
 *   heading:             compass bearing of the phone's BACK (the direction UWB AoA looks along),
 *                        0.1 degree clockwise from magnetic north (0..3599), from Android's
 *                        rotation-vector sensor.
 * ------------------------------------------------------------------------------------------------ */
#define UWB_OOB_ANGLE_INVALID    ((int16_t)0x7FFF)
#define UWB_OOB_HEADING_INVALID  0xFFFFu
#define UWB_OOB_POSE_FLAG_HEADING_OK  0x01u   /* phone held upright enough for the heading to mean something */

typedef struct __attribute__((packed)) {
    uint16_t seq;                    /* LE, increments per packet                               */
    uint16_t distance_cm;            /* LE, phone's distance, 0xFFFF = none                     */
    int16_t  azimuth_ddeg;           /* LE, 0.1 deg, 0x7FFF = none                              */
    int16_t  elevation_ddeg;         /* LE, 0.1 deg, 0x7FFF = none                              */
    uint16_t heading_ddeg;           /* LE, 0.1 deg 0..3599, 0xFFFF = none                      */
    uint8_t  heading_accuracy;       /* Android SensorManager accuracy 0 (unreliable) .. 3 (high) */
    uint8_t  flags;                  /* UWB_OOB_POSE_FLAG_*                                      */
} uwb_oob_phone_pose_t;

/* Compile-time size checks: these sizes are the over-the-air contract. */
#ifdef __cplusplus
static_assert(sizeof(uwb_oob_device_info_t) == 8, "device info must be 8 bytes");
static_assert(sizeof(uwb_oob_session_config_t) == 20, "session config must be 20 bytes");
static_assert(sizeof(uwb_oob_status_t) == 12, "status must be 12 bytes");
static_assert(sizeof(uwb_oob_phone_pose_t) == 12, "phone pose must be 12 bytes");
#else
_Static_assert(sizeof(uwb_oob_device_info_t) == 8, "device info must be 8 bytes");
_Static_assert(sizeof(uwb_oob_session_config_t) == 20, "session config must be 20 bytes");
_Static_assert(sizeof(uwb_oob_status_t) == 12, "status must be 12 bytes");
_Static_assert(sizeof(uwb_oob_phone_pose_t) == 12, "phone pose must be 12 bytes");
#endif

#ifdef __cplusplus
}
#endif

#endif /* UWB_OOB_PROTOCOL_H_ */
