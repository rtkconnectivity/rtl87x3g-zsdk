/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#ifndef _APP_AI_RECORD_FILE_TRANS_H_
#define _APP_AI_RECORD_FILE_TRANS_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "profile_server_ext.h"
#include "app_ai_record_protocol.h"

/** @defgroup AI_RECORD_FILE_TRANS AI Record File Transfer (BLE-only)
  *
  * @brief File upload protocol (CMD_UPLOAD_FILE = 0x694).
  *
  * Wire format on Write 0xBA26 (host to Record_pen):
  *
  *     [cmd_id(2B, LE)] [payload ... ]
  *
  * Wire format on Notify 0xBA27 (Record_pen to host):
  *
  *     [evt_id(2B, LE)] [payload ... ]
  *
  * EVT_UPLOAD_FILE payloads begin with a UPLOAD_FLAG_* byte.
  * @{
  */

/*============================================================================*
 *                              Compile-time tunables
 *============================================================================*/

/** @brief Maximum filename length we accept. */
#define AI_REC_FILENAME_MAX                 64

/** @brief EVT_UPLOAD_FILE chunk frame header (inside parameters):
 *         flag(1) + seq(2) + crc(2) + offset(4) + len(2) = 11 bytes. */
#define AI_REC_UPLOAD_FRAME_HDR_LEN         (1 + 2 + 2 + 4 + 2)  /* 11 */

/** @brief Bytes before audio data: outer, op_code, and chunk headers. */
#define AI_REC_UPLOAD_HDR_TOTAL             (AI_REC_NOTIFY_HDR_LEN + \
                                             AI_REC_UPLOAD_FRAME_HDR_LEN)  /* 17 */

#define IC_TYPE_REC_PEN               0x13

/*============================================================================*
 *                              EVT_UPLOAD_FILE Flags
 *============================================================================*/

/** @brief First byte of every EVT_UPLOAD_FILE notify body. */
typedef enum
{
    UPLOAD_FLAG_START      = 0x00,  /**< followed by file info */
    UPLOAD_FLAG_CONTINUE   = 0x01,  /**< intermediate data chunk */
    UPLOAD_FLAG_END        = 0x02,  /**< final data chunk */
    UPLOAD_FLAG_ERROR      = 0xFE,  /**< followed by 1B error code */
} T_AI_REC_UPLOAD_FLAG;

/** @brief Error codes used in UPLOAD_FLAG_ERROR frames. */
typedef enum
{
    UPLOAD_ERR_FILE_NOT_FOUND  = 0x10,
    UPLOAD_ERR_READ_ERROR      = 0x11,
    UPLOAD_ERR_PERMISSION      = 0x12,  /**< busy / recording / not allowed */
    UPLOAD_ERR_TRANSPORT       = 0x13,
} T_AI_REC_UPLOAD_ERR;

/** @brief CMD_UPLOAD_FILE Byte0 transport selector. */
typedef enum
{
    UPLOAD_TRANSPORT_CURRENT = 0x00,
    UPLOAD_TRANSPORT_BLE     = 0x01,
    UPLOAD_TRANSPORT_SPP     = 0x02,
    UPLOAD_TRANSPORT_WIFI    = 0x03,
} T_AI_REC_UPLOAD_TRANSPORT;

/** @brief CMD_UPLOAD_FILE Byte0 live-tail modifier.
 *
 *  The device follows the active recording and sends UPLOAD_FLAG_END only
 *  after recording stops. The transport selector is the low seven bits.
 *  Live START uses total_len=0xFFFFFFFF and crc=0x0000; final size is
 *  END.offset + END.len. */
#define UPLOAD_TRANSPORT_LIVE_FLAG          0x80

/** @brief CMD_UPLOAD_CANCEL Byte0 reason. */
typedef enum
{
    UPLOAD_CANCEL_REASON_USER         = 0x01,
    UPLOAD_CANCEL_REASON_BUFFER_FULL  = 0x02,
    UPLOAD_CANCEL_REASON_VERIFY_FAIL  = 0x03,
} T_AI_REC_UPLOAD_CANCEL_REASON;

/*============================================================================*
 *                              CMD_SCAN_FILES Definitions  (spec V4.1 x9)
 *============================================================================*/

/** @brief First byte of every EVT_SCAN_FILES notify body. */
typedef enum
{
    SCAN_FLAG_START   = 0x00,
    SCAN_FLAG_ENTRY   = 0x01,
    SCAN_FLAG_END     = 0x02,
    SCAN_FLAG_ERROR   = 0xFE,
} T_AI_REC_SCAN_FLAG;

/** @brief CMD_SCAN_FILES Byte1 storage selector. */
typedef enum
{
    SCAN_STORAGE_ALL   = 0x00,
    SCAN_STORAGE_FLASH = 0x01,
    SCAN_STORAGE_SD    = 0x02,
} T_AI_REC_SCAN_STORAGE;

/** @brief Error codes used in EVT_SCAN_FILES Flag=0xFE frames. */
typedef enum
{
    SCAN_ERR_STORAGE_NOT_MOUNTED = 0x10,
    SCAN_ERR_PERMISSION_DENIED   = 0x11,
    SCAN_ERR_INTERNAL_ERROR      = 0x12,
} T_AI_REC_SCAN_ERR;

/** @brief CMD_SCAN_FILES Byte2 advisory value, retained for wire compatibility.
 *  Credit gating delivers the complete listing without batch truncation. */
#define AI_REC_SCAN_DEFAULT_BATCH           0xFF

/** @brief Scan-entry limit imposed by the 16-bit wire index.
 *  START.total uses the same limit so total equals delivered. */
#define AI_REC_SCAN_MAX_BATCH               0xFFFF

/** @brief Byte7 of UPLOAD_FLAG_START frame: file_format_t.
 *
 *  0xFF means no filter - all file types are supported.
 */
typedef enum
{
    AI_REC_FORMAT_MP3    = 0x00,
    AI_REC_FORMAT_MP4    = 0x01,
    AI_REC_FORMAT_RTK    = 0x02,
    AI_REC_FORMAT_AAC    = 0x03,
    AI_REC_FORMAT_FLAC   = 0x04,
    AI_REC_FORMAT_TXT    = 0x05,
    AI_REC_FORMAT_DAT    = 0x06,
    AI_REC_FORMAT_BIN    = 0x07,
    AI_REC_FORMAT_OPUS   = 0x08,
    AI_REC_FORMAT_ALL    = 0xFF,
} T_AI_REC_FILE_FORMAT;

/*============================================================================*
 *                              CMD/EVT_QUERY_INFO Definitions  (V4.1)
 *============================================================================*/

/** @brief Protocol version reported in EVT_QUERY_INFO. */
#define AI_REC_PROTOCOL_VER_V41             5

/** @brief EVT_QUERY_INFO Byte7 song_format_type bitmask. */
#define QUERY_FMT_AAC                       (1u << 0)
#define QUERY_FMT_MP3                       (1u << 1)
#define QUERY_FMT_FLAC                      (1u << 2)
#define QUERY_FMT_WAV                       (1u << 3)
#define QUERY_FMT_OPUS                      (1u << 4)

/** @brief EVT_QUERY_INFO Byte5 mode bitfield. */
#define QUERY_MODE_RWS_COUPLE               (1u << 0)  /**< 0=single, 1=couple */
#define QUERY_MODE_BUD_PRIMARY              (1u << 1)  /**< 0=secondary, 1=primary */

/** @brief EVT_QUERY_INFO Byte8 transport_cap bitmask (V4.1). */
#define QUERY_TRANSPORT_CAP_BLE             (1u << 0)
#define QUERY_TRANSPORT_CAP_SPP             (1u << 1)
#define QUERY_TRANSPORT_CAP_WIFI            (1u << 2)

/** @brief EVT_QUERY_INFO Byte9 active_transport (V4.1). */
typedef enum
{
    QUERY_ACTIVE_TRANSPORT_BLE  = 0x00,
    QUERY_ACTIVE_TRANSPORT_SPP  = 0x01,
    QUERY_ACTIVE_TRANSPORT_WIFI = 0x02,
} T_AI_REC_ACTIVE_TRANSPORT;

/** @brief EVT_QUERY_INFO payload (32 bytes, packed).
 *
 *  Byte 0..1   packet_size       - max audio bytes per upload chunk
 *  Byte 2..3   buffer_check_size - host-side flow-control hint
 *  Byte 4      protocol_ver      - 5 for V4.1
 *  Byte 5      mode              - RWS/role bits (Recording-pen always 0)
 *  Byte 6      ic_type           - IC_TYPE
 *  Byte 7      song_format_type  - bitmask (QUERY_FMT_*)
 *  Byte 8      transport_cap     - bitmask (V4.1)
 *  Byte 9      active_transport  - current channel (V4.1)
 *  Byte 10..31 reserved          - must be zero
 */
typedef struct
{
    uint16_t packet_size;
    uint16_t buffer_check_size;
    uint8_t  protocol_ver;
    uint8_t  mode;
    uint8_t  ic_type;
    uint8_t  song_format_type;
    uint8_t  transport_cap;
    uint8_t  active_transport;
    uint8_t  rsv[22];
} __attribute__((packed)) T_QUERY_INFO_EVT;

/*============================================================================*
 *                              State Machine
 *============================================================================*/

typedef enum
{
    AI_REC_TRANS_IDLE           = 0,
    AI_REC_TRANS_OPEN           = 1,  /**< file opened, CRC computing or done */
    AI_REC_TRANS_TRANSFERRING   = 2,  /**< streaming chunks */
    AI_REC_TRANS_VERIFY         = 3,  /**< end frame sent, awaiting host verdict */
    AI_REC_TRANS_DONE           = 4,
    AI_REC_TRANS_CANCELED       = 5,
    AI_REC_TRANS_ERROR          = 6,
} T_AI_REC_TRANS_STATE;

/*============================================================================*
 *                              Public APIs
 *============================================================================*/

/**
 * @brief Initialize timers and reset file-transfer state.
 */
void app_ai_record_file_trans_init(void);
void app_ai_record_file_trans_session_open(void);
void app_ai_record_file_trans_session_close(void);

/**
 * @brief Handle an unpacked file-transfer command.
 * @param cmd_id Command ID (for example CMD_QUERY_INFO or CMD_UPLOAD_FILE).
 * @param p Parameter payload after the 6-byte header.
 * @param plen Payload length in bytes.
 * @return APP_RESULT_SUCCESS unless GATT must signal a protocol error.
 */
T_APP_RESULT app_ai_record_file_trans_handle_cmd(uint16_t cmd_id, uint8_t *p, uint16_t plen);

/** @brief Return whether a file upload or scan is active. */
bool app_ai_record_file_trans_is_busy(void);

/** @brief Abort locally; safe when idle. */
void app_ai_record_file_trans_cancel(void);

/**
 * @brief Resume credit-gated sending after GATT send completion.
 *
 * Safe from any context and a no-op when idle.
 * @param service_id GATT service ID from the send-complete event.
 */
void ai_rec_trans_notify_send_complete(uint16_t service_id);

/**
 * @brief Register the file currently written by the recording pipeline.
 *
 * Same-file fixed uploads are refused; live-tail uploads use this name.
 * The name is copied. Pass NULL or an empty string to clear it.
 * @param filename Active recording filename, or NULL/empty to clear.
 */
void app_ai_record_file_trans_set_active_record_file(const char *filename);

/**
 * @brief Update recording status.
 *
 * Recording may run concurrently with upload. Stopping recording finalizes
 * an active live-tail transfer.
 * @param recording True while microphone recording is active.
 */
void app_ai_record_file_trans_set_recording(bool recording);

/** @} */ /* End of group AI_RECORD_FILE_TRANS */

#ifdef __cplusplus
}
#endif

#endif /* _APP_AI_RECORD_FILE_TRANS_H_ */
