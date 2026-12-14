/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#if CONFIG_REALTEK_APP_AI_RECORD

/*============================================================================*
 *                              Header Files
 *============================================================================*/

#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include "trace.h"
#include "app_main.h"
#include "app_cfg.h"
#include "app_timer.h"
#include "gap.h"
#include "gap_conn_le.h"
#include "app_fs_if.h"
#include "fs_if.h"
#include "app_ai_record_protocol.h"
#include "app_ai_record_service.h"
#include "app_ai_record_file_trans.h"
#include "app_bt_policy_api.h"
#if CONFIG_REALTEK_APP_RTC_CALENDAR_SUPPORT
#include "app_ai_record_rtc.h"
#endif
#include "app_dlps.h"
#include "pm.h"
#include "clk_mgr.h"

/*============================================================================*
 *                              Tunables
 *============================================================================*/

#define AI_REC_PROTOCOL_VERSION         1

#define AI_REC_BREDR_FIXED_MTU          512

/** @brief Spec ATT MTU floor (BLE 4.0 default before MTU exchange). */
#define AI_REC_MTU_SPEC_MIN             23

/** @brief ATT opcode-and-handle overhead added by the BLE stack. */
#define ATT_HEADER_SIZE                 3

/** @brief Minimum upload MTU, ensuring at least 32 audio bytes per chunk.
 *  Payload = MTU - ATT_HEADER_SIZE - AI_REC_UPLOAD_HDR_TOTAL. */
#define AI_REC_MIN_USEFUL_MTU           (AI_REC_UPLOAD_HDR_TOTAL + ATT_HEADER_SIZE + 32)

/** @brief Watchdog: abort if no data activity for this long during
 *         a transfer. */
#define AI_REC_TRANS_WATCHDOG_MS        10000

/** @brief Live tail-follow poll cadence while caught up and waiting for
 *         the recorder to append more audio. Slower than the active
 *         streaming rate to avoid busy-spinning on an idle window. */
#define AI_REC_LIVE_POLL_INTERVAL_MS    500

/** @brief CRC pre-compute scratch (must be even-length so chunked XOR
 *         pair-alignment matches a single-pass result). */
#define AI_REC_CRC_SCRATCH_BYTES        512

/*============================================================================*
 *                              Types
 *============================================================================*/

typedef enum
{
    AI_REC_TIMER_POLL              = 0x00,
    AI_REC_TIMER_TRANS_WATCHDOG    = 0x01,
} T_AI_REC_TRANS_TIMER;

typedef struct
{
    T_AI_REC_TRANS_STATE state;

    T_FILE_HANDLE       *fs_handle;
    uint32_t             file_total_length;  /**< whole file size (incl. start_offset) */
    uint32_t             start_offset;       /**< resume base */
    uint32_t             cur_offset;         /**< absolute offset of NEXT byte to send */
    uint16_t             local_seq;
    uint16_t             whole_file_crc;     /**< pre-computed in OPEN */
    T_AI_REC_FILE_FORMAT file_format;
    uint32_t             file_create_ts;     /**< unix epoch, 0=unknown */

    uint32_t             host_max_chunk;     /**< Tool-requested max chunk bytes */
    uint16_t             chunk_payload_max;  /**< effective audio bytes / chunk */

    uint8_t             *p_chunk_buf;        /**< whole notify packet incl. headers */
    uint16_t             chunk_buf_size;     /**< == MTU */

    bool                 is_recording;

    /* Empty when idle; used to reject unsafe same-file fixed uploads. */
    char                 active_record_filename[AI_REC_FILENAME_MAX + 1];

    /* Keep a private name after active_record_filename clears so live-tail
     * can reopen and drain the finalized file. */
    bool                 live_mode;            /**< this upload follows a growing file */
    bool                 recording_finalized;  /**< writer stopped; size is now final */
    char                 live_filename[AI_REC_FILENAME_MAX + 1];  /**< reopen target */

    /* Require CMD_QUERY_INFO on each BLE session before upload. */
    bool                 query_info_received;
} T_AI_REC_TRANS_DB;

/*============================================================================*
 *                              Variables
 *============================================================================*/

static T_AI_REC_TRANS_DB ai_rec_trans = {0};

static uint8_t timer_id_poll           = 0;
static uint8_t timer_id_trans_watchdog = 0;
static uint8_t ai_rec_trans_timer_id   = 0;

/* CPU and SPIC0 performance request for upload. */
static T_CLK_USER_HANDLE clk_mgr_upload_handle = NULL;


/*============================================================================*
 *                              Forward decls
 *============================================================================*/

static void ai_rec_trans_send_simple_resp(uint16_t evt_id, uint8_t result);
static void ai_rec_trans_send_upload_error(T_AI_REC_UPLOAD_ERR err);
static uint16_t ai_rec_trans_get_mtu(void);
static void ai_rec_trans_close_and_reset(T_AI_REC_TRANS_STATE final_state);
static void ai_rec_trans_arm_watchdog(void);
static void ai_rec_trans_disarm_watchdog(void);
static void ai_rec_trans_arm_timer_ms(uint32_t interval_ms);
static bool ai_rec_live_reopen_refresh(void);
static void ai_rec_trans_send_batch(void);
static void ai_rec_trans_scan_pump(void);
static void ai_rec_trans_timeout_cb(uint8_t timer_evt, uint16_t param);
static void ai_rec_trans_handle_event_ack(uint8_t *p, uint16_t plen);

/* Called when a record-transfer GATT notification completes. */
void ai_rec_trans_notify_send_complete(uint16_t service_id);

/*============================================================================*
 *                              CRC helpers (pair-XOR; spec uses CRC16)
 *============================================================================*/

/**
 * @brief Update the pair-XOR checksum used by file and chunk CRC fields.
 *
 * Chunk boundaries must be even except for the final chunk; the fixed,
 * even scratch size preserves equivalence with a single pass.
 */
static uint16_t ai_rec_crc16_step(uint16_t prev, const uint8_t *buf, uint32_t len)
{
    uint16_t cs = prev;
    const uint16_t *p16 = (const uint16_t *)buf;
    for (uint32_t i = 0; i < len / 2; ++i)
    {
        cs ^= p16[i];
    }
    if (len & 1)
    {
        cs ^= ((uint16_t)buf[len - 1]) << 8;
    }
    return cs;
}

/** @brief Final swap to big-endian for on-wire transport. */
static inline uint16_t ai_rec_crc16_finalize(uint16_t cs)
{
    return ((cs & 0xff) << 8) | ((cs & 0xff00) >> 8);
}

/** @brief One-pass per-chunk CRC for outbound data frames. */
static uint16_t ai_rec_crc16_chunk(const uint8_t *buf, uint32_t length)
{
    return ai_rec_crc16_finalize(ai_rec_crc16_step(0, buf, length));
}

/**
 * @brief Compute the whole-file CRC and seek to seek_to_after.
 * @param handle Open file handle.
 * @param seek_to_after File position restored after the CRC pass.
 * @param out_crc Receives the finalized CRC.
 * @return false on allocation, read, or seek failure.
 */
static bool ai_rec_compute_whole_file_crc(T_FILE_HANDLE *handle,
                                          uint32_t       seek_to_after,
                                          uint16_t      *out_crc)
{
    if (handle == NULL || out_crc == NULL)
    {
        return false;
    }

    uint8_t *scratch = malloc(AI_REC_CRC_SCRATCH_BYTES);
    if (scratch == NULL)
    {
        APP_PRINT_ERROR0("ai_rec_compute_whole_file_crc: malloc fail");
        return false;
    }

    if (app_fs_seek(handle, 0) != 0)
    {
        free(scratch);
        return false;
    }

    uint16_t cs = 0;
    while (true)
    {
        int rd = app_fs_read(handle, scratch, AI_REC_CRC_SCRATCH_BYTES);
        if (rd < 0)
        {
            free(scratch);
            return false;
        }
        if (rd == 0)
        {
            break;
        }
        cs = ai_rec_crc16_step(cs, scratch, (uint32_t)rd);
        if ((uint32_t)rd < AI_REC_CRC_SCRATCH_BYTES)
        {
            /* Confirm EOF with the next read. */
        }
    }

    free(scratch);

    *out_crc = ai_rec_crc16_finalize(cs);

    /* Restore the caller's streaming position. */
    if (app_fs_seek(handle, seek_to_after) != 0)
    {
        return false;
    }
    return true;
}

/*============================================================================*
 *                              Push-rate auto-tuning  (PHY + MTU aware)
 *============================================================================*/

/** @brief Sustainable LL packets/sec by PHY (251-byte payload, with ACK+IFS). */
#define AI_REC_LL_PER_SEC_1M            400
#define AI_REC_LL_PER_SEC_2M            900

/** @brief LE LL data PDU max payload (BLE 4.2+ DLE). */
#define AI_REC_LL_MAX_PAYLOAD           251
#define AI_REC_L2CAP_HDR_LEN            4

/** @brief Push-rate utilisation target: leave 10 % headroom for retx/jitter. */
#define AI_REC_PUSH_UTIL_PCT            90

/** @brief Bounds for push timing and burst size. */
#define AI_REC_PUSH_INTERVAL_MIN_MS     2
#define AI_REC_PUSH_INTERVAL_MAX_MS     50
#define AI_REC_PUSH_BURST_MIN           1
#define AI_REC_PUSH_BURST_MAX           8

/** @brief Log MTU-based payload capacity; LE credits control pacing. */
static void ai_rec_trans_log_throughput_est(void)
{
    uint16_t mtu = ai_rec_trans_get_mtu();
    uint16_t per_pkt = (mtu > (uint16_t)(AI_REC_UPLOAD_HDR_TOTAL + ATT_HEADER_SIZE)) ?
                       (uint16_t)((mtu - ATT_HEADER_SIZE) - AI_REC_UPLOAD_HDR_TOTAL) : 0;
    APP_PRINT_INFO2("throughput: mtu=%d payload/chunk=%d",
                    mtu, per_pkt);
}

/*============================================================================*
 *                              Notify helpers
 *============================================================================*/

/**
 * @brief Resolve the active link's ATT MTU.
 *
 * Defaults to the specification floor. LE values are accepted only at or
 * above that floor; BR/EDR uses the configured fixed MTU.
 */
static uint16_t ai_rec_trans_get_mtu(void)
{
    T_AI_RECORD_PROTOCOL_LINK link;
    uint16_t mtu = AI_REC_MTU_SPEC_MIN;

    if (!app_ai_record_protocol_get_link(&link))
    {
        return mtu;
    }

    if (link.chann_type == GAP_CHANN_TYPE_LE_ATT ||
        link.chann_type == GAP_CHANN_TYPE_LE_ECFC)
    {
        uint16_t got = 0;
        le_get_conn_param(GAP_PARAM_CONN_MTU_SIZE, &got, link.conn_id);

        if (got >= AI_REC_MTU_SPEC_MIN)
        {
            mtu = got;
            APP_PRINT_INFO2("get_mtu: LE conn_id=%d mtu=%d",
                            link.conn_id, mtu);
        }
        else
        {
            APP_PRINT_WARN2("get_mtu: le_get_conn_param returned bad mtu=%d "
                            "(conn_id=%d); fallback to spec floor 23",
                            got, link.conn_id);
        }
    }
    else if (link.chann_type == GAP_CHANN_TYPE_BREDR_ATT ||
             link.chann_type == GAP_CHANN_TYPE_BREDR_ECFC)
    {
        mtu = AI_REC_BREDR_FIXED_MTU;
        APP_PRINT_INFO1("get_mtu: BR/EDR fixed mtu=%d (TODO: query stack)",
                        mtu);
    }
    else
    {
        APP_PRINT_WARN1("get_mtu: chann_type=%d is neither LE nor BR/EDR; "
                        "returning spec floor 23",
                        link.chann_type);
    }

    /* Never return a sub-specification MTU. */
    if (mtu < AI_REC_MTU_SPEC_MIN)
    {
        mtu = AI_REC_MTU_SPEC_MIN;
    }
    return mtu;
}

/** @brief [evt_id(2)][result(1)] for auxiliary cmds. */
static void ai_rec_trans_send_simple_resp(uint16_t evt_id, uint8_t result)
{
    uint8_t b = result;
    app_ai_record_protocol_send_event(evt_id, &b, 1);
}

/** @brief Send EVT_UPLOAD_FILE Flag=0xFE error frame. */
static void ai_rec_trans_send_upload_error(T_AI_REC_UPLOAD_ERR err)
{
    uint8_t body[2];
    body[0] = (uint8_t)UPLOAD_FLAG_ERROR;
    body[1] = (uint8_t)err;
    app_ai_record_protocol_send_event(EVT_UPLOAD_FILE, body, sizeof(body));
}

/** @brief Send EVT_UPLOAD_FILE Flag=0x00 start frame.
 *
 *         Layout (Byte0..Byte11): flag, crc(2), total_len(4),
 *                                 format(1), timestamp(4) = 12 bytes
 */
static void ai_rec_trans_send_upload_start(uint16_t crc, uint32_t total_len,
                                           uint8_t format, uint32_t timestamp)
{
    uint8_t body[12];
    body[0]  = (uint8_t)UPLOAD_FLAG_START;
    body[1]  = (uint8_t)(crc & 0xFF);
    body[2]  = (uint8_t)((crc >> 8) & 0xFF);
    body[3]  = (uint8_t)(total_len & 0xFF);
    body[4]  = (uint8_t)((total_len >> 8) & 0xFF);
    body[5]  = (uint8_t)((total_len >> 16) & 0xFF);
    body[6]  = (uint8_t)((total_len >> 24) & 0xFF);
    body[7]  = format;
    body[8]  = (uint8_t)(timestamp & 0xFF);
    body[9]  = (uint8_t)((timestamp >> 8) & 0xFF);
    body[10] = (uint8_t)((timestamp >> 16) & 0xFF);
    body[11] = (uint8_t)((timestamp >> 24) & 0xFF);
    app_ai_record_protocol_send_event(EVT_UPLOAD_FILE, body, sizeof(body));
}

/*============================================================================*
 *                              File scan  (spec V4.1 x9)
 *
 *  A first pass counts entries for START; the credit-gated second pass emits
 *  all entries and END. batch_cap is advisory and does not truncate results.
 *============================================================================*/

static T_AI_REC_FILE_FORMAT ai_rec_format_from_name(const char *name);

/** @brief Map CMD_SCAN_FILES filter type byte to a list_files extension. */
static const char *ai_rec_scan_filter_to_ext(uint8_t filter_type)
{
    switch ((T_AI_REC_FILE_FORMAT)filter_type)
    {
    case AI_REC_FORMAT_MP3:
        return ".mp3";
    case AI_REC_FORMAT_MP4:
        return ".mp4";
    case AI_REC_FORMAT_RTK:
        return ".rtk";
    case AI_REC_FORMAT_AAC:
        return ".aac";
    case AI_REC_FORMAT_FLAC:
        return ".flac";
    case AI_REC_FORMAT_OPUS:
        return ".opus";
    case AI_REC_FORMAT_TXT:
        return ".txt";
    case AI_REC_FORMAT_DAT:
        return ".dat";
    case AI_REC_FORMAT_BIN:
        return ".bin";
    default:
        return NULL;   /* AI_REC_FORMAT_ALL or unsupported */
    }
}

/** @brief EVT_SCAN_FILES Flag=0x00 start frame. Body: [flag][total(4)]. */
static bool ai_rec_trans_send_scan_start(uint32_t total)
{
    uint8_t body[5];
    body[0] = (uint8_t)SCAN_FLAG_START;
    body[1] = (uint8_t)(total & 0xFF);
    body[2] = (uint8_t)((total >> 8) & 0xFF);
    body[3] = (uint8_t)((total >> 16) & 0xFF);
    body[4] = (uint8_t)((total >> 24) & 0xFF);
    return app_ai_record_protocol_send_event(EVT_SCAN_FILES, body, sizeof(body));
}

/** @brief EVT_SCAN_FILES Flag=0x02 end frame. Body: [flag][delivered(4)]. */
static bool ai_rec_trans_send_scan_end(uint32_t delivered)
{
    uint8_t body[5];
    body[0] = (uint8_t)SCAN_FLAG_END;
    body[1] = (uint8_t)(delivered & 0xFF);
    body[2] = (uint8_t)((delivered >> 8) & 0xFF);
    body[3] = (uint8_t)((delivered >> 16) & 0xFF);
    body[4] = (uint8_t)((delivered >> 24) & 0xFF);
    return app_ai_record_protocol_send_event(EVT_SCAN_FILES, body, sizeof(body));
}

/** @brief EVT_SCAN_FILES Flag=0xFE error frame. */
static void ai_rec_trans_send_scan_error(T_AI_REC_SCAN_ERR err)
{
    uint8_t body[2];
    body[0] = (uint8_t)SCAN_FLAG_ERROR;
    body[1] = (uint8_t)err;
    app_ai_record_protocol_send_event(EVT_SCAN_FILES, body, sizeof(body));
}

/**
 * @brief Send an EVT_SCAN_FILES entry frame.
 *
 * Body, with multibyte fields little-endian:
 * [flag(1)][idx(2)][format(1)][storage(1)][size(4)][modify_ts(4)]
 * [crc16(2)][name_len(2)][name(N)]. modify_ts and crc16 are zero if unknown.
 */
static bool ai_rec_trans_send_scan_entry(uint16_t idx, uint8_t format,
                                         uint8_t storage, uint32_t size,
                                         uint32_t modify_ts, uint16_t crc16,
                                         const char *filename)
{
    uint16_t name_len = (uint16_t)strlen(filename);
    if (name_len > AI_REC_FILENAME_MAX)
    {
        name_len = AI_REC_FILENAME_MAX;
    }

    uint16_t body_len = 1 + 2 + 1 + 1 + 4 + 4 + 2 + 2 + name_len;
    uint8_t *body = malloc(body_len);
    if (body == NULL)
    {
        APP_PRINT_ERROR1("scan_entry: malloc fail len=%d", body_len);
        return false;
    }

    uint8_t *q = body;
    *q++ = (uint8_t)SCAN_FLAG_ENTRY;
    *q++ = (uint8_t)(idx & 0xFF);
    *q++ = (uint8_t)((idx >> 8) & 0xFF);
    *q++ = format;
    *q++ = storage;
    *q++ = (uint8_t)(size & 0xFF);
    *q++ = (uint8_t)((size >> 8) & 0xFF);
    *q++ = (uint8_t)((size >> 16) & 0xFF);
    *q++ = (uint8_t)((size >> 24) & 0xFF);
    *q++ = (uint8_t)(modify_ts & 0xFF);
    *q++ = (uint8_t)((modify_ts >> 8) & 0xFF);
    *q++ = (uint8_t)((modify_ts >> 16) & 0xFF);
    *q++ = (uint8_t)((modify_ts >> 24) & 0xFF);
    *q++ = (uint8_t)(crc16 & 0xFF);
    *q++ = (uint8_t)((crc16 >> 8) & 0xFF);
    *q++ = (uint8_t)(name_len & 0xFF);
    *q++ = (uint8_t)((name_len >> 8) & 0xFF);
    memcpy(q, filename, name_len);

    bool ret = app_ai_record_protocol_send_event(EVT_SCAN_FILES, body, body_len);
    free(body);
    return ret;
}

typedef struct
{
    uint32_t count;
} T_AI_REC_SCAN_COUNT_CTX;

typedef struct
{
    uint32_t skip;          /* leading matches to skip (already delivered) */
    uint32_t seen;          /* matches walked so far this pass */
    uint16_t cur_idx;       /* absolute index for the next entry */
    uint16_t max_emit;      /* entries to emit this pass */
    uint32_t emitted;       /* entries emitted this pass */
    uint8_t  storage_byte;  /* placed in each entry's storage field */
    bool     send_failed;   /* set when a notify failed (GATT tx full) */
} T_AI_REC_SCAN_EMIT_CTX;

/* Scan and upload are mutually exclusive because they share notifications
 * and LE credits. */
static struct
{
    bool        active;
    bool        start_sent;
    const char *ext;        /* string literal from filter_to_ext (stable), NULL=ALL */
    uint32_t    total;      /* pass-1 count, reported in START */
    uint16_t    cap;        /* entries to deliver == total match count (== total) */
    uint16_t    emitted;    /* entries delivered so far */
} s_scan;

static bool ai_rec_scan_count_cb(const char *filename, uint32_t filesize, void *ctx)
{
    T_AI_REC_SCAN_COUNT_CTX *c = (T_AI_REC_SCAN_COUNT_CTX *)ctx;
    (void)filename;
    (void)filesize;
    c->count++;
    return true;
}

static bool ai_rec_scan_emit_cb(const char *filename, uint32_t filesize, void *ctx)
{
    T_AI_REC_SCAN_EMIT_CTX *c = (T_AI_REC_SCAN_EMIT_CTX *)ctx;

    if (c->seen++ < c->skip)
    {
        return true;
    }
    if (c->emitted >= c->max_emit)
    {
        return false;  /* this pass full - stop walking */
    }
    uint8_t fmt = (uint8_t)ai_rec_format_from_name(filename);
    if (!ai_rec_trans_send_scan_entry(c->cur_idx, fmt, c->storage_byte,
                                      filesize, 0 /* ts unknown */,
                                      0 /* crc16 not pre-computed */,
                                      filename))
    {
        /* GATT tx full: stop; this idx is retried on the next pump. */
        c->send_failed = true;
        return false;
    }
    c->cur_idx++;
    c->emitted++;
    return true;
}

/** @brief Start a credit-gated CMD_SCAN_FILES response. */
static void ai_rec_trans_handle_scan_files(uint8_t *p, uint16_t plen)
{
    if (plen < 3)
    {
        ai_rec_trans_send_scan_error(SCAN_ERR_PERMISSION_DENIED);
        return;
    }

    if (ai_rec_trans.state != AI_REC_TRANS_IDLE || s_scan.active)
    {
        APP_PRINT_WARN2("scan_files: busy (state=%d scan=%d)",
                        ai_rec_trans.state, s_scan.active);
        ai_rec_trans_send_scan_error(SCAN_ERR_PERMISSION_DENIED);
        return;
    }

    uint8_t filter_type = p[0];
    uint8_t storage     = p[1];
    uint8_t batch_cap   = p[2];

    APP_PRINT_INFO3("scan_files: filter=0x%02x storage=0x%02x batch=%d",
                    filter_type, storage, batch_cap);

    /* This firmware exposes SD storage only. */
    if (storage == SCAN_STORAGE_FLASH)
    {
        ai_rec_trans_send_scan_error(SCAN_ERR_STORAGE_NOT_MOUNTED);
        return;
    }
    if (storage != SCAN_STORAGE_ALL && storage != SCAN_STORAGE_SD)
    {
        ai_rec_trans_send_scan_error(SCAN_ERR_PERMISSION_DENIED);
        return;
    }

    /* ALL and unsupported filters enumerate every file. */
    const char *ext = ai_rec_scan_filter_to_ext(filter_type);

    /* Count matches for START. */
    T_AI_REC_SCAN_COUNT_CTX ccnt = {0};
    app_fs_if_list_files(ext, ai_rec_scan_count_cb, &ccnt);

    (void)batch_cap;
    uint32_t n_deliver = ccnt.count;
    if (n_deliver > AI_REC_SCAN_MAX_BATCH)
    {
        n_deliver = AI_REC_SCAN_MAX_BATCH;
    }
    uint16_t cap = (uint16_t)n_deliver;

    /* Start the credit-gated scan session. */
    memset(&s_scan, 0, sizeof(s_scan));
    s_scan.active     = true;
    s_scan.start_sent = false;
    s_scan.ext        = ext;
    s_scan.total      = n_deliver;   /* == cap => START.total == END.delivered */
    s_scan.cap        = cap;
    s_scan.emitted    = 0;

    ai_rec_trans_arm_watchdog();
    ai_rec_trans_scan_pump();
}

/**
 * @brief Send scan frames allowed by current LE credits.
 *
 * Send completion resumes the pump; failed frames retain their position for
 * retry, preserving START / ENTRY x N / END order.
 */
static void ai_rec_trans_scan_pump(void)
{
    if (!s_scan.active)
    {
        return;
    }

    uint8_t credits = 0;
    le_get_gap_param(GAP_PARAM_LE_REMAIN_CREDITS, &credits);

    if (!s_scan.start_sent)
    {
        if (credits == 0)
        {
            return;
        }
        if (!ai_rec_trans_send_scan_start(s_scan.total))
        {
            return;
        }
        s_scan.start_sent = true;
        credits--;
        ai_rec_trans_arm_watchdog();
    }

    if (s_scan.emitted < s_scan.cap && credits > 0)
    {
        uint16_t want = (uint16_t)(s_scan.cap - s_scan.emitted);
        if (want > credits)
        {
            want = credits;
        }
        T_AI_REC_SCAN_EMIT_CTX cemit = {0};
        cemit.skip         = s_scan.emitted;
        cemit.cur_idx      = s_scan.emitted;
        cemit.max_emit     = want;
        cemit.storage_byte = (uint8_t)SCAN_STORAGE_SD;

        app_fs_if_list_files(s_scan.ext, ai_rec_scan_emit_cb, &cemit);

        s_scan.emitted = (uint16_t)(s_scan.emitted + cemit.emitted);
        credits        = (uint8_t)(credits - cemit.emitted);

        if (cemit.send_failed)
        {
            return;
        }
    }

    if (s_scan.emitted >= s_scan.cap)
    {
        if (credits == 0)
        {
            return;
        }
        if (!ai_rec_trans_send_scan_end(s_scan.emitted))
        {
            return;
        }
        s_scan.active = false;
        ai_rec_trans_disarm_watchdog();
    }
}

/*============================================================================*
 *                              CMD_EVENT_ACK  (0x0000)
 *
 *  Payload: [ack_evt_id(2, LE)][result(1)]. No response is sent; short
 *  payloads are ignored.
 *============================================================================*/

static void ai_rec_trans_handle_event_ack(uint8_t *p, uint16_t plen)
{
    uint16_t ack_evt_id = 0;
    uint8_t  result     = 0;

    if (plen >= 3)
    {
        ack_evt_id = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
        result     = p[2];
    }

    APP_PRINT_INFO3("event_ack: evt_id=0x%04x result=0x%02x plen=%d",
                    ack_evt_id, result, plen);
}


static void ai_rec_trans_fill_device_info(T_QUERY_INFO_EVT *info)
{
    if (info == NULL)
    {
        return;
    }
    memset(info, 0, sizeof(*info));

    uint16_t mtu = ai_rec_trans_get_mtu();
    uint16_t per_pkt = 0;
    if (mtu > AI_REC_UPLOAD_HDR_TOTAL)
    {
        per_pkt = (uint16_t)((mtu - ATT_HEADER_SIZE) - AI_REC_UPLOAD_HDR_TOTAL);
    }

    info->packet_size       = per_pkt;
    info->buffer_check_size = (uint16_t)(per_pkt * 3);   /* hint: 3 packets worth */
    info->protocol_ver      = AI_REC_PROTOCOL_VER_V41;
    info->mode              = 0x00;                       /* single-bud, no RWS */
    info->ic_type           = IC_TYPE_REC_PEN;
    info->song_format_type  = QUERY_FMT_OPUS;             /* recorder writes .opus */
    info->transport_cap     = QUERY_TRANSPORT_CAP_BLE | QUERY_TRANSPORT_CAP_WIFI;   /* BLE + WiFi */
    info->active_transport  = QUERY_TRANSPORT_CAP_BLE |
                              QUERY_TRANSPORT_CAP_WIFI;   /* BLE + WiFi active */
}

/** @brief Send the 32-byte EVT_QUERY_INFO device snapshot. */
static void ai_rec_trans_handle_query_info(uint8_t *p, uint16_t plen)
{
    (void)p;
    (void)plen;   /* CMD_QUERY_INFO has no parameters */

    T_QUERY_INFO_EVT info;
    ai_rec_trans_fill_device_info(&info);

    APP_PRINT_INFO5("query_info: pkt=%d buf_chk=%d ver=%d cap=0x%02x active=%d",
                    info.packet_size, info.buffer_check_size,
                    info.protocol_ver, info.transport_cap, info.active_transport);

    app_ai_record_protocol_send_event(EVT_QUERY_INFO,
                                      (uint8_t *)&info, sizeof(info));

    ai_rec_trans.query_info_received = true;
}



/*============================================================================*
 *                              Upload flow - open / cleanup
 *============================================================================*/

static void ai_rec_trans_close_and_reset(T_AI_REC_TRANS_STATE final_state)
{
    if (clk_mgr_upload_handle)
    {
        clk_mgr_set_normal_performance(clk_mgr_upload_handle);
    }

    if (ai_rec_trans.fs_handle)
    {
        app_fs_close_file(ai_rec_trans.fs_handle);
        ai_rec_trans.fs_handle = NULL;
    }
    if (ai_rec_trans.p_chunk_buf)
    {
        free(ai_rec_trans.p_chunk_buf);
        ai_rec_trans.p_chunk_buf = NULL;
    }
    ai_rec_trans.chunk_buf_size    = 0;
    ai_rec_trans.file_total_length = 0;
    ai_rec_trans.start_offset      = 0;
    ai_rec_trans.cur_offset        = 0;
    ai_rec_trans.local_seq         = 0;
    ai_rec_trans.whole_file_crc    = 0;
    ai_rec_trans.host_max_chunk    = 0;
    ai_rec_trans.chunk_payload_max = 0;
    ai_rec_trans.file_format       = AI_REC_FORMAT_ALL;     /* sentinel: no file loaded */
    ai_rec_trans.file_create_ts    = 0;
    ai_rec_trans.live_mode           = false;
    ai_rec_trans.recording_finalized = false;
    ai_rec_trans.live_filename[0]    = '\0';
    ai_rec_trans.state = final_state;

    /* Single exit for done/cancel/error/session close: drop the fast CI. */
    app_ai_record_protocol_conn_param_request(AI_REC_CONN_REQ_BLE_XFER, false);

    ai_rec_trans_disarm_watchdog();

    ai_rec_trans.state = AI_REC_TRANS_IDLE;

    app_dlps_enable(APP_DLPS_ENTER_CHECK_INIT);
}

/** @brief Infer file format from suffix, defaulting to OPUS. */
static T_AI_REC_FILE_FORMAT ai_rec_format_from_name(const char *name)
{
    size_t n = strlen(name);
    if (n >= 5 && strcmp(name + n - 5, ".opus") == 0)
    {
        return AI_REC_FORMAT_OPUS;
    }
    if (n >= 4 && strcmp(name + n - 4, ".mp3")  == 0)
    {
        return AI_REC_FORMAT_MP3;
    }
    if (n >= 4 && strcmp(name + n - 4, ".mp4")  == 0)
    {
        return AI_REC_FORMAT_MP4;
    }
    if (n >= 4 && strcmp(name + n - 4, ".rtk")  == 0)
    {
        return AI_REC_FORMAT_RTK;
    }
    if (n >= 4 && strcmp(name + n - 4, ".aac")  == 0)
    {
        return AI_REC_FORMAT_AAC;
    }
    if (n >= 5 && strcmp(name + n - 5, ".flac") == 0)
    {
        return AI_REC_FORMAT_FLAC;
    }
    if (n >= 4 && strcmp(name + n - 4, ".txt")  == 0)
    {
        return AI_REC_FORMAT_TXT;
    }
    if (n >= 4 && strcmp(name + n - 4, ".dat")  == 0)
    {
        return AI_REC_FORMAT_DAT;
    }
    if (n >= 4 && strcmp(name + n - 4, ".bin")  == 0)
    {
        return AI_REC_FORMAT_BIN;
    }
    return AI_REC_FORMAT_OPUS;
}

#if CONFIG_REALTEK_APP_RTC_CALENDAR_SUPPORT
/** @brief Return a Unix timestamp, or zero when unavailable. */
static uint32_t ai_rec_get_now_unix_ts(void)
{
    T_UTC_TIME utc;
    app_ai_record_rtc_get_utc_time(&utc);
    /* RTC conversion is unavailable; zero denotes an unknown timestamp. */
    if (utc.year < 1970)
    {
        return 0;
    }
    return 0;
}
#else
static uint32_t ai_rec_get_now_unix_ts(void)
{
    return 0;
}
#endif


/**
 * @brief Validate CMD_UPLOAD_FILE, open the file, and start streaming.
 *
 * Request payload:
 * [transport(1)][name_len(2, LE)][name(N)][start_offset(4, LE)]
 * [max_chunk(4, LE)]. Failures send UPLOAD_FLAG_ERROR.
 */
static void ai_rec_trans_handle_upload_file(uint8_t *p, uint16_t plen)
{
    if (ai_rec_trans.state != AI_REC_TRANS_IDLE || s_scan.active)
    {
        APP_PRINT_WARN2("upload_file: busy (state=%d scan=%d)",
                        ai_rec_trans.state, s_scan.active);
        ai_rec_trans_send_upload_error(UPLOAD_ERR_PERMISSION);
        return;
    }

    if (!ai_rec_trans.query_info_received)
    {
        APP_PRINT_ERROR0("upload_file: refused, host must issue "
                         "CMD_QUERY_INFO first");
        ai_rec_trans_send_upload_error(UPLOAD_ERR_PERMISSION);
        return;
    }

    if (ai_rec_trans.is_recording)
    {
        APP_PRINT_INFO0("upload_file: starting while recording is active "
                        "(concurrent operation supported)");
    }

    if (!app_ai_record_protocol_notify_enabled())
    {
        APP_PRINT_WARN0("upload_file: notify not enabled");
        ai_rec_trans_send_upload_error(UPLOAD_ERR_TRANSPORT);
        return;
    }

    /* Minimum payload includes a one-byte filename. */
    if (plen < 12)
    {
        ai_rec_trans_send_upload_error(UPLOAD_ERR_PERMISSION);
        return;
    }

    uint8_t transport_raw = p[0];
    bool    live_req      = (transport_raw & UPLOAD_TRANSPORT_LIVE_FLAG) != 0;
    uint8_t transport     = (uint8_t)(transport_raw & ~UPLOAD_TRANSPORT_LIVE_FLAG);

    /* This path accepts current-channel or BLE; WiFi uses its TCP handler. */
    if (transport != UPLOAD_TRANSPORT_CURRENT && transport != UPLOAD_TRANSPORT_BLE)
    {
        APP_PRINT_WARN1("upload_file: unsupported transport 0x%02x", transport);
        ai_rec_trans_send_upload_error(UPLOAD_ERR_TRANSPORT);
        return;
    }

    uint16_t name_len = (uint16_t)p[1] | ((uint16_t)p[2] << 8);
    if (name_len == 0 || name_len > AI_REC_FILENAME_MAX ||
        plen < (uint16_t)(3 + name_len + 4 + 4))
    {
        ai_rec_trans_send_upload_error(UPLOAD_ERR_PERMISSION);
        return;
    }

    char fname[AI_REC_FILENAME_MAX + 1];
    memcpy(fname, p + 3, name_len);
    fname[name_len] = '\0';

    /* Live-tail requires the active recording. A fixed upload of that file is
     * unsafe and refused. is_recording excludes stale registered names. */
    bool name_is_active = (ai_rec_trans.is_recording &&
                           ai_rec_trans.active_record_filename[0] != '\0' &&
                           strcmp(fname, ai_rec_trans.active_record_filename) == 0);

    if (live_req)
    {
        if (!name_is_active)
        {
            APP_PRINT_WARN1("upload_file: LIVE requested but %s is not the "
                            "active recording", TRACE_STRING(fname));
            ai_rec_trans_send_upload_error(UPLOAD_ERR_PERMISSION);
            return;
        }
    }
    else
    {
        if (name_is_active)
        {
            APP_PRINT_WARN1("upload_file: refused, %s is being recorded "
                            "(use LIVE)", TRACE_STRING(fname));
            ai_rec_trans_send_upload_error(UPLOAD_ERR_PERMISSION);
            return;
        }
    }

    uint32_t start_off = ((uint32_t)p[3 + name_len + 0])
                         | ((uint32_t)p[3 + name_len + 1] << 8)
                         | ((uint32_t)p[3 + name_len + 2] << 16)
                         | ((uint32_t)p[3 + name_len + 3] << 24);
    uint32_t host_max  = ((uint32_t)p[3 + name_len + 4])
                         | ((uint32_t)p[3 + name_len + 5] << 8)
                         | ((uint32_t)p[3 + name_len + 6] << 16)
                         | ((uint32_t)p[3 + name_len + 7] << 24);

    APP_PRINT_INFO4("upload_file: name=%s start_off=%d max=%d transport=%d",
                    TRACE_STRING(fname), start_off, host_max, transport);

    ai_rec_trans.state = AI_REC_TRANS_OPEN;

    ai_rec_trans.fs_handle = app_fs_open_file(fname, FS_O_READ);
    if (ai_rec_trans.fs_handle == NULL)
    {
        APP_PRINT_ERROR1("upload_file: open fail, name=%s", TRACE_STRING(fname));
        ai_rec_trans_send_upload_error(UPLOAD_ERR_FILE_NOT_FOUND);
        ai_rec_trans.state = AI_REC_TRANS_IDLE;
        return;
    }

    uint32_t total_len = app_fs_size(ai_rec_trans.fs_handle);
    if (start_off > total_len)
    {
        APP_PRINT_ERROR2("upload_file: start_off %d > size %d", start_off, total_len);
        ai_rec_trans_send_upload_error(UPLOAD_ERR_PERMISSION);
        app_fs_close_file(ai_rec_trans.fs_handle);
        ai_rec_trans.fs_handle = NULL;
        ai_rec_trans.state = AI_REC_TRANS_IDLE;
        return;
    }

    uint16_t whole_crc = 0;
    if (live_req)
    {
        if (app_fs_seek(ai_rec_trans.fs_handle, start_off) != 0)
        {
            ai_rec_trans_send_upload_error(UPLOAD_ERR_READ_ERROR);
            app_fs_close_file(ai_rec_trans.fs_handle);
            ai_rec_trans.fs_handle = NULL;
            ai_rec_trans.state = AI_REC_TRANS_IDLE;
            return;
        }
    }
    else if (!ai_rec_compute_whole_file_crc(ai_rec_trans.fs_handle, start_off, &whole_crc))
    {
        ai_rec_trans_send_upload_error(UPLOAD_ERR_READ_ERROR);
        app_fs_close_file(ai_rec_trans.fs_handle);
        ai_rec_trans.fs_handle = NULL;
        ai_rec_trans.state = AI_REC_TRANS_IDLE;
        return;
    }

    uint16_t mtu = ai_rec_trans_get_mtu();
    if (mtu < AI_REC_MIN_USEFUL_MTU)
    {
        APP_PRINT_ERROR2("upload_file: MTU %d < min useful %d, abort",
                         mtu, (int)AI_REC_MIN_USEFUL_MTU);
        ai_rec_trans_send_upload_error(UPLOAD_ERR_TRANSPORT);
        app_fs_close_file(ai_rec_trans.fs_handle);
        ai_rec_trans.fs_handle = NULL;
        ai_rec_trans.state = AI_REC_TRANS_IDLE;
        return;
    }
    uint16_t mtu_payload = (uint16_t)((mtu - ATT_HEADER_SIZE) - AI_REC_UPLOAD_HDR_TOTAL);
    uint16_t eff_payload = mtu_payload;
    if (host_max > 0 && host_max <= eff_payload)
    {
        eff_payload = (uint16_t)host_max;
    }

    ai_rec_trans.p_chunk_buf = malloc(mtu);
    if (ai_rec_trans.p_chunk_buf == NULL)
    {
        ai_rec_trans_send_upload_error(UPLOAD_ERR_PERMISSION);
        app_fs_close_file(ai_rec_trans.fs_handle);
        ai_rec_trans.fs_handle = NULL;
        ai_rec_trans.state = AI_REC_TRANS_IDLE;
        return;
    }

    ai_rec_trans.chunk_buf_size    = mtu;
    ai_rec_trans.file_total_length = total_len;
    ai_rec_trans.start_offset      = start_off;
    ai_rec_trans.cur_offset        = start_off;
    ai_rec_trans.local_seq         = 0;
    ai_rec_trans.whole_file_crc    = whole_crc;
    ai_rec_trans.host_max_chunk    = host_max;
    ai_rec_trans.chunk_payload_max = eff_payload;
    ai_rec_trans.file_format       = ai_rec_format_from_name(fname);
    ai_rec_trans.file_create_ts    = ai_rec_get_now_unix_ts();
    ai_rec_trans.live_mode           = live_req;
    ai_rec_trans.recording_finalized = false;
    if (live_req)
    {
        memcpy(ai_rec_trans.live_filename, fname, name_len);
        ai_rec_trans.live_filename[name_len] = '\0';
    }
    else
    {
        ai_rec_trans.live_filename[0] = '\0';
    }

    app_dlps_disable(APP_DLPS_ENTER_CHECK_INIT);

    if (clk_mgr_upload_handle)
    {
        clk_mgr_set_high_performance(clk_mgr_upload_handle);
    }

    /* Not awaited: LE credits pace sending until the new CI takes effect. */
    app_ai_record_protocol_conn_param_request(AI_REC_CONN_REQ_BLE_XFER, true);

    ai_rec_trans_log_throughput_est();

    if (live_req)
    {
        ai_rec_trans_send_upload_start(0x0000, 0xFFFFFFFF,
                                       (uint8_t)ai_rec_trans.file_format,
                                       ai_rec_trans.file_create_ts);
    }
    else
    {
        ai_rec_trans_send_upload_start(whole_crc, total_len,
                                       (uint8_t)ai_rec_trans.file_format,
                                       ai_rec_trans.file_create_ts);
    }

    ai_rec_trans.state = AI_REC_TRANS_TRANSFERRING;
    ai_rec_trans_arm_watchdog();
    ai_rec_trans_send_batch();

    APP_PRINT_INFO4("upload_file OPEN ok: total=%d resume=%d crc=0x%04x mtu_pl=%d",
                    total_len, start_off, whole_crc, eff_payload);
}

/** @brief Cancel an upload and acknowledge with result 0x01. */
static void ai_rec_trans_handle_upload_cancel(uint8_t *p, uint16_t plen)
{
    uint8_t reason = (plen >= 1) ? p[0] : 0;
    APP_PRINT_INFO2("upload_cancel: reason=0x%02x state=%d",
                    reason, ai_rec_trans.state);

    if (ai_rec_trans.state == AI_REC_TRANS_TRANSFERRING ||
        ai_rec_trans.state == AI_REC_TRANS_OPEN ||
        ai_rec_trans.state == AI_REC_TRANS_VERIFY)
    {
        ai_rec_trans_close_and_reset(AI_REC_TRANS_CANCELED);
    }
    /* The protocol defines only success (0x01) here. */
    ai_rec_trans_send_simple_resp(EVT_UPLOAD_CANCEL, 0x01);
}

/*============================================================================*
 *                              Upload streaming
 *============================================================================*/

/**
 * @brief Reopen a live file and seek to the next unsent byte.
 *
 * FATFS read handles retain their open-time size, so reopening observes writer
 * growth. Preserving cur_offset prevents gaps or duplicates.
 * @return false after reporting and resetting on open or seek failure.
 */
static bool ai_rec_live_reopen_refresh(void)
{
    if (ai_rec_trans.fs_handle)
    {
        app_fs_close_file(ai_rec_trans.fs_handle);
        ai_rec_trans.fs_handle = NULL;
    }

    ai_rec_trans.fs_handle = app_fs_open_file(ai_rec_trans.live_filename, FS_O_READ);
    if (ai_rec_trans.fs_handle == NULL)
    {
        APP_PRINT_ERROR1("live_reopen: open fail %s",
                         TRACE_STRING(ai_rec_trans.live_filename));
        ai_rec_trans_send_upload_error(UPLOAD_ERR_READ_ERROR);
        ai_rec_trans_close_and_reset(AI_REC_TRANS_ERROR);
        return false;
    }

    if (app_fs_seek(ai_rec_trans.fs_handle, ai_rec_trans.cur_offset) != 0)
    {
        APP_PRINT_ERROR1("live_reopen: seek fail off=%d", ai_rec_trans.cur_offset);
        ai_rec_trans_send_upload_error(UPLOAD_ERR_READ_ERROR);
        ai_rec_trans_close_and_reset(AI_REC_TRANS_ERROR);
        return false;
    }

    ai_rec_trans.file_total_length = app_fs_size(ai_rec_trans.fs_handle);
    return true;
}

/**
 * @brief Build and send one continue or end frame.
 *
 * Body: [flag(1)][seq(2)][crc(2)][offset(4)][len(2)][data...].
 * @return false when no further immediate send is possible.
 */
static bool ai_rec_trans_send_one_chunk(void)
{
    if (ai_rec_trans.fs_handle == NULL || ai_rec_trans.p_chunk_buf == NULL)
    {
        return false;
    }

    uint32_t remain = ai_rec_trans.file_total_length - ai_rec_trans.cur_offset;
    if (remain == 0)
    {
        if (ai_rec_trans.live_mode && !ai_rec_trans.recording_finalized)
        {
            /* Caught up to active recording; poll slowly for appended data. */
            ai_rec_trans_arm_watchdog();
            ai_rec_trans_arm_timer_ms(AI_REC_LIVE_POLL_INTERVAL_MS);
            return false;
        }
        if (!ai_rec_trans.live_mode)
        {
            return false;
        }
        /* Finalized live streams close with a zero-length END frame. */
    }

    uint16_t want = (remain > ai_rec_trans.chunk_payload_max) ?
                    ai_rec_trans.chunk_payload_max : (uint16_t)remain;
    bool is_last = ai_rec_trans.live_mode
                   ? (ai_rec_trans.recording_finalized &&
                      (ai_rec_trans.cur_offset + want) == ai_rec_trans.file_total_length)
                   : ((ai_rec_trans.cur_offset + want) == ai_rec_trans.file_total_length);

    uint8_t *p           = ai_rec_trans.p_chunk_buf;
    uint8_t *frame       = p + AI_REC_NOTIFY_HDR_LEN;
    uint8_t *p_data_area = p + AI_REC_UPLOAD_HDR_TOTAL;

    if (want > 0)
    {
        int rd = app_fs_read(ai_rec_trans.fs_handle, p_data_area, want);
        if (rd < 0 || (uint16_t)rd != want)
        {
            APP_PRINT_ERROR2("send_one_chunk: read err want=%d got=%d", want, rd);
            ai_rec_trans_send_upload_error(UPLOAD_ERR_READ_ERROR);
            ai_rec_trans_close_and_reset(AI_REC_TRANS_ERROR);
            return false;
        }
    }

    /* Outer header; LENGTH covers op_code, chunk header, and data. */
    uint16_t length = (uint16_t)(PKT_OP_CODE_LEN + AI_REC_UPLOAD_FRAME_HDR_LEN + want);
    p[0] = PKT_SINC_WORD;
    p[1] = app_ai_record_protocol_next_seq();
    p[2] = (uint8_t)(length & 0xFF);
    p[3] = (uint8_t)((length >> 8) & 0xFF);

    p[4] = (uint8_t)(EVT_UPLOAD_FILE & 0xFF);
    p[5] = (uint8_t)((EVT_UPLOAD_FILE >> 8) & 0xFF);

    frame[0] = is_last ? (uint8_t)UPLOAD_FLAG_END : (uint8_t)UPLOAD_FLAG_CONTINUE;

    frame[1] = (uint8_t)(ai_rec_trans.local_seq & 0xFF);
    frame[2] = (uint8_t)((ai_rec_trans.local_seq >> 8) & 0xFF);

    uint16_t crc = ai_rec_crc16_chunk(p_data_area, want);
    frame[3] = (uint8_t)(crc & 0xFF);
    frame[4] = (uint8_t)((crc >> 8) & 0xFF);

    uint32_t off = ai_rec_trans.cur_offset;
    frame[5] = (uint8_t)(off & 0xFF);
    frame[6] = (uint8_t)((off >> 8) & 0xFF);
    frame[7] = (uint8_t)((off >> 16) & 0xFF);
    frame[8] = (uint8_t)((off >> 24) & 0xFF);

    frame[9]  = (uint8_t)(want & 0xFF);
    frame[10] = (uint8_t)((want >> 8) & 0xFF);

    /* Upload packets have no outer checksum trailer. */
    uint16_t total = (uint16_t)(PKT_HEADER_LEN + length);   /* = 4 + length = 17 + want */
    bool ok = app_ai_record_protocol_send_packet(p, total);
    if (!ok)
    {
        APP_PRINT_WARN2("send_one_chunk: GATT TX full, seq=%d off=%lu dropped",
                        ai_rec_trans.local_seq, off);
        /* Preserve sequence and offset so the identical chunk is retried. */
        return false;
    }

    ai_rec_trans.local_seq++;
    ai_rec_trans.cur_offset += want;

    if (is_last)
    {
        APP_PRINT_INFO2("upload EOF: total=%d crc=0x%04x",
                        ai_rec_trans.file_total_length,
                        ai_rec_trans.whole_file_crc);
        ai_rec_trans.state = AI_REC_TRANS_VERIFY;
        ai_rec_trans_close_and_reset(AI_REC_TRANS_DONE);
        return false;
    }
    return true;
}

/**
 * @brief Send chunks permitted by current LE credits.
 *
 * Credit gating prevents reads when the controller queue is full. Send
 * completion replenishes credits and resumes sending; lack of completion
 * leaves the watchdog to abort the stalled transfer.
 */
static void ai_rec_trans_send_batch(void)
{
    T_AI_RECORD_PROTOCOL_LINK link;
    if (ai_rec_trans.state != AI_REC_TRANS_TRANSFERRING ||
        !app_ai_record_protocol_get_link(&link))
    {
        return;
    }

    /* Refresh a drained live-tail window. */
    if (ai_rec_trans.live_mode &&
        ai_rec_trans.cur_offset >= ai_rec_trans.file_total_length)
    {
        if (!ai_rec_live_reopen_refresh())
        {
            return;
        }
    }

    /* Zero credits means the controller queue is full; wait for completion
     * rather than risk a silently dropped notification. */
    uint8_t credits = 0;
    le_get_gap_param(GAP_PARAM_LE_REMAIN_CREDITS, &credits);

    if (credits == 0)
    {
        return;
    }

    /* Fill available credits with forward-only chunks; send completion
     * replenishes the pipeline. */
    bool progress = false;

    for (uint8_t i = 0; i < credits; i++)
    {
        if (ai_rec_trans_send_one_chunk())
        {
            progress = true;
        }
    }

    if (progress)
    {
        ai_rec_trans_arm_watchdog();
    }
}

/*============================================================================*
 *                        Send-Complete Notification
 *============================================================================*/
void ai_rec_trans_notify_send_complete(uint16_t service_id)
{
    if (service_id != rt_srv_id_local)
    {
        return;
    }

    if (ai_rec_trans.state == AI_REC_TRANS_TRANSFERRING)
    {
        ai_rec_trans_arm_watchdog();
        ai_rec_trans_send_batch();
    }
    else if (s_scan.active)
    {
        ai_rec_trans_arm_watchdog();
        ai_rec_trans_scan_pump();
    }
}

/*============================================================================*
 *                              Timers
 *============================================================================*/

static void ai_rec_trans_arm_timer_ms(uint32_t interval_ms)
{
    app_stop_timer(&timer_id_poll);
    app_start_timer(&timer_id_poll, "ai_rec_poll",
                    ai_rec_trans_timer_id, AI_REC_TIMER_POLL, 0, false,
                    interval_ms);
}

static void ai_rec_trans_arm_watchdog(void)
{
    app_stop_timer(&timer_id_trans_watchdog);
    app_start_timer(&timer_id_trans_watchdog, "ai_rec_wd",
                    ai_rec_trans_timer_id, AI_REC_TIMER_TRANS_WATCHDOG, 0, false,
                    AI_REC_TRANS_WATCHDOG_MS);
}

static void ai_rec_trans_disarm_watchdog(void)
{
    app_stop_timer(&timer_id_trans_watchdog);
}

static void ai_rec_trans_timeout_cb(uint8_t timer_evt, uint16_t param)
{
    switch (timer_evt)
    {
    case AI_REC_TIMER_POLL:
        app_stop_timer(&timer_id_poll);
        ai_rec_trans_send_batch();
        break;

    case AI_REC_TIMER_TRANS_WATCHDOG:
        APP_PRINT_WARN0("ai_rec_trans: watchdog fired, abort");
        app_stop_timer(&timer_id_trans_watchdog);
        if (s_scan.active)
        {
            /* Close a started scan best-effort, then release the session. */
            if (s_scan.start_sent)
            {
                ai_rec_trans_send_scan_end(s_scan.emitted);
            }
            s_scan.active = false;
        }
        else if (ai_rec_trans.state == AI_REC_TRANS_TRANSFERRING ||
                 ai_rec_trans.state == AI_REC_TRANS_OPEN ||
                 ai_rec_trans.state == AI_REC_TRANS_VERIFY)
        {
            ai_rec_trans_send_upload_error(UPLOAD_ERR_TRANSPORT);
            ai_rec_trans_close_and_reset(AI_REC_TRANS_ERROR);
        }
        break;

    default:
        break;
    }
}

/*============================================================================*
 *                              Command Dispatcher
 *============================================================================*/

T_APP_RESULT app_ai_record_file_trans_handle_cmd(uint16_t cmd_id, uint8_t *p, uint16_t plen)
{
    APP_PRINT_INFO3("cmd: id=0x%04x plen=%d state=%d",
                    cmd_id, plen, ai_rec_trans.state);

    /* Host activity keeps an active transfer alive. */
    if (ai_rec_trans.state == AI_REC_TRANS_TRANSFERRING ||
        ai_rec_trans.state == AI_REC_TRANS_OPEN)
    {
        ai_rec_trans_arm_watchdog();
    }

    switch (cmd_id)
    {
    case CMD_EVENT_ACK:
        ai_rec_trans_handle_event_ack(p, plen);
        break;

    case CMD_QUERY_INFO:
        ai_rec_trans_handle_query_info(p, plen);
        break;

    case CMD_UPLOAD_FILE:
        app_bt_policy_enter_pairing_mode(false, false);
        ai_rec_trans_handle_upload_file(p, plen);
        break;

    case CMD_UPLOAD_CANCEL:
        app_bt_policy_enter_pairing_mode(false, true);
        ai_rec_trans_handle_upload_cancel(p, plen);
        break;

    case CMD_SCAN_FILES:
        ai_rec_trans_handle_scan_files(p, plen);
        break;

    default:
        APP_PRINT_WARN1("unknown cmd_id 0x%04x", cmd_id);
        break;
    }

    return APP_RESULT_SUCCESS;
}

/*============================================================================*
 *                              Public APIs
 *============================================================================*/

bool app_ai_record_file_trans_is_busy(void)
{
    return (ai_rec_trans.state == AI_REC_TRANS_TRANSFERRING ||
            ai_rec_trans.state == AI_REC_TRANS_OPEN ||
            ai_rec_trans.state == AI_REC_TRANS_VERIFY ||
            s_scan.active);
}

void app_ai_record_file_trans_cancel(void)
{
    if (app_ai_record_file_trans_is_busy())
    {
        ai_rec_trans_send_upload_error(UPLOAD_ERR_TRANSPORT);
        ai_rec_trans_close_and_reset(AI_REC_TRANS_CANCELED);
    }
}

void app_ai_record_file_trans_session_open(void)
{
    ai_rec_trans.query_info_received = false;
}

void app_ai_record_file_trans_session_close(void)
{
    ai_rec_trans.query_info_received = false;
    if (s_scan.active)
    {
        s_scan.active = false;
        ai_rec_trans_disarm_watchdog();
    }
    if (ai_rec_trans.state != AI_REC_TRANS_IDLE)
    {
        ai_rec_trans_close_and_reset(AI_REC_TRANS_CANCELED);
    }
}

void app_ai_record_file_trans_set_recording(bool recording)
{
    ai_rec_trans.is_recording = recording;

    /* Reopen after recording stops to drain final bytes and send END. */
    if (!recording && ai_rec_trans.live_mode &&
        ai_rec_trans.state == AI_REC_TRANS_TRANSFERRING)
    {
        ai_rec_trans.recording_finalized = true;
        ai_rec_trans_send_batch();
    }

    /* Recording and upload use independent FATFS handles and may coexist. */
    APP_PRINT_INFO2("set_recording=%d (transfer state=%d)",
                    recording, ai_rec_trans.state);
}

void app_ai_record_file_trans_set_active_record_file(const char *filename)
{
    if (filename == NULL || filename[0] == '\0')
    {
        ai_rec_trans.active_record_filename[0] = '\0';
        APP_PRINT_INFO0("active_record_file: cleared");
        return;
    }

    /* Match the protocol's maximum filename length. */
    size_t n = strlen(filename);
    if (n > AI_REC_FILENAME_MAX)
    {
        n = AI_REC_FILENAME_MAX;
    }
    memcpy(ai_rec_trans.active_record_filename, filename, n);
    ai_rec_trans.active_record_filename[n] = '\0';

    APP_PRINT_INFO1("active_record_file: %s",
                    TRACE_STRING(ai_rec_trans.active_record_filename));
}


void app_ai_record_file_trans_init(void)
{
    memset(&ai_rec_trans, 0, sizeof(ai_rec_trans));
    ai_rec_trans.state = AI_REC_TRANS_IDLE;

    if (ai_rec_trans_timer_id == 0)
    {
        app_timer_reg_cb(ai_rec_trans_timeout_cb, &ai_rec_trans_timer_id);
    }

    if (clk_mgr_upload_handle == NULL)
    {
        U_CLK_BITMAP bitmap;
        bitmap.data = BIT(T_CLK_TYPE_CPU) | BIT(T_CLK_TYPE_SPIC0);
        clk_mgr_upload_handle = clk_mgr_user_create("ai_rec_upload", bitmap);
    }

    APP_PRINT_INFO0("app_ai_record_file_trans_init: ok");
}

#endif /* CONFIG_REALTEK_APP_AI_RECORD */
