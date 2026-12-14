/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

/**
 * @file  app_wifi_data_path.c
 * @brief tt DATA traffic of the AT-over-SPI link: uplink push and downlink
 *        reassembly, per ameba-rtos at_cmd/atcmd_spi_protocol.md.
 *
 * uplink:   SKTSENDRAW -> ">>>" -> push exactly <total> bytes -> the command's
 *           OK / "ERROR: <n>". No "<<<": the slave has it commented out (spec 5.1).
 * downlink: "[$][SKT][DATA][<link>][<len>]:<binary>" arrives as a STREAM, so
 *           header and body routinely straddle frames and are reassembled here.
 */

#if defined(CONFIG_WIFI_8711_CMD)

#include <string.h>
#include "trace.h"
#include "app_wifi_data_path.h"
#include "app_spi_atcmd.h"      /* the AT engine: cur_cmd, hooks, raw frame TX  */
#include "app_spi_common.h"     /* the SPI frame router's data-filter seam      */
#include "spi_atcmd_bulk.h"     /* streaming TX task: arm / abort the push      */
#include "spi_file_upload.h"    /* where a reassembled data record goes         */

/* tt mode markers (spec 7.5). Matched in the raw byte stream, not as AT lines.
 * TT_END_STR is kept for firmware that re-enables it; this slave never sends it. */
#define TT_PROMPT_STR        ">>>"
#define TT_END_STR           "<<<"
#define TT_MARKER_LEN        3

/* Inbound data record tag. Body length comes from <len>, never a delimiter. */
#define SKT_DATA_TAG         "[$][SKT][DATA]"
#define SKT_DATA_TAG_LEN     14
#define SKT_TAG_MIN_LEN      3    /* "[$]": shortest tag prefix worth claiming */

/* Buffers a header that straddles frames. Longest real one is 27 bytes. */
#define SKT_HDR_BUF_SIZE     64

/* Upload control frame [0xAA][seq][len:2 LE][cmd:2][params]. Largest is
 * UPLOAD_FILE with a 256-byte path, so a bigger length means a lost sync. */
#define TCP_FRAME_SYNC       0xAA
#define TCP_FRAME_PREFIX_LEN 4
#define TCP_FRAME_BUF_SIZE   512

/*============================================================================*
 *                          Uplink: the tt data phase
 *============================================================================*/

/* How far the data phase has got. pushed: one push per command, so a stray '>'
 * cannot restart it. ended: the tt phase is over, so a late frame cannot re-arm. */
static bool s_dataph_pushed;
static bool s_dataph_ended;

/**
 * @brief The ">>>" prompt: the slave now reads everything as payload, so the
 *        bytes may go out. Sending any earlier parses as AT lines.
 */
static void dataph_on_prompt(void)
{
    s_dataph_pushed = true;
    APP_PRINT_INFO0("[wifi] tt: '>>>' prompt seen, pushing payload");

    /* Offloaded to the TX task: we run on the wifi_8711 task, which holds the RX
     * slot the ring needs to trigger the next TX, so inline would deadlock. */
    uint32_t stream_to_ms = 0;
    if (spi_atcmd_bulk_on_prompt(&stream_to_ms))
    {
        app_spi_atcmd_rearm_timeout(stream_to_ms);
        return;
    }

    /* A single small frame (an upload START/END EVT): safe inline. */
    uint16_t       len  = 0;
    const uint8_t *data = app_spi_atcmd_dataph_payload(&len);
    if (data != NULL && len > 0)
    {
        app_spi_atcmd_send_raw_frame(data, len);
    }
}

/**
 * @brief The "<<<" marker: the slave LEFT tt mode, so stop pushing at once or
 *        the rest desyncs the link. The command stays open, its OK follows.
 * @note  Dead path on this slave (spec 5.1): kept for firmware that re-enables
 *        the marker, where it is the only early warning of an abnormal tt exit.
 */
static void dataph_on_end(void)
{
    if (s_dataph_ended)
    {
        return;
    }
    s_dataph_ended = true;
    APP_PRINT_INFO0("[wifi] tt: '<<<' seen, stop pushing");
    spi_atcmd_bulk_abort_push();
}

/**
 * @brief Leave the data phase. Called from ONE place, the engine's cmd-close, so
 *        no ending (line / timeout / send fail / reset) leaves a push armed.
 */
static void dataph_exit(void)
{
    /* Command ended mid-push (ERROR: 2 socket fail, ERROR: 4 tt timeout, or our
     * own timeout): stop it, or it streams on into a slave back in AT mode.
     * This is the ONLY such signal - the slave sends no "<<<" (spec 5.1). */
    if (s_dataph_pushed && !s_dataph_ended && spi_atcmd_bulk_push_running())
    {
        APP_PRINT_WARN0("[wifi] tt: command closed mid-push, aborting");
        spi_atcmd_bulk_abort_push();
    }

    s_dataph_pushed = false;
    s_dataph_ended  = false;
    spi_atcmd_bulk_disarm();
}

/**
 * @brief Consume the tt markers before the engine cuts the bytes into lines.
 * @note  Text after a marker is kept: the OK can share the frame.
 *
 * @param p_buf  the engine's line buffer.
 * @param p_cnt  its byte count, lowered by whatever was consumed.
 */
static void dataph_raw_rx(uint8_t *p_buf, uint16_t *p_cnt)
{
    /* Only SENDRAW has a data phase; elsewhere '>' is ordinary reply text. */
    if (app_spi_atcmd_cur_cmd() != ATCMD_SENDRAW)
    {
        return;
    }

    uint16_t rd = 0;   /* read cursor  */
    uint16_t wr = 0;   /* write cursor: bytes kept for the line parser */

    while (rd < *p_cnt)
    {
        if (rd + TT_MARKER_LEN <= *p_cnt)
        {
            if (!s_dataph_pushed &&
                memcmp(&p_buf[rd], TT_PROMPT_STR, TT_MARKER_LEN) == 0)
            {
                rd += TT_MARKER_LEN;
                dataph_on_prompt();
                continue;
            }
            if (memcmp(&p_buf[rd], TT_END_STR, TT_MARKER_LEN) == 0)
            {
                rd += TT_MARKER_LEN;
                dataph_on_end();
                continue;
            }
        }
        p_buf[wr++] = p_buf[rd++];
    }

    *p_cnt = wr;
}

/**
 * @brief The engine closed the in-flight command's loop, however it ended.
 *
 * @param cmd           the command that ended, ATCMD_NUM if none was.
 * @param engine_reset  true on app_spi_atcmd_reset(): the session is gone.
 */
static uint16_t s_frame_len;   /* bytes held in s_frame, see tcp_frame_feed() */
static uint8_t  s_hdr_len;     /* see dataph_rx_filter() */
static uint32_t s_body_remain;

static void dataph_on_cmd_close(T_SPI_ATCMD_TYPE cmd, bool engine_reset)
{
    (void)cmd;

    dataph_exit();

    if (engine_reset)
    {
        /* Drop any half record too, or the next boot banner reads as body. */
        spi_atcmd_bulk_reset();
        s_frame_len   = 0;
        s_hdr_len     = 0;
        s_body_remain = 0;
    }
}

bool app_wifi_data_path_is_busy(void)
{
    /* From ">>>" until the command closes, the slave reads everything as payload. */
    return (s_dataph_pushed && !s_dataph_ended);
}

/*============================================================================*
 *                     Downlink: "[$][SKT][DATA]" reassembly
 *============================================================================*/

/* Stream state: a per-frame scanner silently drops data (spec 7.3), since both
 * header and body straddle frames. hdr holds a partial header; body_remain > 0
 * means mid-record, where whole frames are body. */
static uint8_t  s_hdr[SKT_HDR_BUF_SIZE];

/**
 * @brief "This frame is mine", asked by the router before it classifies.
 * @note  A 16K record would otherwise be swallowed by the bulk RX tap.
 */
static bool dataph_rx_claim(const uint8_t *payload, uint16_t len)
{
    if (s_body_remain > 0 || s_hdr_len > 0)
    {
        return true;
    }

    /* AT text may precede the tag in one frame. A tag cut at the tail counts
     * from "[$]" on, so a lone '[' ending a raw bulk frame is not claimed. */
    for (uint16_t i = 0; i + SKT_TAG_MIN_LEN <= len; i++)
    {
        uint16_t cmp = (uint16_t)(len - i);
        if (cmp > SKT_DATA_TAG_LEN) { cmp = SKT_DATA_TAG_LEN; }
        if (payload[i] == '[' && memcmp(&payload[i], SKT_DATA_TAG, cmp) == 0)
        {
            return true;
        }
    }
    return false;
}

/**
 * @brief Try to read a complete record header out of @p buf. Grammar is all
 *        ASCII: TAG "[" <link> "]" "[" <len> "]" ":" then the body.
 *
 * @param buf      candidate bytes, starting at the tag.
 * @param len      how many are available.
 * @param p_used   on a complete header, its length in bytes.
 * @param p_body   on a complete header, the declared body length.
 * @return  1 complete, 0 incomplete (need more bytes), -1 not a header.
 */
static int skt_parse_header(const uint8_t *buf, uint16_t len,
                            uint16_t *p_used, uint32_t *p_body)
{
    uint16_t pos = 0;

    /* The tag itself; a prefix of it is still "incomplete", not "no". */
    uint16_t cmp = (len < SKT_DATA_TAG_LEN) ? len : SKT_DATA_TAG_LEN;
    if (memcmp(buf, SKT_DATA_TAG, cmp) != 0)
    {
        return -1;
    }
    if (len < SKT_DATA_TAG_LEN)
    {
        return 0;
    }
    pos = SKT_DATA_TAG_LEN;

    /* "[<link>]" - the id is not used here, the upload path tracks one link. */
    if (pos >= len) { return 0; }
    if (buf[pos] != '[') { return -1; }
    pos++;
    while (pos < len && buf[pos] != ']') { pos++; }
    if (pos >= len) { return 0; }
    pos++;

    /* "[<len>]" - decimal digits, at least one. */
    if (pos >= len) { return 0; }
    if (buf[pos] != '[') { return -1; }
    pos++;

    uint32_t body = 0;
    uint16_t digits = 0;
    while (pos < len && buf[pos] >= '0' && buf[pos] <= '9')
    {
        body = body * 10 + (uint32_t)(buf[pos] - '0');
        pos++;
        digits++;
        if (digits > 6) { return -1; }   /* absurd length: not a header */
    }
    if (pos >= len) { return 0; }
    if (buf[pos] != ']' || digits == 0) { return -1; }
    pos++;

    /* ":" then the body. */
    if (pos >= len) { return 0; }
    if (buf[pos] != ':') { return -1; }
    pos++;

    *p_used = pos;
    *p_body = body;
    return 1;
}

/* Reassembles control frames: TCP may split one across records or pack
 * several into one, and spi_file_upload_on_tcp_rx() wants exactly one. */
static uint8_t s_frame[TCP_FRAME_BUF_SIZE];

static void tcp_frame_feed(const uint8_t *buf, uint16_t len)
{
    while (len > 0)
    {
        /* Resync: a frame can only start on the sync byte. */
        if (s_frame_len == 0 && buf[0] != TCP_FRAME_SYNC)
        {
            buf++;
            len--;
            continue;
        }

        uint16_t total = TCP_FRAME_PREFIX_LEN;
        if (s_frame_len >= TCP_FRAME_PREFIX_LEN)
        {
            uint16_t inner = (uint16_t)(s_frame[2] | (s_frame[3] << 8));
            total = (uint16_t)(TCP_FRAME_PREFIX_LEN + inner);
            if (inner < 2 || total > TCP_FRAME_BUF_SIZE)
            {
                APP_PRINT_WARN1("[wifi] tcp frame bad len %u, resync", inner);
                s_frame_len = 0;
                continue;
            }
        }

        uint16_t take = (uint16_t)(total - s_frame_len);
        if (take > len) { take = len; }
        memcpy(&s_frame[s_frame_len], buf, take);
        s_frame_len += take;
        buf         += take;
        len         -= take;

        if (s_frame_len > TCP_FRAME_PREFIX_LEN && s_frame_len == total)
        {
            spi_file_upload_on_tcp_rx(s_frame, s_frame_len);
            s_frame_len = 0;
        }
    }
}

/**
 * @brief Consume up to @p len body bytes of the record in progress.
 * @return how many were consumed.
 */
static uint16_t skt_consume_body(const uint8_t *buf, uint16_t len)
{
    uint16_t take = (s_body_remain < len) ? (uint16_t)s_body_remain : len;

    if (take > 0)
    {
        tcp_frame_feed(buf, take);
        s_body_remain -= take;
    }

    if (s_body_remain == 0)
    {
        APP_PRINT_INFO0("[wifi] skt data record complete");
    }
    return take;
}

/**
 * @brief Split each frame payload into data records and AT text.
 * @note  Before the line parser: a body may contain 0x0A, cut as a line.
 */
static void dataph_rx_filter(const uint8_t *payload, uint16_t len)
{
    uint16_t pos = 0;

    while (pos < len)
    {
        /* 1. Mid-record: everything available is body until <len> is met. */
        if (s_body_remain > 0)
        {
            pos += skt_consume_body(&payload[pos], (uint16_t)(len - pos));
            continue;
        }

        /* 2. Finishing a header that straddled into this frame. */
        if (s_hdr_len > 0)
        {
            uint16_t want = (uint16_t)(sizeof(s_hdr) - s_hdr_len);
            uint16_t avail = (uint16_t)(len - pos);
            if (want > avail) { want = avail; }
            memcpy(&s_hdr[s_hdr_len], &payload[pos], want);
            uint16_t hdr_total = (uint16_t)(s_hdr_len + want);

            uint16_t used = 0;
            uint32_t body = 0;
            int      rc   = skt_parse_header(s_hdr, hdr_total, &used, &body);

            if (rc == 1)
            {
                /* Complete: drop the header and resume just after it. */
                pos += (uint16_t)(used - s_hdr_len);
                s_hdr_len     = 0;
                s_body_remain = body;
                APP_PRINT_INFO1("[wifi] skt data record: %u bytes", body);
                continue;
            }
            if (rc == 0 && hdr_total < sizeof(s_hdr))
            {
                /* Still incomplete and there is room: wait for the next frame. */
                s_hdr_len = (uint8_t)hdr_total;
                return;
            }

            /* Not a header: the held bytes are AT text, so re-scan. */
            app_spi_at_text_forward(s_hdr, s_hdr_len);
            s_hdr_len = 0;
            continue;
        }

        /* 3. Line mode: forward text up to the next record tag. */
        uint16_t tag = pos;
        while (tag < len && payload[tag] != '[') { tag++; }

        if (tag > pos)
        {
            app_spi_at_text_forward(&payload[pos], (uint16_t)(tag - pos));
            pos = tag;
            continue;
        }
        if (tag >= len)
        {
            return;
        }

        /* A '[' - the start of a record, or just text containing a bracket. */
        uint16_t used = 0;
        uint32_t body = 0;
        int      rc   = skt_parse_header(&payload[pos], (uint16_t)(len - pos),
                                         &used, &body);

        if (rc == 1)
        {
            pos          += used;
            s_body_remain = body;
            APP_PRINT_INFO1("[wifi] skt data record: %u bytes", body);
            continue;
        }
        if (rc == 0)
        {
            /* Truncated header: hold the tail and resume on the next frame. */
            uint16_t hold = (uint16_t)(len - pos);
            if (hold <= sizeof(s_hdr))
            {
                memcpy(s_hdr, &payload[pos], hold);
                s_hdr_len = (uint8_t)hold;
                return;
            }
            /* Too long to be a header at all: treat it as text. */
        }

        /* Just text: forward the '[' so the scan cannot stall on it. */
        app_spi_at_text_forward(&payload[pos], 1);
        pos++;
    }
}

/*============================================================================*
 *                                Lifecycle
 *============================================================================*/

void app_wifi_data_path_init(void)
{
    s_dataph_pushed = false;
    s_dataph_ended  = false;
    s_hdr_len       = 0;
    s_body_remain   = 0;
    s_frame_len     = 0;

    /* Uplink: the tt markers and the close-of-loop notification. */
    app_spi_atcmd_set_data_hooks(dataph_raw_rx, dataph_on_cmd_close);

    /* Downlink: claim the inbound stream ahead of the AT line parser. */
    app_spi_rx_set_data_filter(dataph_rx_filter, dataph_rx_claim);

    /* The TX task that streams the payload after ">>>": we fire the push. */
    spi_atcmd_bulk_init();

    APP_PRINT_INFO0("[wifi] data path attached (tt uplink + skt downlink)");
}

#endif /* CONFIG_WIFI_8711_CMD */
