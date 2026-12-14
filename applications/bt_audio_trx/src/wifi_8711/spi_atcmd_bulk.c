/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#include <string.h>
#include <stdio.h>
#include "trace.h"
#include "os_task.h"
#include "os_msg.h"
#include "app_timer.h"
#include "spi_atcmd_bulk.h"
#include "app_spi_atcmd.h"
#include "app_spi_api.h"
#include "app_spi_common.h"
#include "app_spi_sd_source.h"
#include "spi_file_upload.h"
#include "pm.h"              /* pm_cpu_freq_req/clear - boost AHB clock for the blast */

/*============================================================================*
 *                          Downlink RX byte tap
 *============================================================================*/

/* When enabled, every valid received frame's payload length is accumulated.
 * s_rx_frame_cnt is printed per frame (pkt # + size) in place of the payload
 * content, so a gap in the sequence flags a dropped/garbled SPI frame. */
static volatile bool     s_rx_count_en      = false;
static volatile uint32_t s_rx_payload_bytes = 0;
static volatile uint32_t s_rx_frame_cnt     = 0;

/* No AT response line is anywhere near this long, so a bigger frame is raw TCP
 * payload. Local on purpose: the parser's line buffer is the app's business. */
#define BULK_AT_LINE_MAX    1024

void app_spi_atcmd_rx_bytes_start(void)
{
    s_rx_payload_bytes = 0;
    s_rx_frame_cnt = 0;
    s_rx_count_en = true;
}

uint32_t app_spi_atcmd_rx_bytes_get(void)
{
    return s_rx_payload_bytes;
}

void app_spi_atcmd_rx_bytes_stop(void)
{
    s_rx_count_en = false;
}

bool spi_atcmd_bulk_rx_quiet(void)
{
    return s_rx_count_en;
}

/* Classify the frame by NATURE, not by the measurement window: a bulk downlink
 * frame is (a) any frame while the test window is open, OR (b) any frame too big
 * to be a single AT line. Such a frame carries raw TCP payload (no newline), so
 * it must never reach the AT line parser - that would only overflow rx_buf and
 * leak the raw bytes to the log as content. Small frames outside the window are
 * AT status/responses and fall through, so the slave's link state stays visible.
 * The byte sum is still only accumulated inside the window. */
bool spi_atcmd_bulk_rx_tap(uint16_t payload_len)
{
    if (!s_rx_count_en && payload_len <= BULK_AT_LINE_MAX)
    {
        return false;
    }

    if (s_rx_count_en) { s_rx_payload_bytes += payload_len; }
    s_rx_frame_cnt++;
    APP_PRINT_INFO2("[wifi] rx pkt #%u, size=%u", s_rx_frame_cnt, payload_len);
    return true;
}

/*============================================================================*
 *                     Streaming TX task (blast / bulk push)
 *============================================================================*/

#if SPI_TCP_TP_TX_TASK

/* The data phase of SKTSENDRAW is NOT pushed inline from the parser (which runs
 * on the wifi task and holds an RX slot the full-duplex ring needs to trigger
 * the next TX - inline would deadlock); the ">>>" prompt handler posts here and
 * this task generates and pushes the whole payload. */
typedef struct
{
    uint32_t total_bytes;   /* number of payload bytes to blast to the slave */
    bool     upload_bulk;   /* true: run spi_file_upload_bulk_push() instead of
                             * the ramp/SD blast. */
} T_TP_TX_MSG;

#define TP_TX_QUEUE_DEPTH       2
#define TP_TX_TASK_STACK_SIZE   2048
#define TP_TX_TASK_PRIORITY     1   /* < APP task (2/3) so APP preempts to drain RX */

/* A blast/bulk push outruns the table's 10s timeout, so the core re-arms with
 * 30s + ~0.5 Mbps for the payload, else we miss the terminal OK. */
#define TP_STREAM_TIMEOUT_MS(total)     (30000u + ((total) >> 6))

static void  *s_tp_tx_task    = NULL;
static void  *s_tp_tx_queue   = NULL;
static volatile bool     s_sendraw_stream = false;   /* this SENDRAW is a blast */
static volatile bool     s_sendraw_bulk   = false;   /* this SENDRAW is an upload */
static volatile uint32_t s_stream_total   = 0;       /* total payload bytes     */
/* Set by the data path on any early close of the SENDRAW loop (the slave's "<<<"
 * is disabled, spec 5.1); polled per frame by the push loops. */
static volatile bool     s_push_abort     = false;
/* A push is handed out and has not returned. Set on the app task before the
 * post, since the low-priority TX task may not run for a while. */
static volatile bool     s_push_pending   = false;

/* payload_len of the ramp frame currently resident in the single SRAM DMA
 * buffer. The 0..127 ramp payload is identical for every full-size frame, so
 * tp_tx_blast_frame() builds it once and reuses the resident buffer on the next
 * same-size frame instead of re-running the ~2.6ms byte-by-byte fill that
 * stalled SCK between frames. Reset to 0 at each blast start (the buffer may
 * have been overwritten by other SPI traffic between blasts). */
static uint16_t s_blast_built_len;

/* CPU/system-clock boost for the duration of a blast.
 *
 * The SPI1 SCK is sourced from PLL1 (200MHz / div2 = 100MHz, prescaler 2 =>
 * 50MHz) and is independent of the CPU clock. But the GDMA + AHB bus that feed
 * the 32-entry SPI FIFO run on the *system/CPU* clock, which the app pins at
 * 40MHz (F_APP_MULTI_CHANNEL_SUPPORT=0). A full-duplex 50MHz frame needs the
 * DMA to refill TX and drain RX every ~16 bytes; at 40MHz each request->
 * arbitrate->burst round trip costs ~2.35us, and the master auto-stalls SCK
 * (no error flag) until the FIFO is serviced - the ~50% SCK duty cycle seen on
 * the LA (2.35us on / 2.35us off) and the ~2x wire time (5031us vs 2621us
 * ideal). Raising the system clock speeds the AHB/GDMA so the FIFO stays fed.
 *
 * Held via a pm_cpu_freq_req() floor (coexists with DLPS, which is also held
 * off for the blast) and cleared at blast end. This is a per-blast floor - NOT
 * the global clk_mgr normal baseline (clk_modules_normal_freq[CPU], which would
 * run the whole app at this clock and gets overridden by app_main's
 * pm_cpu_freq_set(40) anyway). 200MHz is clk_modules_high_freq[CPU] and the
 * rate ai_record file transfer already uses, so it is a validated CPU point;
 * SCK stays 50MHz (independent PLL1). The pm framework reports the granted
 * clock in `actual` (logged below) in case it is clamped. */
#define SPI_BLAST_CPU_MHZ   200
static uint8_t s_blast_cpu_freq_handle;

/**
 * @brief Build one [AT][len][payload][Cksum] frame directly into the SPI master's
 *        SRAM DMA buffer and hand it off (zero-copy prefill path). The payload
 *        source is chosen at runtime: if an SD-card file was opened by the
 *        higher-level test (app_spi_sd_source_is_open()), up to @p payload_len
 *        bytes are read from it; otherwise the payload is a continuous 0..127
 *        ramp (`*p_ramp` carries the running value across frames).
 *
 *        Flow control is the master's single-buffer semaphore: tx_wait_free()
 *        blocks (yielding the CPU) until the previous frame has finished on the
 *        wire, then this fills the buffer in place and send_prefilled() clocks it
 *        out with no PSRAM staging and no ring copy. Every path that has taken
 *        the buffer MUST return it - send_prefilled() returns it on success/len
 *        error, and tx_release() returns it on the EOF / read-error early-outs -
 *        or the next tx_wait_free() would block forever.
 *
 * @param payload_len  requested payload bytes for this frame.
 * @param p_ramp       running ramp value (used only on the ramp path).
 * @return bytes actually pushed (>=0; may be < payload_len, or 0, at SD EOF),
 *         or -1 on a non-recoverable SPI master / SD read error.
 */
static int tp_tx_blast_frame(uint16_t payload_len, uint32_t *p_ramp)
{
    uint16_t i;

    /* Acquire the single SRAM DMA buffer (blocks until the previous prefilled
     * frame has finished on the wire), then build straight into it. */
    app_spi_master_tx_wait_free();
    uint8_t *frame = app_spi_master_tx_dma_buf();

    bool rebuild = true;

    if (app_spi_sd_source_is_open())
    {
        int rd = app_spi_sd_source_read(&frame[SPI_FRAME_HDR_LEN], payload_len);
        if (rd < 0)
        {
            APP_PRINT_ERROR1("[wifi] blast sdcard read fail: %d", rd);
            app_spi_master_tx_release();   /* return the buffer token, no send */
            return -1;
        }
        if (rd == 0)
        {
            app_spi_master_tx_release();
            return 0;   /* EOF: no payload for this frame */
        }
        payload_len = (uint16_t)rd;   /* honour a short (final) read */
        s_blast_built_len = 0;        /* SD payload differs every frame - never reuse */
    }
    else if (payload_len == s_blast_built_len)
    {
        /* Same-size ramp frame already resident in the single DMA buffer from a
         * previous send (DMA only reads it, nothing overwrites it between blast
         * frames). Skip the byte-by-byte refill AND the header rewrite - this is
         * the ~2.6ms "producer gap" that stalled SCK between frames. */
        rebuild = false;
    }
    else
    {
        uint32_t ramp = *p_ramp;
        for (i = 0; i < payload_len; i++)
        {
            frame[SPI_FRAME_HDR_LEN + i] = (uint8_t)(ramp & 0x7F);   /* 0..127 cycle */
            ramp++;
        }
        *p_ramp = ramp;
        s_blast_built_len = payload_len;
    }

    if (rebuild)
    {
        frame[0] = SPI_PROTO_MAGIC_0;
        frame[1] = SPI_PROTO_MAGIC_1;
        frame[2] = payload_len & 0xFF;
        frame[3] = (payload_len >> 8) & 0xFF;
    }

    uint16_t frame_len = SPI_FRAME_HDR_LEN + payload_len + SPI_FRAME_CKSUM_LEN;
    uint8_t  ret = app_spi_master_send_prefilled(frame_len);
    if (ret != SPI_SEND_SUC)
    {
        /* send_prefilled() already returned the buffer token on the len error. */
        APP_PRINT_ERROR1("[wifi] blast frame hw send fail: %d", ret);
        return -1;
    }
    return (int)payload_len;
}

/**
 * @brief Push @p total bytes to the slave as back-to-back SPI_XMIT_SIZE frames
 *        (payload = SD file or a continuous 0..127 ramp).
 */
static void tp_tx_blast(uint32_t total)
{
    /* == SPI_FRAME_PAYLOAD_MAX, the slave's per-frame Len cap (spec 7.5 #3). */
    const uint16_t payload_max = SPI_XMIT_SIZE - SPI_FRAME_HDR_LEN - SPI_FRAME_CKSUM_LEN;
    uint32_t sent = 0;
    uint32_t ramp = 0;
    uint32_t total_pkts = (total + payload_max - 1) / payload_max;   /* ceil */

    s_blast_built_len = 0;   /* force a fresh fill for this blast's first frame */

    APP_PRINT_INFO3("[wifi] blast start: total %u bytes, %u packets, %u bytes/packet",
                    total, total_pkts, (uint32_t)payload_max);

    /* arm the per-trigger "cur/total" progress log in the SPI master */
    app_spi_master_tx_progress_begin(total_pkts);

    /* Hold DLPS off for the WHOLE blast with a single session lock instead of
     * letting the master driver enable/disable it per frame: the refcount
     * (app_spi_common.c) keeps the hardware lock held even across the brief
     * moments the TX ring drains between frames, so the SPI1 clock is never
     * reconfigured mid-stream. */
    app_spi_disable_dlps(APP_SPI_BLAST_BIT);

    /* Boost the system/AHB clock so the GDMA can keep the 50MHz SPI FIFO fed
     * (see SPI_BLAST_CPU_MHZ). Held for the whole blast. */
    {
        uint32_t boost_mhz = 0;
        pm_cpu_freq_req(&s_blast_cpu_freq_handle, SPI_BLAST_CPU_MHZ, &boost_mhz);
        APP_PRINT_INFO2("[wifi] blast cpu boost: req %u MHz, actual %u MHz",
                        (uint32_t)SPI_BLAST_CPU_MHZ, boost_mhz);
    }

    while (sent < total)
    {
        /* This SENDRAW closed early: the slave has left tt mode, so further
         * frames would be read as AT command lines. */
        if (s_push_abort)
        {
            APP_PRINT_WARN2("[wifi] blast aborted at %u/%u bytes", sent, total);
            break;
        }

        uint32_t remain = total - sent;
        uint16_t pl = (remain > payload_max) ? payload_max : (uint16_t)remain;
        int pushed = tp_tx_blast_frame(pl, &ramp);
        if (pushed < 0)
        {
            break;                       /* hw send / SD read error */
        }
        sent += (uint32_t)pushed;
        if ((uint16_t)pushed < pl)
        {
            /* SD EOF (0) or short final read: the file is fully sent. total was
             * set to the file size, so this coincides with sent==total; break
             * defensively in case the file changed under us. */
            break;
        }
    }

    /* release the SD source (no-op if the ramp path was used) */
    app_spi_sd_source_close();

    app_spi_master_tx_progress_end();

    /* Release the session DLPS lock. Frames still draining from the TX ring keep
     * the hardware lock held via APP_SPI_XFER_BIT until their completion
     * callback runs, so DLPS is only truly re-allowed after the very last one. */
    app_spi_enable_dlps(APP_SPI_BLAST_BIT);

    /* Drop the CPU/AHB clock floor back to the app default. */
    {
        uint32_t rest_mhz = 0;
        pm_cpu_freq_clear(&s_blast_cpu_freq_handle, &rest_mhz);
    }

    APP_PRINT_INFO2("[wifi] blast done: %u/%u bytes pushed", sent, total);
}

/**
 * @brief Dedicated SPI TX task. Idle until the ">>>" prompt handler posts a
 *        T_TP_TX_MSG, then streams the payload. Running on its own low-priority
 *        task means the long flood never blocks the APP task, which stays free
 *        to drain RX and catch the slave's terminal "OK".
 */
static void app_spi_tp_tx_task(void *p_param)
{
    T_TP_TX_MSG msg;   /* frames are built into the master's SRAM DMA buffer */

    (void)p_param;

    for (;;)
    {
        if (os_msg_recv(s_tp_tx_queue, &msg, 0xFFFFFFFF) == false)
        {
            continue;
        }

        /* File-upload bulk push: spi_file_upload_bulk_push() owns its own
         * framing/staging buffer and signals completion via its END EVT;
         * total_bytes is only informational. */
        if (msg.upload_bulk)
        {
            APP_PRINT_INFO1("[wifi] tx task: file-upload bulk push (%u bytes)",
                            msg.total_bytes);
            spi_file_upload_bulk_push(msg.total_bytes);
        }
        else
        {
            tp_tx_blast(msg.total_bytes);
        }

        /* The payload is fully on the wire: the command's terminal OK is now
         * expected, and closing it is NOT a mid-push abort. */
        s_push_pending = false;
    }
}

bool app_spi_atcmd_sendraw_stream(uint8_t link_id, uint32_t total_bytes,
                                  app_spi_atcmd_done_cb_t done_cb, void *p_ctx)
{
    char cmd_line[40];

    if (total_bytes == 0)
    {
        return false;
    }
    if (s_tp_tx_queue == NULL || s_tp_tx_task == NULL)
    {
        APP_PRINT_ERROR0("[wifi] sendraw stream: TX task not started");
        return false;
    }
    if (app_spi_atcmd_cur_cmd() == ATCMD_SENDRAW)
    {
        APP_PRINT_ERROR0("[wifi] sendraw stream: a SENDRAW is already pending");
        return false;
    }

    s_sendraw_stream = true;
    s_stream_total   = total_bytes;

    /* prefix "AT+SKTSENDRAW=" comes from the ATCMD_SENDRAW table row. No payload
     * on the node: the TX task generates the bytes on the ">>>" prompt. */
    snprintf(cmd_line, sizeof(cmd_line), "%u,%u",
             (unsigned)link_id, (unsigned)total_bytes);

    if (app_spi_atcmd_queue_fill(ATCMD_SENDRAW, cmd_line, NULL, 0,
                                 done_cb, p_ctx) == false)
    {
        s_sendraw_stream = false;
        return false;
    }
    app_spi_atcmd_trigger_send_flow();
    return true;
}

void app_spi_atcmd_set_bulk_mode(bool enable, uint32_t total)
{
    s_sendraw_bulk = enable;
    if (enable)
    {
        s_stream_total = total;
    }
}

bool spi_atcmd_bulk_on_prompt(uint32_t *p_timeout_ms)
{
    if (!s_sendraw_stream && !s_sendraw_bulk)
    {
        return false;
    }

    bool is_upload = s_sendraw_bulk;
    s_sendraw_bulk = false;

    *p_timeout_ms = TP_STREAM_TIMEOUT_MS(s_stream_total);

    /* Cleared HERE, not in the TX task: the previous SENDRAW's abort must not
     * kill this push, but one raised after this point must survive. */
    s_push_abort   = false;
    s_push_pending = true;

    T_TP_TX_MSG msg = {.total_bytes = s_stream_total, .upload_bulk = is_upload};
    if (s_tp_tx_queue == NULL || os_msg_send(s_tp_tx_queue, &msg, 0) == false)
    {
        s_push_pending = false;
        APP_PRINT_ERROR0("[wifi] sendraw: post to TX task fail");
    }
    else
    {
        APP_PRINT_INFO2("[wifi] sendraw: handed %u bytes to TX task (upload=%d)",
                        s_stream_total, is_upload);
    }
    return true;
}

void spi_atcmd_bulk_disarm(void)
{
    s_sendraw_stream = false;
    /* Also armed before the command goes out, so it must be disarmed here too: a
     * SENDRAW that dies before its ">>>" (send fail / timeout) would otherwise
     * leave bulk mode set and make the NEXT SENDRAW bulk-push by mistake. */
    s_sendraw_bulk   = false;
}

void spi_atcmd_bulk_abort_push(void)
{
    s_push_abort = true;
}

bool spi_atcmd_bulk_push_aborted(void)
{
    return s_push_abort;
}

bool spi_atcmd_bulk_push_running(void)
{
    return s_push_pending;
}

void spi_atcmd_bulk_init(void)
{
    /* Create the queue before the task so the task's os_msg_recv() always has a
     * valid handle, then spawn the dedicated SPI TX task. */
    if (s_tp_tx_queue == NULL)
    {
        os_msg_queue_create(&s_tp_tx_queue, "spi_tp_tx_q",
                            TP_TX_QUEUE_DEPTH, sizeof(T_TP_TX_MSG));
    }
    if (s_tp_tx_task == NULL)
    {
        os_task_create(&s_tp_tx_task, "spi_tp_tx", app_spi_tp_tx_task, NULL,
                       TP_TX_TASK_STACK_SIZE, TP_TX_TASK_PRIORITY);
    }
    APP_PRINT_INFO0("[wifi] atcmd SPI TX blast task started");
}

void spi_atcmd_bulk_reset(void)
{
    spi_atcmd_bulk_disarm();
    s_push_abort   = true;   /* stop a push still running over the dead session */
    s_stream_total = 0;
    /* Left as-is: only the TX task may clear it, when the push it owns returns. */

    s_rx_count_en      = false;
    s_rx_payload_bytes = 0;
    s_rx_frame_cnt     = 0;
}

#else /* !SPI_TCP_TP_TX_TASK */

void app_spi_atcmd_set_bulk_mode(bool enable, uint32_t total)
{
    (void)enable;
    (void)total;
    APP_PRINT_ERROR0("[wifi] bulk mode not built (SPI_TCP_TP_TX_TASK == 0)");
}

bool spi_atcmd_bulk_on_prompt(uint32_t *p_timeout_ms)
{
    (void)p_timeout_ms;
    return false;
}

void spi_atcmd_bulk_disarm(void) { }

void spi_atcmd_bulk_abort_push(void) { }

bool spi_atcmd_bulk_push_aborted(void) { return false; }

bool spi_atcmd_bulk_push_running(void) { return false; }

void spi_atcmd_bulk_init(void) { }

void spi_atcmd_bulk_reset(void)
{
    s_rx_count_en      = false;
    s_rx_payload_bytes = 0;
    s_rx_frame_cnt     = 0;
}

#endif /* SPI_TCP_TP_TX_TASK */
