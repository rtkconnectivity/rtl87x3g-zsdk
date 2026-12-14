/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#ifndef _SPI_ATCMD_BULK_H_
#define _SPI_ATCMD_BULK_H_

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdint.h>
#include <stdbool.h>
#include "app_spi_atcmd.h"

/**
 * @file spi_atcmd_bulk.h
 * @brief Bulk-data side of the AT-over-SPI path, kept out of app_spi_atcmd.c so
 *        that file stays a pure "send a command" transport.
 *
 * Two concerns live here, neither of which is AT command/response handling:
 *   - the dedicated TX task that streams a large payload after ">>>"
 *   - the downlink RX byte tap used by the throughput test
 *
 * WHEN a push starts and when it must stop is decided one layer up, by the app's
 * data path (src/app/app_wifi_data_path.c), which owns the tt markers and the
 * inbound data records.
 */

/* Throughput "blast" mode: a dedicated low-priority SPI TX task, so the long
 * flood never blocks the APP task draining RX. */
#ifndef SPI_TCP_TP_TX_TASK
#define SPI_TCP_TP_TX_TASK      1
#endif

/*============================================================================*
 *                   Hooks called by the app-side data path
 *============================================================================*/

/** @brief Create the TX task and its queue. Called from the app-side data path
 *         init (app_wifi_data_path_init()), which is what fires the push. */
void spi_atcmd_bulk_init(void);

/**
 * @brief The ">>>" prompt was seen: claim the data phase if a stream/bulk push
 *        is armed and hand the payload to the TX task.
 *
 * @param p_timeout_ms  out: response timeout the caller must re-arm, a blast
 *                      outruns the table's default one.
 * @return true if claimed; false means the caller pushes the single frame.
 */
bool spi_atcmd_bulk_on_prompt(uint32_t *p_timeout_ms);

/** @brief Disarm the stream/bulk request. Called from every data-phase exit, so
 *         a SENDRAW that dies before its ">>>" cannot arm the next one. */
void spi_atcmd_bulk_disarm(void);

/**
 * @brief Stop an in-flight push at the next frame boundary: the command ended
 *        while the TX task was still streaming (or a "<<<" arrived).
 * @note  Checked per frame, so the frame on the wire still completes.
 *
 * The slave's "<<<" is disabled (spec 5.1), so a normal push ends by counting out
 * its own bytes. The live trigger is the engine's cmd-close, which also covers
 * the slave's abnormal tt exits (ERROR:2 socket fail, ERROR:4 30ms timeout).
 */
void spi_atcmd_bulk_abort_push(void);

/** @brief True once abort_push() was called for the running push. The push
 *         loops poll it per frame. */
bool spi_atcmd_bulk_push_aborted(void);

/** @brief True while a push is handed out and has not finished streaming.
 *
 * Distinguishes "the command closed while the payload was still going out"
 * (a real abort) from the normal case, where the push completes first and the
 * slave's terminal OK closes the command afterwards. Without it every
 * successful streamed SENDRAW looked like a mid-push close. */
bool spi_atcmd_bulk_push_running(void);

/** @brief Full reset: disarm and stop the RX tap. Called on engine reset. */
void spi_atcmd_bulk_reset(void);

/**
 * @brief Downlink byte tap: count one received frame while the measurement
 *        window is open, so the throughput test needs no recv-line parsing.
 *
 * @param payload_len  payload bytes in this frame.
 * @return true if the frame was consumed (raw data: keep it off the AT parser).
 */
bool spi_atcmd_bulk_rx_tap(uint16_t payload_len);

/** @brief True while the tap is open: the parser then skips its per-line log,
 *         which would otherwise dump the raw data flood. */
bool spi_atcmd_bulk_rx_quiet(void);

/*============================================================================*
 *                                Public API
 *============================================================================*/

/* Downlink RX byte tap: sum the payload bytes of every valid frame from the
 * slave, so the throughput test needs no recv-line parsing. */
void     app_spi_atcmd_rx_bytes_start(void);  /* reset counter and enable it */
uint32_t app_spi_atcmd_rx_bytes_get(void);    /* bytes counted since start   */
void     app_spi_atcmd_rx_bytes_stop(void);   /* disable the counter         */

#if SPI_TCP_TP_TX_TASK
/**
 * @brief Start a streaming transparent send (the SPI+TCP "blast" test): one
 *        "AT+SKTSENDRAW=<id>,<total>" header, then the TX task generates and
 *        pushes <total> bytes on ">>>". Done when the slave answers OK.
 *
 * @param link_id      socket to send on.
 * @param total_bytes  how much to stream.
 * @param done_cb      completion cb (OK / ERROR / TIMEOUT), NULL for none.
 * @param p_ctx        opaque cb context.
 * @return false if a SENDRAW is already pending or the request cannot be queued.
 */
bool app_spi_atcmd_sendraw_stream(uint8_t link_id, uint32_t total_bytes,
                                  app_spi_atcmd_done_cb_t done_cb, void *p_ctx);
#endif /* SPI_TCP_TP_TX_TASK */

/**
 * @brief Make the next ">>>" prompt use spi_file_upload_bulk_push() instead of a
 *        single frame. Set BEFORE queueing ATCMD_SENDRAW; consumed on ">>>".
 *
 * @param enable  true = next ">>>" bulk-pushes; false = restore the default.
 * @param total   total streaming bytes, used for the resend timeout only.
 */
void app_spi_atcmd_set_bulk_mode(bool enable, uint32_t total);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* _SPI_ATCMD_BULK_H_ */
