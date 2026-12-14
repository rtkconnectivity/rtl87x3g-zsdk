/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#ifndef _app_ATCMD_H_
#define _app_ATCMD_H_

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdint.h>
#include <stdbool.h>
#include "wifi_transport_types.h"

/**
 * @file  app_spi_atcmd.h
 * @brief AT-over-SPI command engine: send one AT command at a time and read its
 *        reply. Sending AND reply handling both live in app_spi_atcmd.c.
 *
 * Wire protocol: ameba-rtos component/at_cmd/atcmd_spi_protocol.md.
 *
 * What this engine owns (mirrors the UART engine, src/ai_record/wifi/
 * app_uart_atcmd.c):
 *
 *   - SPI frame pack/unpack for the command line
 *   - one command in flight at a time, per-command timeout as the backstop
 *   - assembling received frames into CRLF lines
 *   - classifying "OK" / "ERROR:<n>" and the per-command rsp_func table
 *   - unsolicited "[$]..." reports, broadcast to the registered listeners
 *   - firing each command's done_cb and running the queue
 *
 * What it deliberately does NOT own: transparent (tt) DATA traffic. The ">>>"
 * prompt, the payload push and the reassembly of inbound "[$][SKT][DATA]"
 * records are the data path's job and live outside this module
 * (src/app/app_wifi_data_path.c). This file never touches a payload byte.
 */

/* Unsolicited events use the transport-owned types so every backend exposes the
 * same callback contract to the application. */
typedef wifi_at_evt_type_t T_AT_EVT_TYPE;
typedef wifi_at_evt_cb_t app_spi_atcmd_cb_t;

#define AT_EVT_CMD_RESPONSE       WIFI_AT_EVT_CMD_RESPONSE
#define AT_EVT_WIFI_CONNECTED     WIFI_AT_EVT_WIFI_CONNECTED
#define AT_EVT_WIFI_GOT_IP        WIFI_AT_EVT_WIFI_GOT_IP
#define AT_EVT_WIFI_DISCONNECTED  WIFI_AT_EVT_WIFI_DISCONNECTED
#define AT_EVT_UNKNOWN_DATA       WIFI_AT_EVT_UNKNOWN_DATA
#define AT_EVT_MODULE_READY       WIFI_AT_EVT_MODULE_READY

/**
 * @brief Register a listener for the events above. Every listener gets every
 *        event.
 *
 * @param cb  callback to register; NULL is silently ignored.
 * @return true if added, false if the dispatch table is full.
 */
bool app_spi_atcmd_register_callback(app_spi_atcmd_cb_t cb);

/** @brief AT command types. Each needs an at_cmd_table row; the values are
 *         engine-internal, so rows may be reordered freely. */
typedef enum
{
    ATCMD_WLCONN,       /* AT+WLCONN=     WLAN connect to an AP               */
    ATCMD_WLDISCONN,    /* AT+WLDISCONN   WLAN disconnect                     */
    ATCMD_SKTCFG,       /* AT+SKTCFG=     socket configure (Nagle, buf sizes) */
    ATCMD_SKTSERVER,    /* AT+SKTSERVER=  socket listen as a server           */
    ATCMD_SKTCLIENT,    /* AT+SKTCLIENT=  socket connect out as a client      */
    ATCMD_SKTSTATE,     /* AT+SKTSTATE    socket state query (multi-line rsp) */
    ATCMD_SKTDEL,       /* AT+SKTDEL=     socket delete: close one link       */
    ATCMD_SENDRAW,      /* AT+SKTSENDRAW= socket send raw (two-phase, ">>>")  */
    ATCMD_NUM
} T_SPI_ATCMD_TYPE;

/*====== "ERROR:<n>" codes, reported in T_AT_CMD_RESULT.err_code ==============*
 * <n> means something DIFFERENT per command. 1 is always a bad parameter. */
#define AT_ERR_PARAM                1   /* every command: bad/missing param    */
/* AT+WLCONN */
#define AT_ERR_WLCONN_AUTH          2   /* wrong password, association failed  */
#define AT_ERR_WLCONN_NO_AP         3   /* no AP with that SSID found          */
/* AT+SKTSERVER */
#define AT_ERR_SKTSERVER_BIND       2   /* port busy, or listen failed         */
/* AT+SKTCLIENT */
#define AT_ERR_SKTCLIENT_CONNECT    3   /* connect to server failed/timed out  */
/* AT+SKTSENDRAW */
#define AT_ERR_SENDRAW_SHORT        2   /* fewer bytes pushed than declared    */

/** @brief How a queued command finished, as reported to its completion cb. */
typedef wifi_at_rsp_state_t T_AT_CMD_RSP_STATE;

#define AT_CMD_RSP_STATE_OK       WIFI_AT_RSP_OK
#define AT_CMD_RSP_STATE_ERROR    WIFI_AT_RSP_ERROR
#define AT_CMD_RSP_STATE_TIMEOUT  WIFI_AT_RSP_TIMEOUT

/**
 * @brief What a response handler did with one received line (mirrors the UART
 *        engine's T_AT_CMD_RSP_RESULT, wifi/app_uart_atcmd.h).
 *
 * NOT_HANDLED = "not my line": the parser reports it as unsolicited instead of
 * dropping it. IN_PROGRESS claims it without ending the command. DONE_OK /
 * DONE_ERROR are the verdict and the only way the queue advances.
 */
typedef enum
{
    AT_CMD_RSP_NOT_HANDLED,
    AT_CMD_RSP_IN_PROGRESS,
    AT_CMD_RSP_DONE_OK,
    AT_CMD_RSP_DONE_ERROR,
} T_AT_CMD_RSP_RESULT;

typedef wifi_at_ip_addr_t T_AT_IP_ADDR;
typedef wifi_at_result_t T_AT_CMD_RESULT;
typedef wifi_at_done_cb_t app_spi_atcmd_done_cb_t;

/**
 * @brief Per-command response handler from at_cmd_table.
 *
 * @param p_param  the response line, starting at the recognized prefix.
 * @return Parsing state for the current command.
 */
typedef T_AT_CMD_RSP_RESULT(*T_AT_CMD_RSP)(char *p_param);

/** @brief AT command table entry: the command's text, its shape, and how its
 *         reply lines are read. Same shape as the UART engine's table. */
typedef struct
{
    const char      *p_cmd;         /* command prefix, e.g. "AT+SKTCFG="      */
    /** Response prefix to match, or NULL when this command's replies carry
     *  none - which is every row today: the 8711 answers a bare "OK". Kept so
     *  a prefixing firmware ("[SKTCFG] OK") needs only a table edit. */
    const char      *p_rsp;
    uint32_t         timeout_ms;    /* response timeout                       */
    bool             wait_rsp;      /* false: complete without awaiting a rsp */
    bool             has_data_phase;/* true: ">>>" prompt + payload frame     */
    T_AT_CMD_RSP     rsp_func;      /* per-command line handler; NULL is fine */
} T_AT_CMD_TABLE_ENTRY;

/** @brief Queued command node: the cb and payload bound to THIS command, so
 *         queued commands cannot overwrite each other. @c raw points into this
 *         same node (copied at queue time), just past the param tail. */
typedef struct t_at_cmd_queue
{
    struct t_at_cmd_queue     *p_next;
    T_SPI_ATCMD_TYPE           cmd;
    app_spi_atcmd_done_cb_t    done_cb;   /* per-command completion cb        */
    void                      *p_ctx;     /* opaque cb context                */
    const uint8_t             *raw;       /* data-phase payload, NULL if none  */
    uint16_t                   raw_len;
    char  param[0];                       /* param tail, then the raw payload */
} T_AT_CMD_QUEUE;

/*============================================================================*
 *                         Sending commands
 *============================================================================*/

/**
 * @brief The single entry point for queueing a command. Commands run strictly in
 *        order, one at a time.
 *
 * @param cmd      command type; its prefix comes from at_cmd_table.
 * @param param    parameter tail, or NULL; the engine appends the trailing CRLF.
 * @param raw      data-phase payload, NULL if single-phase. Copied onto the queue
 *                 node, so the caller may reuse its buffer right after this call.
 * @param raw_len  payload length; 0 when @p raw is NULL.
 * @param done_cb  fires once on this command's OK / ERROR / timeout, or NULL.
 * @param p_ctx    opaque context handed back to @p done_cb.
 */
bool app_spi_atcmd_queue_fill(T_SPI_ATCMD_TYPE cmd, const char *param,
                              const uint8_t *raw, uint16_t raw_len,
                              app_spi_atcmd_done_cb_t done_cb, void *p_ctx);

/** @brief Kick the queue: sends the next command if none is in flight. Safe to
 *         call after every queue_fill; a no-op while the engine is busy. */
void app_spi_atcmd_trigger_send_flow(void);

/* Run the queued-atcmd flow-control step. Invoked from the wifi_8711 task on
 * WIFI_8711_EVENT_ATCMD_FLOW_CTRL (posted by app_spi_atcmd_trigger_send_flow). */
void spi_atcmd_flow_ctrl_handler(void);

/*============================================================================*
 *              Hand-off to the data path (transparent traffic)
 *============================================================================*/

/**
 * @brief First look at the received bytes, BEFORE they are cut into lines.
 *
 * Installed by the data path. The transparent-mode marker ">>>" carries no CRLF,
 * so it never becomes a line; this hook sees the raw buffer instead and consumes
 * what it recognises by lowering *p_cnt (the engine then parses whatever is
 * left, since a terminal OK can share the same frame).
 *
 * Runs on the wifi_8711 task. Only installed when a data path exists; without
 * one the engine still sends commands and reads their replies.
 *
 * @param p_buf  the engine's line buffer.
 * @param p_cnt  its byte count; lower it by however many bytes were consumed.
 */
typedef void (*app_spi_atcmd_raw_rx_cb_t)(uint8_t *p_buf, uint16_t *p_cnt);

/**
 * @brief The in-flight command's loop ended - terminal line, timeout, send
 *        failure or engine reset.
 * @note  The data path leaves its tt phase here, so no exit half-arms a push.
 *
 * @param cmd           the command that ended, or ATCMD_NUM if none was in flight.
 * @param engine_reset  true on app_spi_atcmd_reset(): the whole session is gone.
 */
typedef void (*app_spi_atcmd_cmd_close_cb_t)(T_SPI_ATCMD_TYPE cmd,
                                             bool engine_reset);

/**
 * @brief Install the data path's two hooks. Either may be NULL.
 *
 * @param raw_cb    pre-line look at the RX bytes (the tt markers).
 * @param close_cb  the in-flight command's loop ended.
 */
void app_spi_atcmd_set_data_hooks(app_spi_atcmd_raw_rx_cb_t raw_cb,
                                  app_spi_atcmd_cmd_close_cb_t close_cb);

/**
 * @brief Which command is in flight, or ATCMD_NUM when the engine is idle. The
 *        data path needs it to know whether a ">>>" prompt is expected at all.
 */
T_SPI_ATCMD_TYPE app_spi_atcmd_cur_cmd(void);

/**
 * @brief Push one frame of exactly @p len raw bytes (no "AT+" prefix, no CRLF,
 *        any byte value) - the data phase of AT+SKTSENDRAW.
 * @note  Framing only: WHEN to push is the data path's decision.
 *
 * @param data  payload bytes.
 * @param len   payload length; 0 is rejected.
 * @return true if the frame was handed to the SPI layer.
 */
bool app_spi_atcmd_send_raw_frame(const uint8_t *data, uint16_t len);

/**
 * @brief The in-flight command's data-phase payload, as passed to queue_fill.
 *        NULL when it has none (bulk/blast generates its bytes on the fly).
 *
 * @param p_len  receives the payload length; may be NULL.
 */
const uint8_t *app_spi_atcmd_dataph_payload(uint16_t *p_len);

/**
 * @brief Re-arm the in-flight command's timeout. A streamed data phase outruns
 *        the table timeout, so the data path extends it when the push starts.
 *
 * @param timeout_ms  new timeout, counted from now.
 */
void app_spi_atcmd_rearm_timeout(uint32_t timeout_ms);

/*============================================================================*
 *                         Lifecycle
 *============================================================================*/

/** @brief Bring up the engine: timer, listener table, line parser and the SPI
 *         frame dispatcher's AT-text claim. */
void app_spi_atcmd_init(void);

/**
 * @brief Reset the transient state to idle (in-flight cmd, queue, line buffer),
 *        keeping the registered listeners. Call around WiFi power cycles.
 *
 * @note Every dropped command's cb fires with STATE_TIMEOUT.
 */
void app_spi_atcmd_reset(void);

/*====== SPI frame format (shared with the bulk side, spi_atcmd_bulk.c) ========*
 *  [AT(2)][Len(2 LE)][Payload(N)][Checksum32(4 LE, at buf[4+Len])]
 *  Checksum is summed 16-bit big-endian words, not a CRC (spec section 3). Left
 *  unchecked here: the slave ships with CHECKSUM_EN 0, enabling it needs both
 *  sides rebuilt. Len max = SPI_FRAME_PAYLOAD_MAX. */
#define SPI_PROTO_MAGIC_0   'A'
#define SPI_PROTO_MAGIC_1   'T'
#define SPI_FRAME_HDR_LEN     4  /* Magic(2) + Len(2)  */
#define SPI_FRAME_CKSUM_LEN   4  /* Checksum32(4)      */

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* _app_ATCMD_H_ */
