/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

/**
 * @file  app_spi_atcmd.c
 * @brief AT-over-SPI command engine: send one command at a time and read its
 *        reply. Modelled on the UART engine (wifi/app_uart_atcmd.c).
 * @note  tt DATA traffic is deliberately NOT here but in the data path
 *        (src/app/app_wifi_data_path.c): no payload byte is read here.
 *
 *   payload in                -> spi_atcmd_rcv_cb()
 *     assemble CRLF lines     -> atcmd_parser_process()
 *     "OK" / "ERROR:<n>"      -> spi_atcmd_complete_current() -> its done_cb
 *     data/report rows        -> at_cmd_table[cmd].rsp_func
 *     lines of no command     -> process_unsolicited_msg() -> notify_at_evt()
 */

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "trace.h"
#include "app_spi_atcmd.h"
#include "os_mem.h"
#include "os_queue.h"
#include "app_timer.h"
#include "app_spi_api.h"
#include "app_spi_common.h"  /* the shared SPI RX frame dispatcher */
#include "spi_atcmd_bulk.h"  /* rx_quiet(): silence the per-line log in a flood */
#include "wifi_transport.h"  /* WIFI_TRANSPORT_MAX_CBS - the listener limit */
#include "wifi_8711_app.h"

/* The flow-ctrl handler is deferred onto the wifi_8711 task, never run inline in
 * the SPI RX / timer callback: trigger_send_flow() only posts the event. */
#define ATCMD_RESEND_CNT    0

/* Terminal line of every command, alone on its line: "OK" or "ERROR:<n>" (<n> is
 * per-command, see AT_ERR_*). Old firmware sends a bare "ERROR" = code 0. */
#define ATCMD_RSP_OK        "OK"
#define ATCMD_RSP_ERR       "ERROR"

/* Prefix of an 8711 unsolicited report ("[$]wifi connected"). Belongs to no
 * command and may arrive while one is in flight. */
#define ATCMD_UNSOLICITED_PREFIX    "[$]"

/* Line-assembly buffer. Frames too big to be an AT line, and inbound data
 * records, are filtered out before they get here (app_spi_common.c). */
#define AT_RX_BUF_SIZE      1024

/* Bytes of it the assembler may fill: the last one is kept for the NUL that
 * terminates a tail line arriving without its newline (atcmd_parser_process). */
#define AT_RX_FILL_MAX      (AT_RX_BUF_SIZE - 1)

typedef enum
{
    UART_ATCMD_RESEND_TIMER           = 0x00,
} T_UART_ATCMD_TIMER;

static T_SPI_ATCMD_TYPE s_cur_cmd = ATCMD_NUM;
static uint8_t          s_resend_cnt = 0;
/* static, like the UART engine's: the two engines define a same-named queue and
 * only one is compiled, but an external name stays a link-time trap. */
static T_OS_QUEUE       at_cmd_queue;
static uint8_t atcmd_timer_id = 0;
static uint8_t timer_handle_atcmd_resend = 0;

/* Broadcast dispatch: ONLY for events owned by no command, hence with no done_cb
 * to ride on (boot banner, spontaneous disconnect, re-DHCP, async reports).
 * A command's own verdict/error/IP goes to ITS done_cb instead. */
static app_spi_atcmd_cb_t g_at_cb_array[WIFI_TRANSPORT_MAX_CBS] = {NULL};
static uint8_t            g_at_cb_count = 0;

/* Line assembly: frame payloads accumulate here until a CRLF turns them into
 * lines. A payload may end mid-line, so this must persist across frames. */
static uint8_t  s_rx_buf[AT_RX_BUF_SIZE];
static uint16_t s_rx_cnt;

/* What the in-flight command reported before its OK; cleared when one starts. */
static T_AT_CMD_RESULT  s_cmd_result;
static T_SPI_ATCMD_TYPE s_result_cmd = ATCMD_NUM;

/* Installed by the data path: the pre-line look at the RX bytes (tt markers)
 * and the notification that the in-flight command's loop has closed. */
static app_spi_atcmd_raw_rx_cb_t    s_raw_rx_hook  = NULL;
static app_spi_atcmd_cmd_close_cb_t s_cmd_close_cb = NULL;

/* The in-flight command's data-phase payload, read by the data path when the
 * module's ">>>" prompt arrives. NULL for a single-phase command. */
static const uint8_t *s_dataph_data = NULL;
static uint16_t       s_dataph_len  = 0;

static bool cmd_send(T_SPI_ATCMD_TYPE cmd, const char *cmd_str);
static void spi_atcmd_complete_current(const T_AT_CMD_RESULT *p_result);
static void notify_at_evt(T_AT_EVT_TYPE evt, uint8_t *p_data, uint16_t len);
static void process_unsolicited_msg(char *p_param, uint16_t len);

static T_AT_CMD_RSP_RESULT rsp_status(char *p_param);
static T_AT_CMD_RSP_RESULT rsp_WLCONN(char *p_param);
static T_AT_CMD_RSP_RESULT rsp_WLDISCONN(char *p_param);
static T_AT_CMD_RSP_RESULT rsp_SKTSTATE(char *p_param);

/** @brief One row per AT command: text, shape, and how its reply is read.
 *         rsp_func sees every line, terminal one included (same as UART).
 *  @note  static: the UART engine has a same-named table.
 *
 * p_rsp is NULL on every row: the 8711 answers a bare "OK", with no "[CMD]"
 * prefix to match on. Commands with no data rows of their own share rsp_status. */
static const T_AT_CMD_TABLE_ENTRY at_cmd_table[ATCMD_NUM] =
{
    [ATCMD_WLCONN]    = {"AT+WLCONN=",     NULL, 20000, true, false, rsp_WLCONN},
    [ATCMD_WLDISCONN] = {"AT+WLDISCONN",   NULL, 10000, true, false, rsp_WLDISCONN},
    [ATCMD_SKTCFG]    = {"AT+SKTCFG=",     NULL, 10000, true, false, rsp_status},
    [ATCMD_SKTSERVER] = {"AT+SKTSERVER=",  NULL, 10000, true, false, rsp_status},
    [ATCMD_SKTCLIENT] = {"AT+SKTCLIENT=",  NULL, 15000, true, false, rsp_status},
    [ATCMD_SKTSTATE]  = {"AT+SKTSTATE",    NULL, 10000, true, false, rsp_SKTSTATE},
    [ATCMD_SKTDEL]    = {"AT+SKTDEL=",     NULL,  5000, true, false, rsp_status},
    [ATCMD_SENDRAW]   = {"AT+SKTSENDRAW=", NULL, 10000, true, true,  rsp_status},
};

/*============================================================================*
 *                        Event broadcast to listeners
 *============================================================================*/

static void notify_at_evt(T_AT_EVT_TYPE evt, uint8_t *p_data, uint16_t len)
{
    /* Broadcast to all registered listeners.  An empty array is a silent no-op
     * (the AT engine functions without any listener, e.g. during testing). */
    for (uint8_t i = 0; i < g_at_cb_count; i++)
    {
        if (g_at_cb_array[i] != NULL)
        {
            g_at_cb_array[i](evt, p_data, len);
        }
    }
}

bool app_spi_atcmd_register_callback(app_spi_atcmd_cb_t cb)
{
    if (cb == NULL)
    {
        return false;
    }
    if (g_at_cb_count >= WIFI_TRANSPORT_MAX_CBS)
    {
        APP_PRINT_ERROR1("app_spi_atcmd_register_callback: table full (%d max)",
                         WIFI_TRANSPORT_MAX_CBS);
        return false;
    }
    g_at_cb_array[g_at_cb_count++] = cb;
    APP_PRINT_INFO1("app_spi_atcmd_register_callback: registered (%d listeners)",
                    g_at_cb_count);
    return true;
}

/*============================================================================*
 *                      Queue + one-command-in-flight core
 *============================================================================*/

/** @brief The queued command at @p offset from the head, or NULL. The head is
 *         the in-flight one: it is dequeued only on completion. */
static void *spi_atcmd_queue_peek(int offset)
{
    return os_queue_peek(&at_cmd_queue, offset);
}

static void spi_atcmd_queue_flush(uint16_t cnt)
{
    T_AT_CMD_QUEUE *cmd_queue_pkt;
    APP_PRINT_TRACE1("[wifi] spi atcmd queue flush: %d", cnt);
    if (cnt > at_cmd_queue.count)
    {
        cnt = at_cmd_queue.count;
    }
    for (uint16_t i = 0; i < cnt; i++)
    {
        cmd_queue_pkt = os_queue_out(&at_cmd_queue);
        os_mem_free(cmd_queue_pkt);
    }
}

/**
 * @brief Fire the in-flight command's cb once, drop it, idle the engine and kick
 *        the next.
 * @note  Single exit path for terminal line / timeout / send fail, so the
 *        verdict and the close notification happen exactly once.
 *
 * @param p_result  verdict handed to the command's done_cb.
 */
static void spi_atcmd_complete_current(const T_AT_CMD_RESULT *p_result)
{
    T_AT_CMD_QUEUE *pkt = (T_AT_CMD_QUEUE *)os_queue_out(&at_cmd_queue);
    T_SPI_ATCMD_TYPE closed_cmd = s_cur_cmd;
    T_AT_CMD_RESULT result = *p_result;

    app_stop_timer(&timer_handle_atcmd_resend);

    s_cur_cmd     = ATCMD_NUM;
    s_resend_cnt  = 0;
    s_dataph_data = NULL;
    s_dataph_len  = 0;
    s_result_cmd  = ATCMD_NUM;

    /* Tell the data path the loop is closed BEFORE any cb runs: a tt data phase
     * must be disarmed before the next command can go out, whichever way this
     * command ended. */
    if (s_cmd_close_cb != NULL)
    {
        s_cmd_close_cb(closed_cmd, false);
    }

    if (pkt != NULL)
    {
        app_spi_atcmd_done_cb_t cb  = pkt->done_cb;
        void                   *ctx = pkt->p_ctx;
        T_SPI_ATCMD_TYPE        cmd = pkt->cmd;

        /* Free before invoking: the cb may queue another command (or reset the
         * engine), and must never be able to reach this node again. */
        os_mem_free(pkt);

        /* Named here rather than in each caller's cb: only the engine knows both
         * which AT command was in flight and how it ended. */
        if (result.state != AT_CMD_RSP_STATE_OK)
        {
            APP_PRINT_ERROR3("[wifi] %s failed: %s, rsp %s",
                             TRACE_STRING(at_cmd_table[cmd].p_cmd),
                             TRACE_STRING(result.state == AT_CMD_RSP_STATE_TIMEOUT ?
                                          "timeout" : "ERROR"),
                             TRACE_STRING(result.p_rsp ? result.p_rsp : "(no response)"));
        }

        /* Sole completion path: every command carries its own cb. TIMEOUT
         * arrives here too. */
        if (cb != NULL)
        {
            cb(&result, ctx);
        }
    }

    app_spi_atcmd_trigger_send_flow();
}

T_SPI_ATCMD_TYPE app_spi_atcmd_cur_cmd(void)
{
    return s_cur_cmd;
}

const uint8_t *app_spi_atcmd_dataph_payload(uint16_t *p_len)
{
    if (p_len != NULL)
    {
        *p_len = s_dataph_len;
    }
    return s_dataph_data;
}

void app_spi_atcmd_rearm_timeout(uint32_t timeout_ms)
{
    if (s_cur_cmd >= ATCMD_NUM)
    {
        return;
    }
    app_start_timer(&timer_handle_atcmd_resend, "atcmd timer",
                    atcmd_timer_id, UART_ATCMD_RESEND_TIMER, 0, false, timeout_ms);
}

void app_spi_atcmd_set_data_hooks(app_spi_atcmd_raw_rx_cb_t raw_cb,
                                  app_spi_atcmd_cmd_close_cb_t close_cb)
{
    s_raw_rx_hook  = raw_cb;
    s_cmd_close_cb = close_cb;
}

void app_spi_atcmd_trigger_send_flow(void)
{
    /* Defer onto the dedicated wifi_8711 task; the handler must not run in the
     * SPI RX parse / app-timer callback context. */
    T_WIFI_8711_MSG msg = {.event = WIFI_8711_EVENT_ATCMD_FLOW_CTRL, .buf = NULL};
    if (!app_send_msg_to_wifi_8711_task(&msg))
    {
        APP_PRINT_ERROR0("[wifi] atcmd flow msg send fail !");
    }
}

/** @brief Send the next queued command if the engine is idle, so at most one is
 *         in flight. A no-op while busy: safe to call after every queue_fill. */
void spi_atcmd_flow_ctrl_handler(void)
{
    if (s_cur_cmd != ATCMD_NUM)
    {
        APP_PRINT_INFO1("[wifi] busy, cur cmd=0x%x", s_cur_cmd);
        return;
    }

    T_AT_CMD_QUEUE *cmd_queue_pkt = (T_AT_CMD_QUEUE *)spi_atcmd_queue_peek(0);
    if (cmd_queue_pkt == NULL)
    {
        return;
    }

    T_SPI_ATCMD_TYPE cmd = cmd_queue_pkt->cmd;

    if (cmd >= ATCMD_NUM)
    {
        spi_atcmd_queue_flush(1);
        return;
    }

    APP_PRINT_INFO1("[wifi] sending cmd type: %d", cmd);

    /* Publish the data-phase payload before the command line goes out, so the
     * data path can push it the moment the module's prompt arrives. */
    if (at_cmd_table[cmd].has_data_phase)
    {
        s_dataph_data = cmd_queue_pkt->raw;
        s_dataph_len  = cmd_queue_pkt->raw_len;
    }
    else
    {
        s_dataph_data = NULL;
        s_dataph_len  = 0;
    }

    /* Claim the slot BEFORE the command goes out: the reply is parsed on this
     * same wifi_8711 task, but cur_cmd is what attributes it to this command,
     * and spi_atcmd_complete_current() below relies on it being set. */
    s_cur_cmd    = cmd;
    s_resend_cnt = 0;

    /* Fresh accumulator for this command's pre-OK reports. */
    memset(&s_cmd_result, 0, sizeof(s_cmd_result));
    s_result_cmd = cmd;

    if (!cmd_send(cmd, cmd_queue_pkt->param))
    {
        /* Could not even reach the wire (malloc / SPI error): fail the command
         * now rather than waiting out its full timeout. */
        APP_PRINT_ERROR1("[wifi] cmd type %d send fail", cmd);
        T_AT_CMD_RESULT result = {.state = AT_CMD_RSP_STATE_ERROR};
        spi_atcmd_complete_current(&result);
        return;
    }

    if (!at_cmd_table[cmd].wait_rsp)
    {
        /* Fire-and-forget: no response is expected, so complete right away and
         * let the next queued command go out. */
        T_AT_CMD_RESULT result = {.state = AT_CMD_RSP_STATE_OK};
        spi_atcmd_complete_current(&result);
        return;
    }

    app_start_timer(&timer_handle_atcmd_resend, "atcmd timer",
                    atcmd_timer_id, UART_ATCMD_RESEND_TIMER, 0, false,
                    at_cmd_table[cmd].timeout_ms);
}

/**
 * @brief Send one AT command as a SPI frame: [AT][len][prefix+param+CRLF][Cksum].
 *        The prefix comes from at_cmd_table.
 *
 * @param cmd      which command to send; supplies the prefix.
 * @param cmd_str  parameter tail; NULL means none (e.g. AT+WLDISCONN).
 * @return true if the frame was handed to the SPI layer.
 */
static bool cmd_send(T_SPI_ATCMD_TYPE cmd, const char *cmd_str)
{
    const char *prefix     = at_cmd_table[cmd].p_cmd;
    uint16_t    prefix_len = (uint16_t)strlen(prefix);
    uint16_t    param_len;

    if (cmd_str == NULL) { cmd_str = ""; }
    param_len = (uint16_t)strlen(cmd_str);

    /* Append CRLF only when the caller did not already supply it. */
    bool need_crlf = !(param_len >= 2 &&
                       cmd_str[param_len - 2] == '\r' && cmd_str[param_len - 1] == '\n');

    uint16_t raw_data_len = prefix_len + param_len + (need_crlf ? 2 : 0);
    uint16_t packet_len = SPI_FRAME_HDR_LEN + raw_data_len + SPI_FRAME_CKSUM_LEN;

    uint8_t *send_buf = (uint8_t *)os_mem_alloc(OS_MEM_TYPE_DATA, packet_len);
    if (send_buf == NULL)
    {
        APP_PRINT_ERROR0("Send Malloc Fail");
        return false;
    }

    send_buf[0] = SPI_PROTO_MAGIC_0;
    send_buf[1] = SPI_PROTO_MAGIC_1;
    send_buf[2] = raw_data_len & 0xFF;        // Len Low
    send_buf[3] = (raw_data_len >> 8) & 0xFF; // Len High

    uint16_t ofs = SPI_FRAME_HDR_LEN;
    memcpy(&send_buf[ofs], prefix, prefix_len);
    ofs += prefix_len;
    memcpy(&send_buf[ofs], cmd_str, param_len);
    ofs += param_len;
    if (need_crlf)
    {
        send_buf[ofs++] = '\r';
        send_buf[ofs++] = '\n';
    }

    uint8_t ret = app_spi_master_send_raw_data(send_buf, packet_len);

    os_mem_free(send_buf);

    if (ret != 0)
    {
        APP_PRINT_ERROR1("SPI Hardware Send Fail: %d", ret);
        return false;
    }

    return true;
}

bool app_spi_atcmd_send_raw_frame(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0) { return false; }

    /* Over the cap the slave drops the whole frame ("recv_len error"), losing
     * bytes the SENDRAW count still expects - so refuse instead. */
    if (len > SPI_FRAME_PAYLOAD_MAX)
    {
        APP_PRINT_ERROR2("[wifi] sendraw len %u over cap %u", len,
                         (uint32_t)SPI_FRAME_PAYLOAD_MAX);
        return false;
    }

    uint16_t packet_len = SPI_FRAME_HDR_LEN + len + SPI_FRAME_CKSUM_LEN;
    uint8_t *send_buf = (uint8_t *)os_mem_alloc(OS_MEM_TYPE_DATA, packet_len);
    if (send_buf == NULL)
    {
        APP_PRINT_ERROR0("[wifi] sendraw malloc fail");
        return false;
    }

    send_buf[0] = SPI_PROTO_MAGIC_0;
    send_buf[1] = SPI_PROTO_MAGIC_1;
    send_buf[2] = len & 0xFF;
    send_buf[3] = (len >> 8) & 0xFF;
    memcpy(&send_buf[SPI_FRAME_HDR_LEN], data, len);

    uint8_t ret = app_spi_master_send_raw_data(send_buf, packet_len);
    os_mem_free(send_buf);

    if (ret != 0)
    {
        APP_PRINT_ERROR1("[wifi] sendraw hw send fail: %d", ret);
        return false;
    }
    return true;
}

static void spi_atcmd_timeout_cb(uint8_t timer_evt, uint16_t param)
{
    APP_PRINT_TRACE2("spi_atcmd_timeout_cb: timer_id %d, param %d", timer_evt, param);

    switch (timer_evt)
    {
    case UART_ATCMD_RESEND_TIMER:
        {
            app_stop_timer(&timer_handle_atcmd_resend);
            if (s_resend_cnt >= ATCMD_RESEND_CNT)
            {
                /* Resend budget spent: report TIMEOUT to the bound callback (and
                 * close the data phase on the way out), then start the next. */
                s_rx_cnt = 0;   /* a half-received line must not prefix the next */
                T_AT_CMD_RESULT result = {.state = AT_CMD_RSP_STATE_TIMEOUT};
                spi_atcmd_complete_current(&result);
            }
            else
            {
                s_resend_cnt++;
                // TODO: Not implemented
                app_spi_atcmd_trigger_send_flow();
            }
        }
        break;
    default:
        break;
    }
}

/*============================================================================*
 *                 Per-line handling: attribute, read, complete
 *============================================================================*/

/** @brief How a received line relates to the in-flight command. */
typedef enum
{
    LINE_DATA,          /* a data/report row, the command is still running */
    LINE_OK,            /* "OK": the command succeeded                     */
    LINE_ERROR,         /* "ERROR" / "ERROR:<n>": the command failed       */
} at_line_kind_t;

/**
 * @brief Classify one line and, for "ERROR:<n>", read out <n>.
 * @note  Matched from the START, not strstr: an SSID may contain "OK".
 *
 * @param p_param   the received line, NUL-terminated.
 * @param p_err     receives the code (0 for a bare "ERROR"); may be NULL.
 * @return which of the three kinds of line this is.
 */
static at_line_kind_t rsp_classify_line(const char *p_param, uint8_t *p_err)
{
    if (p_err != NULL) { *p_err = 0; }

    /* A batched frame can leave a blank that would hide the "OK". */
    while (*p_param == ' ' || *p_param == '\t') { p_param++; }

    if (strncmp(p_param, ATCMD_RSP_OK, strlen(ATCMD_RSP_OK)) == 0)
    {
        return LINE_OK;
    }

    if (strncmp(p_param, ATCMD_RSP_ERR, strlen(ATCMD_RSP_ERR)) != 0)
    {
        return LINE_DATA;
    }

    /* atoi() on a missing tail yields 0 = "no code reported". */
    const char *p_colon = strchr(p_param, ':');
    if (p_err != NULL && p_colon != NULL)
    {
        *p_err = (uint8_t)atoi(p_colon + 1);
    }
    return LINE_ERROR;
}

/**
 * @brief What an "ERROR:<n>" means for the command that got it: the same <n> is
 *        a different failure per command.
 * @note  Logging only - code that must ACT reads result->err_code.
 *
 * @param cmd  the command that failed.
 * @param err  its reported code; 0 when the module sent a bare "ERROR".
 * @return a short human-readable reason, never NULL.
 */
static const char *rsp_err_reason(T_SPI_ATCMD_TYPE cmd, uint8_t err)
{
    if (err == 0)                { return "no code reported"; }
    if (err == AT_ERR_PARAM)     { return "bad or missing parameter"; }

    switch (cmd)
    {
    case ATCMD_WLCONN:
        if (err == AT_ERR_WLCONN_AUTH)     { return "auth failed (wrong password)"; }
        if (err == AT_ERR_WLCONN_NO_AP)    { return "SSID not found"; }
        break;
    case ATCMD_SKTSERVER:
        if (err == AT_ERR_SKTSERVER_BIND)  { return "port busy or listen failed"; }
        break;
    case ATCMD_SKTCLIENT:
        if (err == AT_ERR_SKTCLIENT_CONNECT) { return "connect to server failed"; }
        break;
    case ATCMD_SENDRAW:
        if (err == AT_ERR_SENDRAW_SHORT)   { return "fewer bytes sent than declared"; }
        break;
    default:
        break;
    }
    return "unknown code";
}

/**
 * @brief Read the IP out of a "wifi got ip" report and publish it.
 *        Format: [$]wifi got ip: "172.20.10.4"
 */
static void process_got_ip_event(char *p_str)
{
    T_AT_IP_ADDR ip_data = {0};
    int ip[4] = {0};

    char *p_start = strchr(p_str, '"');

    if (p_start != NULL)
    {
        p_start++;

        if (sscanf(p_start, "%d.%d.%d.%d", &ip[0], &ip[1], &ip[2], &ip[3]) == 4)
        {
            ip_data.octets[0] = (uint8_t)ip[0];
            ip_data.octets[1] = (uint8_t)ip[1];
            ip_data.octets[2] = (uint8_t)ip[2];
            ip_data.octets[3] = (uint8_t)ip[3];

            APP_PRINT_INFO4("[wifi] process_got_ip_event: IP %d.%d.%d.%d",
                            ip_data.octets[0], ip_data.octets[1],
                            ip_data.octets[2], ip_data.octets[3]);

            /* Precedes the WLCONN OK, so its cb reports IP with verdict. */
            s_cmd_result.ip     = ip_data;
            s_cmd_result.has_ip = true;

            notify_at_evt(AT_EVT_WIFI_GOT_IP, (uint8_t *)&ip_data, sizeof(T_AT_IP_ADDR));
            return;
        }
    }

    APP_PRINT_WARN1("[wifi] process_got_ip_event: Parse IP Failed: %s", TRACE_STRING(p_str));
}

/** @brief "wifi connected": association up, DHCP pending.
 *  @note  A mid-flight detail, so recorded for the cb, not broadcast. */
static void process_wifi_connected_event(void)
{
    APP_PRINT_INFO0("[wifi] wifi connected: link up, waiting for DHCP");
}

static void process_unsolicited_msg(char *p_param, uint16_t len)
{
    if (strstr(p_param, "ATCMD READY"))
    {
        /* Boot banner as its own event, so the connect fires exactly on ready:
         * the old blind ~2s wait raced the ~7s cold boot. */
        APP_PRINT_INFO0("[wifi] module boot banner: ATCMD READY");
        notify_at_evt(AT_EVT_MODULE_READY, NULL, 0);
    }
    else if (strstr(p_param, "wifi got ip"))
    {
        process_got_ip_event(p_param);
    }
    else if (strstr(p_param, "wifi connected"))
    {
        process_wifi_connected_event();
    }
    else if (strstr(p_param, "wifi disconnected"))
    {
        notify_at_evt(AT_EVT_WIFI_DISCONNECTED, NULL, 0);
    }
    else
    {
        notify_at_evt(AT_EVT_UNKNOWN_DATA, (uint8_t *)p_param, len);
    }
}

/**
 * @brief The generic verdict every handler falls back to: classify the line and,
 *        if it is terminal, record the code and end the command.
 * @note  err_code / p_rsp land in s_cmd_result, which
 *        spi_atcmd_complete_current() hands to the command's done_cb.
 *
 * @param p_param  the received line.
 * @return DONE_OK / DONE_ERROR for a terminal line, else NOT_HANDLED.
 */
static T_AT_CMD_RSP_RESULT rsp_notify_status(char *p_param)
{
    uint8_t        err_code = 0;
    at_line_kind_t kind     = rsp_classify_line(p_param, &err_code);

    if (kind == LINE_DATA)
    {
        return AT_CMD_RSP_NOT_HANDLED;
    }

    s_cmd_result.err_code = err_code;
    return (kind == LINE_OK) ? AT_CMD_RSP_DONE_OK : AT_CMD_RSP_DONE_ERROR;
}

/**
 * @brief Default generic OK/ERROR handler.
 * @note  SKTCFG/SKTDEL ERROR:1 = bad param or already gone; SKTCLIENT ERROR:3 =
 *        refused or timed out. SENDRAW's ">>>" belongs to the data path.
 */
static T_AT_CMD_RSP_RESULT rsp_status(char *p_param)
{
    return rsp_notify_status(p_param);
}

/**
 * @brief AT+WLCONN: its progress reports precede the terminal line.
 * @note  Normally prefixed "[$]" and already handled; these branches are the
 *        fallback for firmware that omits the prefix.
 */
static T_AT_CMD_RSP_RESULT rsp_WLCONN(char *p_param)
{
    T_AT_CMD_RSP_RESULT result = rsp_notify_status(p_param);
    if (result != AT_CMD_RSP_NOT_HANDLED)
    {
        return result;
    }

    if (strstr(p_param, "wifi connected"))
    {
        process_wifi_connected_event();
        return AT_CMD_RSP_IN_PROGRESS;
    }

    if (strstr(p_param, "wifi got ip"))
    {
        process_got_ip_event(p_param);
        return AT_CMD_RSP_IN_PROGRESS;
    }

    return AT_CMD_RSP_NOT_HANDLED;
}

/**
 * @brief AT+WLDISCONN: "wifi disconnected" then the terminal line.
 * @note  ERROR:1 = already down or teardown failed; benign either way.
 */
static T_AT_CMD_RSP_RESULT rsp_WLDISCONN(char *p_param)
{
    T_AT_CMD_RSP_RESULT result = rsp_notify_status(p_param);
    if (result != AT_CMD_RSP_NOT_HANDLED)
    {
        return result;
    }

    if (strstr(p_param, "wifi disconnected"))
    {
        notify_at_evt(AT_EVT_WIFI_DISCONNECTED, NULL, 0);
        return AT_CMD_RSP_IN_PROGRESS;
    }

    return AT_CMD_RSP_NOT_HANDLED;
}

/**
 * @brief AT+SKTSTATE: the ONE command with real data rows, one per live socket.
 * @note  Each row is forwarded so a listener can enumerate the links.
 */
static T_AT_CMD_RSP_RESULT rsp_SKTSTATE(char *p_param)
{
    T_AT_CMD_RSP_RESULT result = rsp_notify_status(p_param);
    if (result != AT_CMD_RSP_NOT_HANDLED)
    {
        return result;
    }

    APP_PRINT_INFO1("[wifi] SKTSTATE link: %s", TRACE_STRING(p_param));
    notify_at_evt(AT_EVT_UNKNOWN_DATA, (uint8_t *)p_param, strlen(p_param));
    return AT_CMD_RSP_IN_PROGRESS;
}

/** @brief Did the handler end the command? Only these two advance the queue. */
static bool spi_atcmd_result_is_done(T_AT_CMD_RSP_RESULT result)
{
    return result == AT_CMD_RSP_DONE_OK || result == AT_CMD_RSP_DONE_ERROR;
}

/**
 * @brief Dispatch one received line to the in-flight command's handler.
 * @note  No prefix scan over the whole table (the UART engine's p_rsp loop): the
 *        8711 answers a bare "OK", so a line can only be the in-flight command's.
 *
 * @param p_line    the received line, NUL-terminated.
 * @param line_len  its length, for the unsolicited-report listeners.
 * @return that command's verdict, or NOT_HANDLED if the line was not terminal.
 */
static T_AT_CMD_RSP_RESULT process_response_line(char *p_line, uint16_t line_len)
{
    T_SPI_ATCMD_TYPE cur = app_spi_atcmd_cur_cmd();

    /* Synced before ANY read of the line: WLCONN's "[$]" reports write into the
     * accumulator before its OK, and a later reset would wipe them. */
    if (cur != s_result_cmd)
    {
        memset(&s_cmd_result, 0, sizeof(s_cmd_result));
        s_result_cmd = cur;
    }

    /* Checked first: a "[$]" report can contain "OK" and would complete early. */
    if (strstr(p_line, ATCMD_UNSOLICITED_PREFIX) != NULL || cur >= ATCMD_NUM)
    {
        process_unsolicited_msg(p_line, line_len);
        return AT_CMD_RSP_NOT_HANDLED;
    }

    T_AT_CMD_RSP rsp_func = at_cmd_table[cur].rsp_func;
    T_AT_CMD_RSP_RESULT result = AT_CMD_RSP_NOT_HANDLED;

    if (rsp_func != NULL)
    {
        result = rsp_func(p_line);
    }

    /* NOT_HANDLED = the command disowned the line, so report it rather than drop
     * it: firmware may omit the "[$]" prefix on a spontaneous report. */
    if (result == AT_CMD_RSP_NOT_HANDLED)
    {
        process_unsolicited_msg(p_line, line_len);
    }

    return result;
}

/**
 * @brief Handle one assembled line: dispatch it, then complete the command if
 *        that line was its verdict.
 */
static void at_rsp_on_line(uint8_t *p_data, uint16_t len)
{
    /* Log what the module reports. Suppressed during the downlink TP test,
     * where every line would be raw flood data. */
    if (!spi_atcmd_bulk_rx_quiet())
    {
        APP_PRINT_INFO1("[wifi] << %s", TRACE_STRING(p_data));
    }

    T_SPI_ATCMD_TYPE    cur    = app_spi_atcmd_cur_cmd();
    T_AT_CMD_RSP_RESULT result = process_response_line((char *)p_data, len);

    if (!spi_atcmd_result_is_done(result))
    {
        return;
    }

    if (result == AT_CMD_RSP_DONE_ERROR)
    {
        APP_PRINT_ERROR3("[wifi] CMD %d failed: ERROR:%d (%s)", cur,
                         s_cmd_result.err_code,
                         TRACE_STRING(rsp_err_reason(cur, s_cmd_result.err_code)));
    }
    else
    {
        APP_PRINT_INFO1("[wifi] CMD %d OK, trigger next", cur);
    }

    /* The handler already recorded p_rsp / err_code; add the verdict, fire the
     * bound done_cb and start the next command. */
    T_AT_CMD_RESULT cmd_result = s_cmd_result;
    cmd_result.state = (result == AT_CMD_RSP_DONE_OK) ? AT_CMD_RSP_STATE_OK
                       : AT_CMD_RSP_STATE_ERROR;
    cmd_result.p_rsp = (const char *)p_data;
    spi_atcmd_complete_current(&cmd_result);
}

/**
 * @brief Copy one line out of the assembly buffer, NUL-terminate it and hand it
 *        to at_rsp_on_line().
 * @note  Copied out rather than terminated in place: a handler may queue the
 *        next command, whose reply would land in s_rx_buf mid-dispatch.
 *
 * @param start_idx  where the line starts in s_rx_buf.
 * @param line_len   its length, newline already stripped; 0 is ignored.
 */
static void atcmd_emit_line(uint16_t start_idx, uint16_t line_len)
{
    if (line_len == 0)
    {
        return;
    }

    uint8_t *p_line = os_mem_alloc(OS_MEM_TYPE_DATA, line_len + 1);  /* +1: NUL */
    if (p_line == NULL)
    {
        return;
    }

    memcpy(p_line, &s_rx_buf[start_idx], line_len);
    p_line[line_len] = '\0';

    at_rsp_on_line(p_line, line_len);

    os_mem_free(p_line);
}

/**
 * @brief Split the buffered bytes into CRLF-terminated lines, each handed to
 *        at_rsp_on_line(). Single O(n) pass, as in the UART engine.
 * @note  Whatever follows the last newline stays buffered for the next frame,
 *        unless it already carries a terminal OK / ERROR (see step 5).
 */
static void atcmd_parser_process(void)
{
    if (s_rx_cnt == 0) { return; }

    /* The data path gets the un-split bytes first: the tt marker ">>>" carries no
     * CRLF and would never become a line. Parsing continues either way - the
     * terminal OK can follow in the same frame. */
    if (s_raw_rx_hook != NULL)
    {
        s_raw_rx_hook(s_rx_buf, &s_rx_cnt);
        if (s_rx_cnt == 0) { return; }
    }

    uint16_t processed_len = 0;
    uint16_t start_idx = 0;
    uint16_t i;

    for (i = 0; i < s_rx_cnt; i++)
    {
        /* 1. Skip the newlines a previous line left behind: the module pads with
         *    bare CRs and blank lines, which would emit empty lines. */
        while (start_idx < s_rx_cnt &&
               (s_rx_buf[start_idx] == '\r' || s_rx_buf[start_idx] == '\n'))
        {
            start_idx++;
            i = start_idx;
        }

        if (start_idx >= s_rx_cnt)
        {
            processed_len = s_rx_cnt;    /* padding only: consume the lot */
            break;
        }

        /* 2. Cut at the newline, dropping the CR of a CRLF. */
        if (s_rx_buf[i] == '\n')
        {
            uint16_t end_idx = i;
            if (end_idx > 0 && s_rx_buf[end_idx - 1] == '\r')
            {
                end_idx--;
            }

            /* 3. Hand out the line, then step past the newline. */
            atcmd_emit_line(start_idx, end_idx - start_idx);

            processed_len = i + 1;
            start_idx = processed_len;
        }
    }

    /* A handler may reset the engine (see spi_atcmd_complete_current), which
     * empties the buffer under us: the offsets below are then stale, and the
     * subtraction would wrap into a buffer-sized memmove. */
    if (s_rx_cnt < processed_len)
    {
        s_rx_cnt = 0;
        return;
    }

    /* 4. Compact: the half line after the last newline waits for the next frame. */
    if (processed_len > 0)
    {
        uint16_t remain_len = s_rx_cnt - processed_len;
        if (remain_len > 0)
        {
            memmove(s_rx_buf, &s_rx_buf[processed_len], remain_len);
        }
        s_rx_cnt = remain_len;
        /* The leftover now starts at index 0, so the no-newline branch below must
         * scan from there: start_idx still holds the stale pre-memmove offset. */
        start_idx = 0;
    }

    /* 5. Terminal line with no newline of its own ("...socket:0\r\nOK"): waiting
     *    for one would stall the command until its timeout. */
    if (s_rx_cnt > 0 && start_idx < s_rx_cnt)
    {
        s_rx_buf[s_rx_cnt] = '\0';      /* fits: the fill stops at FILL_MAX */

        if (strstr((char *)&s_rx_buf[start_idx], ATCMD_RSP_OK) != NULL ||
            strstr((char *)&s_rx_buf[start_idx], ATCMD_RSP_ERR) != NULL)
        {
            atcmd_emit_line(start_idx, s_rx_cnt - start_idx);
            s_rx_cnt = 0;
        }
    }

    /* 6. A line longer than the buffer is not an AT response: drop it, rather
     *    than wedge the parser on bytes that can never produce a newline. */
    if (s_rx_cnt >= AT_RX_FILL_MAX)
    {
        APP_PRINT_WARN0("[wifi] RX Buf Full without newline, clear!");
        s_rx_cnt = 0;
    }
}

/**
 * @brief The AT-text share of the RX stream: buffer it and split it into lines.
 * @note  Frame unpacking, the inbound-data split and the bulk tap happen one
 *        layer down, in app_spi_common.c's single receive callback.
 */
static void spi_atcmd_rcv_cb(const uint8_t *payload, uint16_t payload_len)
{
    if (payload == NULL || payload_len == 0)
    {
        return;
    }

    if (s_rx_cnt + payload_len > AT_RX_FILL_MAX)
    {
        APP_PRINT_ERROR2("[wifi] at rx buf full! cur:%d, add:%d", s_rx_cnt, payload_len);
        s_rx_cnt = 0;
    }

    /* Clamp to the space left: a frame that big is filtered by the dispatcher's
     * tap, but never let a stale s_rx_cnt turn a long line into an overflow. */
    uint16_t copy_len = payload_len;
    if (copy_len > AT_RX_FILL_MAX - s_rx_cnt)
    {
        copy_len = AT_RX_FILL_MAX - s_rx_cnt;
    }

    memcpy(s_rx_buf + s_rx_cnt, payload, copy_len);
    s_rx_cnt += copy_len;

    atcmd_parser_process();
}

/*============================================================================*
 *                         Queueing and lifecycle
 *============================================================================*/

bool app_spi_atcmd_queue_fill(T_SPI_ATCMD_TYPE cmd, const char *param,
                              const uint8_t *raw, uint16_t raw_len,
                              app_spi_atcmd_done_cb_t done_cb, void *p_ctx)
{
    APP_PRINT_TRACE2("[wifi] app_spi_atcmd_queue_fill: cmd %d, cb %d", cmd, (done_cb != NULL));
    T_AT_CMD_QUEUE *cmd_queue_pkt;
    uint16_t param_len = 1;

    if (cmd >= ATCMD_NUM)
    {
        APP_PRINT_ERROR1("[wifi] atcmd queue fill: bad cmd %d", cmd);
        return false;
    }
    if (raw == NULL) { raw_len = 0; }
    if (param != NULL)
    {
        param_len += strlen(param);
    }

    /* The payload is COPIED onto the node, not referenced: it is only read much
     * later, at the ">>>" prompt. Callers build successive frames in one static
     * scratch buffer (spi_file_upload's s_tx_buf), and the upload path can queue
     * two frames back to back, so keeping a pointer made the first command send
     * the second one's bytes. Bulk/blast SENDRAW passes raw == NULL and so is
     * unaffected - those payloads are still generated straight into the DMA buf. */
    cmd_queue_pkt = (T_AT_CMD_QUEUE *)os_mem_alloc(OS_MEM_TYPE_DATA,
                                                   sizeof(T_AT_CMD_QUEUE) + param_len + raw_len);
    if (cmd_queue_pkt == NULL)
    {
        APP_PRINT_ERROR0("[wifi] uart atcmd queue fill get buffer error");
        return false;
    }

    cmd_queue_pkt->cmd = cmd;
    /* The cb travels with the queue node, so two modules can queue the same
     * command with different completion handlers. */
    cmd_queue_pkt->done_cb = done_cb;
    cmd_queue_pkt->p_ctx   = p_ctx;
    cmd_queue_pkt->raw_len = raw_len;
    memset(cmd_queue_pkt->param, 0, param_len);
    if (param_len > 1)
    {
        memcpy(cmd_queue_pkt->param, param, param_len - 1);
    }
    /* Payload sits right after the NUL-terminated param tail on the same node. */
    if (raw_len > 0)
    {
        uint8_t *p_raw = (uint8_t *)cmd_queue_pkt->param + param_len;
        memcpy(p_raw, raw, raw_len);
        cmd_queue_pkt->raw = p_raw;
    }
    else
    {
        cmd_queue_pkt->raw = NULL;
    }
    os_queue_in(&at_cmd_queue, cmd_queue_pkt);

    return true;
}

void app_spi_atcmd_reset(void)
{
    /* Clear the transient state (in-flight cmd, queue, half-received line) so a
     * rebooted 8711's banner is not misrouted. Listeners stay registered. */
    app_stop_timer(&timer_handle_atcmd_resend);

    T_SPI_ATCMD_TYPE closed_cmd = s_cur_cmd;

    s_cur_cmd     = ATCMD_NUM;
    s_resend_cnt  = 0;
    s_dataph_data = NULL;
    s_dataph_len  = 0;
    s_rx_cnt      = 0;
    s_result_cmd  = ATCMD_NUM;
    memset(&s_cmd_result, 0, sizeof(s_cmd_result));

    /* The whole session is gone, not just one command: the data path drops any
     * armed push and its half-reassembled inbound record. */
    if (s_cmd_close_cb != NULL)
    {
        s_cmd_close_cb(closed_cmd, true);
    }

    /* Drop every queued command, reporting TIMEOUT to each bound callback first
     * so no caller is stranded waiting on a command that was discarded. */
    for (uint16_t guard = 0; at_cmd_queue.count > 0 && guard < 64; guard++)
    {
        T_AT_CMD_QUEUE *pkt = (T_AT_CMD_QUEUE *)os_queue_out(&at_cmd_queue);
        if (pkt == NULL) { break; }

        app_spi_atcmd_done_cb_t cb  = pkt->done_cb;
        void                   *ctx = pkt->p_ctx;
        os_mem_free(pkt);
        if (cb != NULL)
        {
            /* Never sent, so it returned nothing: verdict only. */
            T_AT_CMD_RESULT result = {.state = AT_CMD_RSP_STATE_TIMEOUT};
            cb(&result, ctx);
        }
    }
    spi_atcmd_queue_flush(at_cmd_queue.count);   /* anything a cb re-queued */

    APP_PRINT_INFO0("[wifi] app_spi_atcmd_reset: AT engine state cleared");
}

void app_spi_atcmd_init(void)
{
    if (atcmd_timer_id == 0)
    {
        app_timer_reg_cb(spi_atcmd_timeout_cb, &atcmd_timer_id);
    }

    os_queue_init(&at_cmd_queue);
    s_rx_cnt     = 0;
    s_cur_cmd    = ATCMD_NUM;
    s_result_cmd = ATCMD_NUM;

    /* The frame dispatcher owns the SPI receive callback; the engine only claims
     * the AT-text share of it. */
    app_spi_rx_set_at_handler(spi_atcmd_rcv_cb);
    app_spi_rx_init();

    APP_PRINT_INFO0("[wifi] atcmd module initialized (SPI Mode)");
}
