/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */


#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <zephyr/fs/fs.h>
#include "trace.h"
#include "app_uart_atcmd.h"
#include "app_wifi_uart.h"
#include <zephyr/drivers/uart.h>
#include "os_mem.h"
#include "wifi_app.h"
#include "os_queue.h"
#include "app_timer.h"
#include "app_wifi_uart.h"
#include "wifi_transport.h"


// Configuration
#define MIN_RSP_LEN             2
#define MAX_RSP_LEN             512
#define ATCMD_RSP_OK            "OK"
#define ATCMD_RSP_ERROR         "ERROR"
#define ATCMD_RESEND_CNT        0       // 0 = no resend

// Timer event
typedef enum
{
    UART_ATCMD_RESEND_TIMER = 0x00,
} T_UART_ATCMD_TIMER;

// Global variables
static T_AT_CMD             at_cmd_t = {.cur_cmd = ATCMD_NUM, .resend_cnt = 0, .rx_cnt = 0};
static T_OS_QUEUE           at_cmd_queue;
static uint8_t              atcmd_timer_id = 0;
static uint8_t              timer_handle_atcmd_resend = 0;
static app_uart_atcmd_cb_t   g_at_cb_array[WIFI_TRANSPORT_MAX_CBS] = {NULL};
static uint8_t               g_at_cb_count = 0;
static wifi_at_result_t      s_cmd_result;
static char                  s_cur_cmd_str[128];

// Forward declarations
static bool cmd_send(T_ATCMD_TYPE cmd, const char *cmd_str);
static void atcmd_parser_process(void);
static void process_unsolicited_msg(char *p_param, uint16_t len);
static void notify_at_evt(T_AT_EVT_TYPE evt, void *p_data, uint16_t len);
static void *uart_atcmd_queue_peek(int offset);
static void uart_atcmd_timeout_cb(uint8_t timer_evt, uint16_t param);
static T_AT_CMD_RSP_RESULT process_response_line(char *p_line, uint16_t line_len);
static void uart_atcmd_complete_current(wifi_at_rsp_state_t state, const char *p_rsp);

// Response handlers
static T_AT_CMD_RSP_RESULT rsp_status(char *p_param);
static T_AT_CMD_RSP_RESULT rsp_ATWS(char *p_param);
static T_AT_CMD_RSP_RESULT rsp_ATPN(char *p_param);
static T_AT_CMD_RSP_RESULT rsp_ATPW(char *p_param);
static T_AT_CMD_RSP_RESULT rsp_ATPA(char *p_param);
static T_AT_CMD_RSP_RESULT rsp_ATPI(char *p_param);
static T_AT_CMD_RSP_RESULT rsp_ATPS(char *p_param);
static T_AT_CMD_RSP_RESULT rsp_ATWT(char *p_param);
static T_AT_CMD_RSP_RESULT rsp_ATST(char *p_param);
static T_AT_CMD_RSP_RESULT rsp_ATWD(char *p_param);


/**
 * @brief AT Command Table: {command, response_prefix, response_handler, timeout}
 *
 * static: the SPI engine defines a same-named table, so external linkage here
 * would collide on any board that ever enabled both transports.
 */
static const T_AT_CMD_TABLE_ENTRY at_cmd_table[ATCMD_NUM] =
{
    [ATCMD_ATWS] = {.p_cmd = "ATWS",    .p_rsp = "[ATWS]",  .rsp_func = rsp_ATWS,    .timeout_ms = 20000},
    [ATCMD_ATW0] = {.p_cmd = "ATW0=",   .p_rsp = "[ATW0]",  .rsp_func = rsp_status,  .timeout_ms = 10000},
    [ATCMD_ATW1] = {.p_cmd = "ATW1=",   .p_rsp = "[ATW1]",  .rsp_func = rsp_status,  .timeout_ms = 10000},
    [ATCMD_ATWC] = {.p_cmd = "ATWC",    .p_rsp = "[ATWC]",  .rsp_func = rsp_status,  .timeout_ms = 30000},
    [ATCMD_ATWT] = {.p_cmd = "ATWT=",   .p_rsp = "[ATWT]",  .rsp_func = rsp_ATWT,   .timeout_ms = 60000},
    [ATCMD_ATPN] = {.p_cmd = "ATPN=",   .p_rsp = "[ATPN]",  .rsp_func = rsp_ATPN,   .timeout_ms = 20000},
    [ATCMD_ATPW] = {.p_cmd = "ATPW=",   .p_rsp = "[ATPW]",  .rsp_func = rsp_ATPW,   .timeout_ms = 20000},
    [ATCMD_ATPA] = {.p_cmd = "ATPA=",   .p_rsp = "[ATPA]",  .rsp_func = rsp_ATPA,   .timeout_ms = 20000},
    [ATCMD_ATPI] = {.p_cmd = "ATPI",    .p_rsp = "[ATPI]",  .rsp_func = rsp_ATPI,   .timeout_ms = 20000},
    [ATCMD_ATPS] = {.p_cmd = "ATPS=",   .p_rsp = "[ATPS]",  .rsp_func = rsp_ATPS,   .timeout_ms = 20000},
    [ATCMD_ATSL] = {.p_cmd = "ATSL=",   .p_rsp = "[ATSL]",  .rsp_func = rsp_status,  .timeout_ms = 10000},
    [ATCMD_ATWO] = {.p_cmd = "ATWO=",   .p_rsp = "[ATWO]",  .rsp_func = rsp_status,  .timeout_ms = 10000},
    [ATCMD_ATSD] = {.p_cmd = "ATSD=",   .p_rsp = "[ATSD]",  .rsp_func = rsp_status,  .timeout_ms = 30000},
    [ATCMD_ATST]   = {.p_cmd = "ATST=", .p_rsp = "[ATST]",  .rsp_func = rsp_ATST,    .timeout_ms = 10000},
    [ATCMD_ATWD]   = {.p_cmd = "ATWD",  .p_rsp = "[ATWD]",  .rsp_func = rsp_ATWD,    .timeout_ms = 10000},
};

/*****************************************************************************
 * Event Dispatch
 *****************************************************************************/

static void notify_at_evt(T_AT_EVT_TYPE evt, void *p_data, uint16_t len)
{
    for (uint8_t i = 0; i < g_at_cb_count; i++)
    {
        if (g_at_cb_array[i] != NULL)
        {
            g_at_cb_array[i](evt, p_data, len);
        }
    }
}

bool app_uart_atcmd_register_callback(app_uart_atcmd_cb_t cb)
{
    if (cb == NULL || g_at_cb_count >= WIFI_TRANSPORT_MAX_CBS)
    {
        return false;
    }

    g_at_cb_array[g_at_cb_count++] = cb;
    return true;
}

/*****************************************************************************
 * Queue Management
 *****************************************************************************/

static void *uart_atcmd_queue_peek(int offset)
{
    void *cmd_queue_pkt = os_queue_peek(&at_cmd_queue, offset);
    return cmd_queue_pkt;
}

bool app_uart_atcmd_queue_fill(T_ATCMD_TYPE cmd, const char *param,
                               app_uart_atcmd_done_cb_t done_cb, void *p_ctx)
{
    if (cmd >= ATCMD_NUM)
    {
        APP_PRINT_ERROR1("[uart_atcmd] invalid cmd: %d", cmd);
        return false;
    }

    T_AT_CMD_QUEUE *cmd_queue_pkt;
    uint16_t param_len = 1;  // For null terminator

    if (param != NULL)
    {
        param_len += strlen(param);
    }

    cmd_queue_pkt = (T_AT_CMD_QUEUE *)os_mem_alloc(OS_MEM_TYPE_DATA,
                                                   sizeof(T_AT_CMD_QUEUE) + param_len);
    if (cmd_queue_pkt == NULL)
    {
        APP_PRINT_ERROR0("[uart_atcmd] queue fill: malloc failed");
        return false;
    }

    cmd_queue_pkt->cmd = cmd;
    cmd_queue_pkt->done_cb = done_cb;
    cmd_queue_pkt->p_ctx = p_ctx;
    memset(cmd_queue_pkt->param, 0, param_len);

    if (param != NULL && param_len > 1)
    {
        memcpy(cmd_queue_pkt->param, param, param_len - 1);
    }

    os_queue_in(&at_cmd_queue, cmd_queue_pkt);
    APP_PRINT_TRACE1("[uart_atcmd] queue fill: cmd %d", cmd);

    return true;
}

/*****************************************************************************
 * Command Send
 *****************************************************************************/

static bool cmd_send(T_ATCMD_TYPE cmd, const char *cmd_str)
{
    if (cmd >= ATCMD_NUM)
    {
        APP_PRINT_ERROR1("[uart_atcmd] cmd_send: invalid cmd %d", cmd);
        return false;
    }

    uint16_t cmd_len = strlen(at_cmd_table[cmd].p_cmd);
    uint16_t param_len = (cmd_str != NULL) ? strlen(cmd_str) : 0;
    uint16_t total_len = cmd_len + param_len + 2;  // +2 for \r\n

    uint8_t *send_buf = (uint8_t *)os_mem_alloc(OS_MEM_TYPE_DATA, total_len);
    if (send_buf == NULL)
    {
        APP_PRINT_ERROR0("[uart_atcmd] cmd_send: malloc failed");
        return false;
    }

    // Build command: CMD + PARAM
    memcpy(send_buf, at_cmd_table[cmd].p_cmd, cmd_len);
    if (param_len > 0)
    {
        memcpy(send_buf + cmd_len, cmd_str, param_len);
    }
    send_buf[total_len - 2] = '\r';
    send_buf[total_len - 1] = '\n';

    // Remember the full command string so the matching response can be paired with it
    snprintf(s_cur_cmd_str, sizeof(s_cur_cmd_str), "%s%s",
             at_cmd_table[cmd].p_cmd, cmd_str ? cmd_str : "");

    APP_PRINT_INFO1("[uart_atcmd] TX cmd: %s", TRACE_STRING(s_cur_cmd_str));

    bool ret = atcmd_send(send_buf, total_len);
    os_mem_free(send_buf);

    return ret;
}

/*****************************************************************************
 * Response Parser (original app_uart_atcmd mechanism)
 *****************************************************************************/

/**
 * @brief Parse received AT response
 * This is the optimized O(n) parser from app_uart_atcmd
 */
static bool uart_atcmd_result_is_done(T_AT_CMD_RSP_RESULT result)
{
    return result == AT_CMD_RSP_DONE_OK || result == AT_CMD_RSP_DONE_ERROR;
}

/**
 * @brief Single exit point for the in-flight command: stop the resend timer, drop
 *        its queue node (which owns the cb) and let the next command go out.
 */
static void uart_atcmd_complete_current(wifi_at_rsp_state_t state, const char *p_rsp)
{
    T_AT_CMD_QUEUE *pkt = (T_AT_CMD_QUEUE *)os_queue_out(&at_cmd_queue);
    app_uart_atcmd_done_cb_t done_cb = pkt ? pkt->done_cb : NULL;
    void *p_ctx = pkt ? pkt->p_ctx : NULL;
    wifi_at_result_t result = s_cmd_result;

    APP_PRINT_INFO3("[uart_atcmd] CMD: %s finished, state=%d, RSP: %s",
                    TRACE_STRING(s_cur_cmd_str), state, TRACE_STRING(p_rsp));

    app_stop_timer(&timer_handle_atcmd_resend);
    at_cmd_t.cur_cmd = ATCMD_NUM;
    at_cmd_t.resend_cnt = 0;

    result.state = state;
    result.p_rsp = p_rsp;

    if (pkt != NULL)
    {
        os_mem_free(pkt);
    }
    if (done_cb != NULL)
    {
        done_cb(&result, p_ctx);
    }

    app_uart_atcmd_trigger_send_flow();
}

/**
 * @brief Dispatch one received line to the owning command's handler.
 *
 * @return the verdict of the CURRENT command only; responses belonging to other
 *         commands are still handled but never complete the in-flight one.
 */
static T_AT_CMD_RSP_RESULT process_response_line(char *p_line, uint16_t line_len)
{
    T_AT_CMD_RSP_RESULT current_result = AT_CMD_RSP_NOT_HANDLED;
    bool handled = false;
    bool prefix_matched = false;

    for (uint16_t cmd_idx = 0; cmd_idx < ATCMD_NUM; cmd_idx++)
    {
        const char *p_rsp = at_cmd_table[cmd_idx].p_rsp;
        char *p_match;

        if (p_rsp == NULL || (p_match = strstr(p_line, p_rsp)) == NULL)
        {
            continue;
        }

        prefix_matched = true;
        bool is_current = (at_cmd_t.cur_cmd == cmd_idx);
        T_AT_CMD_RSP_RESULT result = AT_CMD_RSP_NOT_HANDLED;

        if (is_current)
        {
            APP_PRINT_INFO2("[uart_atcmd] CMD: %s  <==  RSP: %s",
                            TRACE_STRING(s_cur_cmd_str), TRACE_STRING(p_match));
        }
        else if (at_cmd_t.cur_cmd < ATCMD_NUM)
        {
            APP_PRINT_WARN2("[uart_atcmd] Unexpected rsp: expect cmd %d, got cmd %d",
                            at_cmd_t.cur_cmd, cmd_idx);
        }

        if (at_cmd_table[cmd_idx].rsp_func)
        {
            result = at_cmd_table[cmd_idx].rsp_func(p_match);
        }

        if (result != AT_CMD_RSP_NOT_HANDLED)
        {
            handled = true;
        }

        if (is_current)
        {
            current_result = result;
            break;
        }

        if (at_cmd_t.cur_cmd >= ATCMD_NUM)
        {
            // Nothing pending: first matching prefix owns the line
            break;
        }
        // Else keep scanning: the expected response may still be on this line
    }

    /* Data lines such as ATPI's "con_id:..." carry no command prefix. Give the
     * in-flight command first chance to consume them before calling them URCs. */
    if (!prefix_matched && at_cmd_t.cur_cmd < ATCMD_NUM)
    {
        T_AT_CMD_RSP rsp_func = at_cmd_table[at_cmd_t.cur_cmd].rsp_func;

        if (rsp_func)
        {
            current_result = rsp_func(p_line);
            handled = (current_result != AT_CMD_RSP_NOT_HANDLED);
        }
    }

    if (!handled)
    {
        process_unsolicited_msg(p_line, line_len);
    }

    return current_result;
}

/**
 * @brief Parse received AT response
 * This is the optimized O(n) parser from app_uart_atcmd
 */
static void atcmd_parser_process(void)
{
    APP_PRINT_INFO1("[uart_atcmd] atcmd_parser_process: rx_cnt=%d", at_cmd_t.rx_cnt);
    if (at_cmd_t.rx_cnt == 0)
    {
        return;
    }

    uint16_t processed_len = 0;
    uint16_t start_idx = 0;
    uint16_t i;

    // Single pass through buffer - O(n) complexity
    for (i = 0; i < at_cmd_t.rx_cnt; i++)
    {
        // Skip leading \r and \n at the start of a new line
        while (start_idx < at_cmd_t.rx_cnt &&
               (at_cmd_t.rx_buf[start_idx] == '\r' || at_cmd_t.rx_buf[start_idx] == '\n'))
        {
            start_idx++;
            i = start_idx;
        }

        // Check if we've consumed all data
        if (start_idx >= at_cmd_t.rx_cnt)
        {
            processed_len = at_cmd_t.rx_cnt;
            break;
        }

        // Find line ending
        if (at_cmd_t.rx_buf[i] == '\n')
        {
            uint16_t end_idx = i;

            // Remove \r if present
            if (end_idx > 0 && at_cmd_t.rx_buf[end_idx - 1] == '\r')
            {
                end_idx--;
            }

            uint16_t line_len = end_idx - start_idx;

            // Extract and process line
            if (line_len > 0)
            {
                // Allocate buffer for line (+1 for null terminator)
                uint8_t *p_line = (uint8_t *)os_mem_alloc(OS_MEM_TYPE_DATA, line_len + 1);
                if (p_line)
                {
                    memcpy(p_line, &at_cmd_t.rx_buf[start_idx], line_len);
                    p_line[line_len] = '\0';

                    APP_PRINT_INFO1("[uart_atcmd] RX: %s", TRACE_STRING(p_line));

                    T_AT_CMD_RSP_RESULT result =
                        process_response_line((char *)p_line, line_len);

                    if (uart_atcmd_result_is_done(result))
                    {
                        wifi_at_rsp_state_t state = (result == AT_CMD_RSP_DONE_OK) ?
                                                    WIFI_AT_RSP_OK : WIFI_AT_RSP_ERROR;
                        uart_atcmd_complete_current(state, (char *)p_line);
                    }

                    os_mem_free(p_line);
                }
            }

            // Update processed length (including \r\n)
            processed_len = i + 1;
            start_idx = processed_len;
        }
    }

    // Move unprocessed data to buffer start
    if (processed_len > 0)
    {
        uint16_t remain_len = at_cmd_t.rx_cnt - processed_len;
        if (remain_len > 0)
        {
            memmove(at_cmd_t.rx_buf, &at_cmd_t.rx_buf[processed_len], remain_len);
        }
        at_cmd_t.rx_cnt = remain_len;
        start_idx = 0;
    }

    /* Some replies end in a bare OK/ERROR with no newline: finish on it. */
    if (at_cmd_t.rx_cnt > 0 && at_cmd_t.rx_cnt < sizeof(at_cmd_t.rx_buf) &&
        at_cmd_t.cur_cmd < ATCMD_NUM)
    {
        at_cmd_t.rx_buf[at_cmd_t.rx_cnt] = '\0';
        if (strstr((char *)at_cmd_t.rx_buf, ATCMD_RSP_OK) ||
            strstr((char *)at_cmd_t.rx_buf, ATCMD_RSP_ERROR))
        {
            uint16_t line_len = at_cmd_t.rx_cnt;
            uint8_t *p_line = (uint8_t *)os_mem_alloc(OS_MEM_TYPE_DATA, line_len + 1);
            if (p_line)
            {
                memcpy(p_line, at_cmd_t.rx_buf, line_len + 1);
                at_cmd_t.rx_cnt = 0;
                APP_PRINT_INFO1("[uart_atcmd] RX (no newline): %s", TRACE_STRING(p_line));

                T_AT_CMD_RSP_RESULT result =
                    process_response_line((char *)p_line, line_len);
                if (uart_atcmd_result_is_done(result))
                {
                    wifi_at_rsp_state_t state = (result == AT_CMD_RSP_DONE_OK) ?
                                                WIFI_AT_RSP_OK : WIFI_AT_RSP_ERROR;
                    uart_atcmd_complete_current(state, (char *)p_line);
                }
                os_mem_free(p_line);
            }
        }
    }

    // Overflow protection
    if (at_cmd_t.rx_cnt >= sizeof(at_cmd_t.rx_buf) - 1)  // -1 for null terminator
    {
        APP_PRINT_WARN0("[uart_atcmd] RX buffer full without newline, clear!");
        at_cmd_t.rx_cnt = 0;
    }
}

/**
 * @brief UART RX handler - called when UART data received
 * Using original app_uart_atcmd mechanism
 */
void app_uart_atcmd_rsp_handler(void)
{
    // Read available data from UART
    uint16_t free_space = sizeof(at_cmd_t.rx_buf) - at_cmd_t.rx_cnt;
    if (free_space == 0)
    {
        APP_PRINT_ERROR0("[uart_atcmd] RX buffer full!");
        at_cmd_t.rx_cnt = 0;  // Reset buffer
        free_space = sizeof(at_cmd_t.rx_buf);
    }

    uint16_t recv_len = atcmd_recv(at_cmd_t.rx_buf + at_cmd_t.rx_cnt, free_space);
    if (recv_len > 0)
    {
        at_cmd_t.rx_cnt += recv_len;
        // Process received data
        atcmd_parser_process();
    }
}

/*****************************************************************************
 * Flow Control
 *****************************************************************************/

void app_uart_atcmd_flow_ctrl_handler(void)
{
    if (at_cmd_t.cur_cmd != ATCMD_NUM)
    {
        APP_PRINT_INFO1("[uart_atcmd] busy, cur cmd=0x%x", at_cmd_t.cur_cmd);
        return;
    }

    T_AT_CMD_QUEUE *cmd_queue_pkt = (T_AT_CMD_QUEUE *)uart_atcmd_queue_peek(0);
    if (cmd_queue_pkt)
    {
        if (cmd_queue_pkt->cmd >= ATCMD_NUM)
        {
            APP_PRINT_ERROR1("[uart_atcmd] invalid cmd: %d", cmd_queue_pkt->cmd);
            uart_atcmd_complete_current(WIFI_AT_RSP_ERROR, NULL);
            return;
        }

        APP_PRINT_INFO1("[uart_atcmd] sending cmd: %d", cmd_queue_pkt->cmd);

        at_cmd_t.cur_cmd = cmd_queue_pkt->cmd;
        at_cmd_t.resend_cnt = 0;
        memset(&s_cmd_result, 0, sizeof(s_cmd_result));

        if (!cmd_send(cmd_queue_pkt->cmd, cmd_queue_pkt->param))
        {
            uart_atcmd_complete_current(WIFI_AT_RSP_ERROR, NULL);
            return;
        }

        app_start_timer(&timer_handle_atcmd_resend,
                        "uart_atcmd_timer",
                        atcmd_timer_id,
                        UART_ATCMD_RESEND_TIMER,
                        0,
                        false,
                        at_cmd_table[at_cmd_t.cur_cmd].timeout_ms);
    }
}

/* Deferred to the WiFi task: the response parser and the timeout cb both trigger
 * the next command, so sending inline would recurse through the parser. */
void app_uart_atcmd_trigger_send_flow(void)
{
    T_WIFI_MSG cmd_msg = {0};

    cmd_msg.event = EVENT_UART_CMD_FLOW_CTRL;

    if (app_send_msg_to_wifitask(&cmd_msg) == false)
    {
        APP_PRINT_ERROR0("[uart_atcmd] flow ctrl msg send fail !");
    }
}

/*****************************************************************************
 * Timer Callback
 *****************************************************************************/

static void uart_atcmd_timeout_cb(uint8_t timer_evt, uint16_t param)
{
    APP_PRINT_TRACE2("[uart_atcmd] timeout: timer_id %d, param %d", timer_evt, param);

    switch (timer_evt)
    {
    case UART_ATCMD_RESEND_TIMER:
        {
            app_stop_timer(&timer_handle_atcmd_resend);

            if (at_cmd_t.cur_cmd < ATCMD_NUM)
            {
                APP_PRINT_ERROR1("[uart_atcmd] timeout: cmd %d", at_cmd_t.cur_cmd);
                at_cmd_t.rx_cnt = 0;
                /* Report TIMEOUT so the caller's state machine does not hang. */
                uart_atcmd_complete_current(WIFI_AT_RSP_TIMEOUT, NULL);
            }
        }
        break;

    default:
        break;
    }
}

/*****************************************************************************
 * Unsolicited Message Handler
 *****************************************************************************/

/**
 * @brief Parse the IP out of a "wifi got ip" line and emit AT_EVT_WIFI_GOT_IP.
 *
 *        Module format is: wifi got ip "192.168.1.100" - the address sits
 *        inside the first pair of double quotes. On a parse miss we still
 *        emit the event with p_data=NULL so the connect flow (and the
 *        auto-ATPS that follows) isn't stalled; the host can re-poll the
 *        address later via its status command.
 */
static void process_got_ip_event(char *p_str)
{
    T_AT_IP_ADDR ip_data = {0};
    int ip[4] = {0};
    char *p_start = strchr(p_str, '"');

    if (p_start != NULL &&
        sscanf(p_start + 1, "%d.%d.%d.%d", &ip[0], &ip[1], &ip[2], &ip[3]) == 4)
    {
        ip_data.octets[0] = (uint8_t)ip[0];
        ip_data.octets[1] = (uint8_t)ip[1];
        ip_data.octets[2] = (uint8_t)ip[2];
        ip_data.octets[3] = (uint8_t)ip[3];

        APP_PRINT_INFO4("[uart_atcmd] got ip %d.%d.%d.%d",
                        ip_data.octets[0], ip_data.octets[1],
                        ip_data.octets[2], ip_data.octets[3]);

        s_cmd_result.ip = ip_data;
        s_cmd_result.has_ip = true;
        notify_at_evt(AT_EVT_WIFI_GOT_IP, &ip_data, sizeof(ip_data));
    }
    else
    {
        APP_PRINT_WARN1("[uart_atcmd] got ip parse failed: %s",
                        TRACE_STRING(p_str));
        notify_at_evt(AT_EVT_WIFI_GOT_IP, NULL, 0);
    }
}

static void process_unsolicited_msg(char *p_param, uint16_t len)
{
    // Check for known unsolicited messages
    if (strstr(p_param, "COMMAND READY"))
    {
        notify_at_evt(AT_EVT_MODULE_READY, NULL, 0);
    }
    else if (strstr(p_param, "wifi connected"))
    {
        notify_at_evt(AT_EVT_WIFI_CONNECTED, NULL, 0);
    }
    else if (strstr(p_param, "wifi disconnected"))
    {
        notify_at_evt(AT_EVT_WIFI_DISCONNECTED, NULL, 0);
    }
    else if (strstr(p_param, "wifi got ip"))
    {
        process_got_ip_event(p_param);
    }
    else if (at_cmd_t.cur_cmd == ATCMD_ATPI && strstr(p_param, "server,tcp"))
    {
        /* ATPI data line (not matched by any p_rsp prefix).
         * Parse: con_id:1,server,tcp,address:192.168.99.143,port:5001,socket:0 */
        char *addr_str = strstr(p_param, "address:");
        char *port_str = strstr(p_param, ",port:");

        if (addr_str && port_str)
        {
            addr_str += strlen("address:");
            port_str += strlen(",port:");

            char ip_buf[16] = {0};
            size_t ip_len = (size_t)(port_str - addr_str);
            if (ip_len > sizeof(ip_buf) - 1)
            {
                ip_len = sizeof(ip_buf) - 1;
            }
            memcpy(ip_buf, addr_str, ip_len);
            ip_buf[ip_len] = '\0';

            T_AT_IP_ADDR ip = {0};
            uint16_t port = 0;
            sscanf(ip_buf, "%hhu.%hhu.%hhu.%hhu",
                   &ip.octets[0], &ip.octets[1],
                   &ip.octets[2], &ip.octets[3]);
            sscanf(port_str, "%hu", &port);

            s_cmd_result.ip = ip;
            s_cmd_result.port = port;
            s_cmd_result.has_ip = true;
            s_cmd_result.has_port = true;
            APP_PRINT_INFO2("[uart_atcmd] ATPI data line: ip=%s port=%u",
                            TRACE_STRING(ip_buf), port);
            notify_at_evt(AT_EVT_WIFI_GOT_IP, &ip, sizeof(ip));
        }
    }
    else
    {
        notify_at_evt(AT_EVT_UNKNOWN_DATA, p_param, len);
    }
}

/*****************************************************************************
 * Response Handlers - using original app_uart_atcmd mechanism
 *****************************************************************************/

/**
 * @brief Generic OK/ERROR verdict shared by every handler.
 *
 * Still broadcasts AT_EVT_CMD_RESPONSE: listeners that did not pass a
 * per-command cb (file_trans' wifi_state machine) resolve commands from it.
 */
static T_AT_CMD_RSP_RESULT rsp_notify_status(char *p_param)
{
    if (strstr(p_param, ATCMD_RSP_ERROR))
    {
        const char *p_colon = strchr(p_param, ':');
        s_cmd_result.err_code = p_colon ? (uint8_t)atoi(p_colon + 1) : 0;
        return AT_CMD_RSP_DONE_ERROR;
    }

    if (strstr(p_param, ATCMD_RSP_OK))
    {
        return AT_CMD_RSP_DONE_OK;
    }

    return AT_CMD_RSP_NOT_HANDLED;
}

static T_AT_CMD_RSP_RESULT rsp_status(char *p_param)
{
    APP_PRINT_INFO1("[uart_atcmd] rsp_status: %s", TRACE_STRING(p_param));
    return rsp_notify_status(p_param);
}

static T_AT_CMD_RSP_RESULT rsp_ATWS(char *p_param)
{
    APP_PRINT_INFO1("[uart_atcmd] rsp_ATWS: %s", TRACE_STRING(p_param));
    return rsp_notify_status(p_param);
}

static T_AT_CMD_RSP_RESULT rsp_ATPN(char *p_param)
{
    APP_PRINT_INFO1("[uart_atcmd] rsp_ATPN: %s", TRACE_STRING(p_param));

    T_AT_CMD_RSP_RESULT result = rsp_notify_status(p_param);
    if (result != AT_CMD_RSP_NOT_HANDLED)
    {
        return result;
    }

    /* Connect progress reports arrive before the terminal OK/ERROR. */
    if (strstr(p_param, "wifi connected"))
    {
        notify_at_evt(AT_EVT_WIFI_CONNECTED, NULL, 0);
        return AT_CMD_RSP_IN_PROGRESS;
    }

    if (strstr(p_param, "wifi got ip"))
    {
        process_got_ip_event(p_param);
        return AT_CMD_RSP_IN_PROGRESS;
    }

    return AT_CMD_RSP_NOT_HANDLED;
}

static T_AT_CMD_RSP_RESULT rsp_ATPW(char *p_param)
{
    APP_PRINT_INFO1("[uart_atcmd] rsp_ATPW: %s", TRACE_STRING(p_param));
    return rsp_notify_status(p_param);
}

static T_AT_CMD_RSP_RESULT rsp_ATPA(char *p_param)
{
    APP_PRINT_INFO1("[uart_atcmd] rsp_ATPA: %s", TRACE_STRING(p_param));

    T_AT_CMD_RSP_RESULT result = rsp_notify_status(p_param);
    if (result != AT_CMD_RSP_NOT_HANDLED)
    {
        return result;
    }

    if (strstr(p_param, "wifi connected"))
    {
        notify_at_evt(AT_EVT_WIFI_CONNECTED, NULL, 0);
        return AT_CMD_RSP_IN_PROGRESS;
    }

    if (strstr(p_param, "wifi got ip"))
    {
        process_got_ip_event(p_param);
        return AT_CMD_RSP_IN_PROGRESS;
    }

    return AT_CMD_RSP_NOT_HANDLED;
}

static T_AT_CMD_RSP_RESULT rsp_ATPI(char *p_param)
{
    APP_PRINT_INFO1("[uart_atcmd] rsp_ATPI: %s", TRACE_STRING(p_param));
    return rsp_notify_status(p_param);
}

static T_AT_CMD_RSP_RESULT rsp_ATPS(char *p_param)
{
    APP_PRINT_INFO1("[uart_atcmd] rsp_ATPS: %s", TRACE_STRING(p_param));
    return rsp_notify_status(p_param);
}

static T_AT_CMD_RSP_RESULT rsp_ATWT(char *p_param)
{
    APP_PRINT_INFO1("[uart_atcmd] rsp_ATWT: %s", TRACE_STRING(p_param));
    return rsp_notify_status(p_param);
}

static T_AT_CMD_RSP_RESULT rsp_ATST(char *p_param)
{
    APP_PRINT_INFO1("[uart_atcmd] rsp_ATST: %s", TRACE_STRING(p_param));
    return rsp_notify_status(p_param);
}

static T_AT_CMD_RSP_RESULT rsp_ATWD(char *p_param)
{
    APP_PRINT_INFO1("[uart_atcmd] rsp_ATWD: %s", TRACE_STRING(p_param));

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

/*****************************************************************************
 * Initialization
 *****************************************************************************/

void app_uart_atcmd_init(void)
{
    // Register timer callback
    if (atcmd_timer_id == 0)
    {
        app_timer_reg_cb(uart_atcmd_timeout_cb, &atcmd_timer_id);
    }

    // Initialize queue
    os_queue_init(&at_cmd_queue);

    // Initialize state
    at_cmd_t.cur_cmd = ATCMD_NUM;
    at_cmd_t.resend_cnt = 0;
    at_cmd_t.rx_cnt = 0;

    APP_PRINT_INFO0("[uart_atcmd] module initialized");
}

/*****************************************************************************
 * Demo
 *****************************************************************************/
/* Unlike the SPI engine, this reads CMD_AT_CMD_WLCONN byte 0 as a raw
 * T_ATCMD_TYPE index, not as a T_HOST_WIFI_AT_ACT. */
void app_uart_atcmd_demo(uint8_t *ptr)
{
    uint8_t type = 0;
    type = *ptr;
    uint8_t subcmd = *(ptr + 1);
    APP_PRINT_INFO2("app_uart_atcmd_demo type =%d subcmd =%d ", type, subcmd);
    switch ((T_ATCMD_TYPE)type)
    {
    case ATCMD_ATPN://5
        {
            app_uart_atcmd_queue_fill(ATCMD_ATPN, "mytest,12345678\r\n", NULL, NULL);
            app_uart_atcmd_trigger_send_flow();
        }
        break;
    case ATCMD_ATPW:
        {
            app_uart_atcmd_queue_fill(ATCMD_ATPW, "2", NULL, NULL);
            app_uart_atcmd_trigger_send_flow();
        }
        break;
    case ATCMD_ATPA:
        {
            app_uart_atcmd_queue_fill(ATCMD_ATPA, "8783mytest,12345678,1,0", NULL, NULL);
            app_uart_atcmd_trigger_send_flow();
        }
        break;
    case ATCMD_ATPI:
        {
            app_uart_atcmd_queue_fill(ATCMD_ATPI, NULL, NULL, NULL);
            app_uart_atcmd_trigger_send_flow();
        }
        break;
    case ATCMD_ATPS:
        {
            if (subcmd == 0) // -s
            {
                app_uart_atcmd_queue_fill(ATCMD_ATPS, "0,5001\r\n", NULL, NULL);
            }
            else
            {
                app_uart_atcmd_queue_fill(ATCMD_ATPS, "1,5002\r\n", NULL, NULL);
            }
            app_uart_atcmd_trigger_send_flow();
        }
        break;
    case ATCMD_ATWT://5
        {
            if (subcmd == 0) // -s
            {
                app_uart_atcmd_queue_fill(ATCMD_ATWT, "-s\r\n", NULL, NULL);
            }
            else
            {
                app_uart_atcmd_queue_fill(ATCMD_ATST, "4\r\n", NULL, NULL);
                app_uart_atcmd_queue_fill(ATCMD_ATWT, "-c,192.168.3.74,-i,1,-t,20 \r\n", NULL, NULL);
            }

            app_uart_atcmd_trigger_send_flow();
        }
        break;
    case ATCMD_ATST://5
        {
            app_uart_atcmd_queue_fill(ATCMD_ATST, "4\r\n", NULL, NULL);
            app_uart_atcmd_trigger_send_flow();
        }
        break;

    case ATCMD_ATWD:
        {
            app_uart_atcmd_queue_fill(ATCMD_ATWD, "\r\n", NULL, NULL);
            app_uart_atcmd_trigger_send_flow();
        }
        break;
    default:
        break;
    }
}
