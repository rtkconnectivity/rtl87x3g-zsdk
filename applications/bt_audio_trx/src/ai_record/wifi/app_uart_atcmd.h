/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#ifndef _APP_UART_ATCMD_H_
#define _APP_UART_ATCMD_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "wifi_transport_types.h"

/**
 * @brief AT Command Types
 */
typedef enum
{
    ATCMD_ATWS,         //0 WiFi Scan (ATWS)
    ATCMD_ATW0,         //1 WiFi Set SSID (ATW0=)
    ATCMD_ATW1,         //2 WiFi Set Password (ATW1=)
    ATCMD_ATWC,         //3 WiFi Connect (ATWC)
    ATCMD_ATWT,         //4 WiFi Test/Transfer (ATWT=)
    ATCMD_ATPN,         //5 Set Profile (ATPN=)
    ATCMD_ATPW,         //6 Set WiFi mode (ATPW=)
    ATCMD_ATPA,         //7 Connect to AP (ATPA=)
    ATCMD_ATPI,         //8 Query info (ATPI)
    ATCMD_ATPS,         // Create TCP/UDP/SSL Server (ATPS=)
    ATCMD_ATSL,         // Sleep Mode (ATSL=)
    ATCMD_ATWO,         // WiFi Output Power (ATWO=)
    ATCMD_ATSD,         // SD Card Test (ATSD=)
    ATCMD_ATST,         // WiFi Status (ATST=)
    ATCMD_ATWD,         // WiFi Disconnect (ATWD)
    ATCMD_NUM
} T_ATCMD_TYPE;

typedef wifi_at_evt_type_t T_AT_EVT_TYPE;
typedef wifi_at_rsp_state_t T_AT_CMD_RSP_STATE;
typedef wifi_at_ip_addr_t T_AT_IP_ADDR;
typedef wifi_at_done_cb_t app_uart_atcmd_done_cb_t;

#define AT_EVT_CMD_RESPONSE       WIFI_AT_EVT_CMD_RESPONSE
#define AT_EVT_WIFI_CONNECTED     WIFI_AT_EVT_WIFI_CONNECTED
#define AT_EVT_WIFI_GOT_IP        WIFI_AT_EVT_WIFI_GOT_IP
#define AT_EVT_WIFI_DISCONNECTED  WIFI_AT_EVT_WIFI_DISCONNECTED
#define AT_EVT_UNKNOWN_DATA       WIFI_AT_EVT_UNKNOWN_DATA
#define AT_EVT_MODULE_READY       WIFI_AT_EVT_MODULE_READY

#define AT_CMD_RSP_STATE_OK       WIFI_AT_RSP_OK
#define AT_CMD_RSP_STATE_ERROR    WIFI_AT_RSP_ERROR
#define AT_CMD_RSP_STATE_TIMEOUT  WIFI_AT_RSP_TIMEOUT

/**
 * @brief Result returned by a command response handler for one received line.
 */
typedef enum
{
    AT_CMD_RSP_NOT_HANDLED,
    AT_CMD_RSP_IN_PROGRESS,
    AT_CMD_RSP_DONE_OK,
    AT_CMD_RSP_DONE_ERROR,
} T_AT_CMD_RSP_RESULT;

/**
 * @brief Per-command response handler from at_cmd_table.
 *
 * @param p_param  the response line, starting at the recognized prefix.
 * @return Parsing state for the current command.
 */
typedef T_AT_CMD_RSP_RESULT(*T_AT_CMD_RSP)(char *p_param);

/**
 * @brief AT Command Table Entry
 *
 * Responses are matched by prefix (p_rsp), which is what this module's AT set
 * emits ("[ATPN] OK"). The SPI engine has its own table type in app_spi_atcmd.h.
 */
typedef struct
{
    const char      *p_cmd;         // Command string (e.g., "ATPN=")
    const char      *p_rsp;         // Response prefix (e.g., "[ATPN]")
    T_AT_CMD_RSP     rsp_func;       // Response handler function
    uint32_t         timeout_ms;    // Timeout in milliseconds
} T_AT_CMD_TABLE_ENTRY;

/**
 * @brief AT Command State
 */
typedef struct
{
    T_ATCMD_TYPE    cur_cmd;        // Current command being executed
    uint8_t         resend_cnt;     // Resend counter
    uint8_t         rx_buf[512];    // RX buffer
    uint16_t        rx_cnt;         // RX buffer count
} T_AT_CMD;

/**
 * @brief AT Command Queue Entry
 *
 * The cb is bound to THIS command, so queued commands cannot overwrite each
 * other's completion handler (same rule as the SPI engine's queue node).
 */
typedef struct t_at_cmd_queue
{
    struct t_at_cmd_queue   *p_next;
    T_ATCMD_TYPE             cmd;
    app_uart_atcmd_done_cb_t done_cb;
    void                    *p_ctx;
    char                     param[0];
} T_AT_CMD_QUEUE;

typedef wifi_at_evt_cb_t app_uart_atcmd_cb_t;

/**
 * @brief Initialize UART AT Command Module
 */
void app_uart_atcmd_init(void);

/** Register a listener for unsolicited UART AT events. */
bool app_uart_atcmd_register_callback(app_uart_atcmd_cb_t cb);

/**
 * @brief Add command to queue
 * @param cmd Command type
 * @param param Command parameter (can be NULL)
 * @param done_cb Completion callback, or NULL.
 * @param p_ctx Opaque context passed to done_cb.
 * @return true if success, false if failed
 */
bool app_uart_atcmd_queue_fill(T_ATCMD_TYPE cmd, const char *param,
                               app_uart_atcmd_done_cb_t done_cb, void *p_ctx);

/**
 * @brief Trigger command send flow
 * Should be called after adding commands to queue. Only posts
 * EVENT_UART_CMD_FLOW_CTRL, so it is safe from any context (the response parser
 * and the timeout cb both call it).
 */
void app_uart_atcmd_trigger_send_flow(void);

/**
 * @brief Run the queued-command flow-control step: send the next command if none
 *        is in flight. Invoked from the WiFi task on EVENT_UART_CMD_FLOW_CTRL.
 */
void app_uart_atcmd_flow_ctrl_handler(void);


/**
 * @brief UART RX data handler
 * Should be called when UART data is received
 */
void app_uart_atcmd_rsp_handler(void);

/**
 * @brief Demo function
 */
void app_uart_atcmd_demo(uint8_t *ptr);



#ifdef __cplusplus
}
#endif

#endif /* _APP_UART_ATCMD_H_ */
