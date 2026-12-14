/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#include <stdio.h>
#include "trace.h"
#include "wifi_transport.h"
#include "wifi_transport_uart.h"
#include "wifi/app_uart_atcmd.h"
#include "wifi/wifi_file_upload.h"
#include "wifi/wifi_app.h"

static bool _uart_register_cb(wifi_at_evt_cb_t cb)
{
    return app_uart_atcmd_register_callback(cb);
}

static bool _uart_queue_fill(uint8_t cmd, const char *param,
                             wifi_at_done_cb_t done_cb, void *p_ctx)
{
    return app_uart_atcmd_queue_fill((T_ATCMD_TYPE)cmd, param, done_cb, p_ctx);
}

static void _uart_trigger(void)
{
    app_uart_atcmd_trigger_send_flow();
}

static bool _uart_sendraw(const char *cmd, const uint8_t *raw, uint16_t len,
                          wifi_at_done_cb_t done_cb, void *p_ctx)
{
    (void)cmd;
    (void)raw;
    (void)len;
    (void)done_cb;
    (void)p_ctx;
    return false;
}

static int _uart_file_upload_init(const wifi_upload_cfg_t *cfg)
{
    T_WIFI_UPLOAD_CFG uart_cfg =
    {
        .packet_size       = 1024,
        .buffer_check_size = 20480,
        .mode              = cfg->mode,
        .ic_type           = cfg->ic_type,
        .song_format_type  = cfg->song_format_type,
        .transport_cap     = cfg->transport_cap,
        .tcp_port          = cfg->tcp_port,
        .sd_mount          = cfg->sd_mount,
    };
    return wifi_file_upload_init(&uart_cfg);
}

static bool _uart_file_upload_is_busy(void)
{
    return wifi_file_upload_is_busy();
}

static void _uart_file_upload_restore_clk(void)
{
    wifi_file_upload_restore_clk();
}

static void _uart_file_upload_deinit(void)
{
    wifi_file_upload_deinit();
}

static bool _uart_power_on(wifi_at_done_cb_t done_cb, void *p_ctx)
{
    T_WIFI_MSG msg = {0};
    msg.event  = EVENT_USER_APP_DEFINE;
    msg.msg_cb = wifi_power_on;
    if (!app_send_msg_to_wifitask(&msg))
    {
        APP_PRINT_ERROR0("Failed to post power-on msg to wifi task");
        return false;
    }

    if (done_cb != NULL)
    {
        wifi_at_result_t result = {.state = WIFI_AT_RSP_OK};
        done_cb(&result, p_ctx);
    }
    return true;
}

static void _uart_power_off_msg(void *p_msg)
{
    (void)p_msg;
    wifi_power_off();
}

static bool _uart_power_down(bool disable, wifi_at_done_cb_t done_cb, void *p_ctx)
{
    if (disable)
    {
        /* Queue behind a pending wifi_power_on so it cannot re-enable WIFI_EN. */
        T_WIFI_MSG msg = {0};
        msg.event  = EVENT_USER_APP_DEFINE;
        msg.msg_cb = _uart_power_off_msg;
        if (!app_send_msg_to_wifitask(&msg))
        {
            wifi_power_off();
        }
    }

    if (done_cb != NULL)
    {
        wifi_at_result_t result = {.state = WIFI_AT_RSP_OK};
        done_cb(&result, p_ctx);
    }
    return true;
}

static bool _uart_connect_ap(const char *ssid, const char *password,
                             wifi_at_done_cb_t done_cb, void *p_ctx)
{
    char param[WIFI_TRANSPORT_SSID_MAX + WIFI_TRANSPORT_PASS_MAX + 2];
    snprintf(param, sizeof(param), "%s,%s", ssid, password);

    if (!app_uart_atcmd_queue_fill(ATCMD_ATPN, param, done_cb, p_ctx))
    {
        return false;
    }
    app_uart_atcmd_trigger_send_flow();
    return true;
}

static bool _uart_disconnect_ap(wifi_at_done_cb_t done_cb, void *p_ctx)
{
    if (!app_uart_atcmd_queue_fill(ATCMD_ATWD, NULL, done_cb, p_ctx))
    {
        return false;
    }
    app_uart_atcmd_trigger_send_flow();
    return true;
}

static bool _uart_start_tcp_server(uint16_t port, wifi_at_done_cb_t done_cb,
                                   void *p_ctx)
{
    char param[24];
    snprintf(param, sizeof(param), "0,%u\r\n", (unsigned int)port);

    if (!app_uart_atcmd_queue_fill(ATCMD_ATPS, param, done_cb, p_ctx))
    {
        return false;
    }
    app_uart_atcmd_trigger_send_flow();
    return true;
}

static bool _uart_query_ip(wifi_at_done_cb_t done_cb, void *p_ctx)
{
    if (!app_uart_atcmd_queue_fill(ATCMD_ATPI, "\r\n", done_cb, p_ctx))
    {
        return false;
    }
    app_uart_atcmd_trigger_send_flow();
    return true;
}

static uint16_t _uart_get_tcp_port(void)
{
    return 0;
}

const wifi_transport_ops_t g_uart_transport =
{
    .name = "uart",
    .interface = WIFI_TRANSPORT_IF_SDIO_8783,
    .init = wifi_init,
    .deinit = NULL,
    .register_callback = _uart_register_cb,
    .queue_fill = _uart_queue_fill,
    .trigger_send = _uart_trigger,
    .sendraw = _uart_sendraw,
    .file_upload_init = _uart_file_upload_init,
    .file_upload_deinit = _uart_file_upload_deinit,
    .file_upload_is_busy = _uart_file_upload_is_busy,
    .file_upload_restore_clk = _uart_file_upload_restore_clk,
    .prepare_boot = NULL,
    .rx_gate_open = NULL,
    .get_tcp_port = _uart_get_tcp_port,
    .power_on = _uart_power_on,
    .power_down = _uart_power_down,
    .connect_ap = _uart_connect_ap,
    .disconnect_ap = _uart_disconnect_ap,
    .start_tcp_server = _uart_start_tcp_server,
    .query_ip = _uart_query_ip,
};
