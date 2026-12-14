/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */


#include <stdio.h>
#include <stddef.h>          /* offsetof - the result-struct layout assert */
#include "trace.h"
#include "wifi_transport.h"
#include "wifi_transport_spi.h"
#include "app_spi_atcmd.h"
#include "app_spi_api.h"     /* app_spi_master_init() - bus re-sync on boot */
#include "spi_file_upload.h"
#include "wifi_8711_app.h"

/* The caller's done_cb / p_ctx go straight to the AT engine;
 * spi_atcmd_complete_current() names and logs failures, so no cb layer here. */

static bool _spi_register_cb(wifi_at_evt_cb_t cb)
{
    return app_spi_atcmd_register_callback(cb);
}

static bool _spi_queue_fill(uint8_t cmd, const char *param,
                            wifi_at_done_cb_t done_cb, void *p_ctx)
{
    /* Single-phase command: no data-phase payload. */
    return app_spi_atcmd_queue_fill((T_SPI_ATCMD_TYPE)cmd, param, NULL, 0,
                                    done_cb, p_ctx);
}

static void _spi_trigger(void)
{
    app_spi_atcmd_trigger_send_flow();
}

static bool _spi_sendraw(const char *cmd, const uint8_t *raw, uint16_t len,
                         wifi_at_done_cb_t done_cb, void *p_ctx)
{
    if (cmd == NULL || raw == NULL || len == 0) { return false; }

    /* Two-phase: the payload rides on the queue node and goes out on ">>>". */
    return app_spi_atcmd_queue_fill(ATCMD_SENDRAW, cmd, raw, len,
                                    done_cb, p_ctx);
}

static int _spi_file_upload_init(const wifi_upload_cfg_t *cfg)
{
    /* The frame size is this transport's own property, so it is filled in here
     * rather than by the caller. */
    T_SPI_UPLOAD_CFG spi_cfg =
    {
        .packet_size       = SPI_XMIT_SIZE,
        .buffer_check_size = SPI_XMIT_SIZE * 3,
        .mode              = cfg->mode,
        .ic_type           = cfg->ic_type,
        .song_format_type  = cfg->song_format_type,
        .transport_cap     = cfg->transport_cap,
        .tcp_port          = cfg->tcp_port,
        .sd_mount          = cfg->sd_mount,
    };
    return spi_file_upload_init(&spi_cfg);
}

static bool _spi_file_upload_is_busy(void)
{
    return spi_file_upload_is_busy();
}

static void _spi_file_upload_restore_clk(void)
{
    spi_file_upload_restore_clk();
}

static void _spi_file_upload_deinit(void)
{
    spi_file_upload_deinit();
}

/* wifi_8711_init() returns void; the vtable slot is bool(*)(void). Wrap it rather
 * than assigning the mismatched pointer directly (which is UB and warned on). */
static bool _spi_init(void)
{
    wifi_8711_init();
    return true;
}

/* Re-sync parser and SPI pump before the boot: a WIFI_EN cycle resets neither,
 * so a prior session's mid-state would swallow the "ATCMD READY" banner. */
static void _spi_prepare_boot(void)
{
    app_spi_atcmd_reset();      /* also aborts the parser's in-flight state */
    app_spi_master_init();      /* idempotent; not gated by WIFI_EN */
}

static uint16_t _spi_get_tcp_port(void)
{
    return 0;                   /* the 8711 serves the port we asked for */
}

static bool _spi_power_on(wifi_at_done_cb_t done_cb, void *p_ctx)
{
    /* Drive WIFI_EN (P0_0) high to power the 8711. Fast/non-blocking; the caller
     * must allow the module ~2s to boot before the first AT command. */
    wifi_8711_power_on(NULL);

    /* Pad config only - nothing to wait for and nothing that can fail, so the cb
     * is synchronous and always OK. Module READY is a separate signal. */
    if (done_cb)
    {
        wifi_at_result_t result = {.state = WIFI_AT_RSP_OK};
        done_cb(&result, p_ctx);
    }
    return true;
}

static bool _spi_power_down(bool disable, wifi_at_done_cb_t done_cb, void *p_ctx)
{
    if (disable)
    {
        wifi_8711_power_down();
    }
    /* Drop this session's AT state here, so the next boot's banner parses clean
     * even if the caller never calls prepare_boot. */
    app_spi_atcmd_reset();
    if (done_cb)
    {
        wifi_at_result_t result = {.state = WIFI_AT_RSP_OK};
        done_cb(&result, p_ctx);
    }
    return true;
}

/**
 * @brief AT+SKTCFG completion (Nagle off): advisory, so it never reaches the
 *        caller's cb - SKTSERVER decides the op's outcome.
 *
 * @param p_result  the SKTCFG verdict.
 * @param p_ctx     unused.
 */
static void _spi_sktcfg_done(const T_AT_CMD_RESULT *p_result, void *p_ctx)
{
    (void)p_ctx;
    if (p_result->state != AT_CMD_RSP_STATE_OK)
    {
        APP_PRINT_WARN0("[wifi] continuing without nodelay (latency may suffer)");
    }
}

/* Param is "ssid,<ssid>,pw,<pw>". Sized off the protocol maxima so a full-length
 * SSID+password cannot be silently truncated by snprintf. */
#define SPI_WLCONN_PARAM_LEN    (sizeof("ssid,,pw,") + WIFI_TRANSPORT_SSID_MAX + \
                                 WIFI_TRANSPORT_PASS_MAX)

static bool _spi_connect_ap(const char *ssid, const char *password,
                            wifi_at_done_cb_t done_cb, void *p_ctx)
{
    /* "AT+WLCONN=" prefix comes from the ATCMD_WLCONN table row. */
    char param[SPI_WLCONN_PARAM_LEN];
    snprintf(param, sizeof(param), "ssid,%s,pw,%s", ssid, password);

    /* The 8711 reports "wifi connected" then "wifi got ip" BEFORE its OK, so
     * done_cb normally gets the verdict and the lease together (has_ip set). */
    if (!app_spi_atcmd_queue_fill(ATCMD_WLCONN, param, NULL, 0,
                                  done_cb, p_ctx))
    {
        return false;
    }
    app_spi_atcmd_trigger_send_flow();
    return true;
}

static bool _spi_disconnect_ap(wifi_at_done_cb_t done_cb, void *p_ctx)
{
    /* An ERROR usually just means the link was already gone, which the caller
     * resolves as a successful disconnect. */
    if (!app_spi_atcmd_queue_fill(ATCMD_WLDISCONN, NULL, NULL, 0,
                                  done_cb, p_ctx))
    {
        return false;
    }
    app_spi_atcmd_trigger_send_flow();
    return true;
}

static bool _spi_start_tcp_server(uint16_t port, wifi_at_done_cb_t done_cb,
                                  void *p_ctx)
{
    /* SKTCFG (advisory) then SKTSERVER (listen), serialised by the engine. Only
     * SKTSERVER decides whether the host can connect, so it owns done_cb. */
    char cmd_line[32];

    if (!app_spi_atcmd_queue_fill(ATCMD_SKTCFG, ",,1", NULL, 0,
                                  _spi_sktcfg_done, NULL))
    {
        return false;
    }
    snprintf(cmd_line, sizeof(cmd_line), "0,1,,%u,1", (unsigned int)port);
    if (!app_spi_atcmd_queue_fill(ATCMD_SKTSERVER, cmd_line, NULL, 0,
                                  done_cb, p_ctx))
    {
        /* SKTCFG is already queued and will run; harmless on its own (it only
         * sets nodelay), and its own cb needs nothing from here. */
        return false;
    }
    app_spi_atcmd_trigger_send_flow();
    return true;
}

static bool _spi_query_ip(wifi_at_done_cb_t done_cb, void *p_ctx)
{
    /* 8711 has no IP-query command (the IP arrives unsolicited after WLCONN), so
     * nothing is sent and this is the one op whose cb fires synchronously. */
    if (done_cb)
    {
        wifi_at_result_t result = {.state = WIFI_AT_RSP_OK};
        done_cb(&result, p_ctx);
    }
    return true;
}

const wifi_transport_ops_t g_spi_transport =
{
    .name = "spi",
    .interface = WIFI_TRANSPORT_IF_SPI_8711,
    .init = _spi_init,
    .deinit = app_spi_master_deinit,
    .register_callback = _spi_register_cb,
    .queue_fill = _spi_queue_fill,
    .trigger_send = _spi_trigger,
    .sendraw = _spi_sendraw,
    .file_upload_init = _spi_file_upload_init,
    .file_upload_deinit = _spi_file_upload_deinit,
    .file_upload_is_busy = _spi_file_upload_is_busy,
    .file_upload_restore_clk = _spi_file_upload_restore_clk,
    .prepare_boot = _spi_prepare_boot,
    .rx_gate_open = NULL,       /* SPI has no RX gate */
    .get_tcp_port = _spi_get_tcp_port,
    .power_on = _spi_power_on,
    .power_down = _spi_power_down,
    .connect_ap = _spi_connect_ap,
    .disconnect_ap = _spi_disconnect_ap,
    .start_tcp_server = _spi_start_tcp_server,
    .query_ip = _spi_query_ip,
};
