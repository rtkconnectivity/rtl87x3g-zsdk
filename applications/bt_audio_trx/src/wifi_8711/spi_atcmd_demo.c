/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

/**
 * @file  spi_atcmd_demo.c
 * @brief Canned AT flow behind CMD_AT_CMD_WLCONN, and the reference for how a
 *        caller binds its own done cb to get that command's verdict + payload.
 *        Bring-up aid; no production path depends on it.
 */

#include "trace.h"
#include "spi_atcmd_demo.h"
#include "app_spi_atcmd.h"
#include "app_cmd.h"         /* T_HOST_WIFI_AT_ACT - host byte for the demo flow */

/** @brief Built-in test AP. */
#define DEMO_WLCONN_PARAM   "ssid,mytest,pw,12345678"

static void atcmd_demo_wlconn_done(const T_AT_CMD_RESULT *p_result, void *p_ctx)
{
    (void)p_ctx;
    APP_PRINT_INFO2("[wifi] demo AT+WLCONN done: state %d, rsp %s",
                    p_result->state,
                    TRACE_STRING(p_result->p_rsp ? p_result->p_rsp : "(timeout)"));
    if (p_result->has_ip)
    {
        APP_PRINT_INFO4("[wifi] demo AT+WLCONN got ip %d.%d.%d.%d",
                        p_result->ip.octets[0], p_result->ip.octets[1],
                        p_result->ip.octets[2], p_result->ip.octets[3]);
    }
}

static void atcmd_demo_wldisconn_done(const T_AT_CMD_RESULT *p_result, void *p_ctx)
{
    (void)p_ctx;
    APP_PRINT_INFO2("[wifi] demo AT+WLDISCONN done: state %d, rsp %s",
                    p_result->state,
                    TRACE_STRING(p_result->p_rsp ? p_result->p_rsp : "(timeout)"));
}

void app_spi_atcmd_demo(uint8_t act)
{
    APP_PRINT_INFO1("app_spi_atcmd_demo act %d", act);

    switch ((T_HOST_WIFI_AT_ACT)act)
    {
    case HOST_WIFI_AT_CONNECT:
        app_spi_atcmd_queue_fill(ATCMD_WLCONN, DEMO_WLCONN_PARAM, NULL, 0,
                                 atcmd_demo_wlconn_done, NULL);
        app_spi_atcmd_trigger_send_flow();
        break;

    case HOST_WIFI_AT_DISCONNECT:
        app_spi_atcmd_queue_fill(ATCMD_WLDISCONN, NULL, NULL, 0,
                                 atcmd_demo_wldisconn_done, NULL);
        app_spi_atcmd_trigger_send_flow();
        break;

    default:
        break;
    }
}
