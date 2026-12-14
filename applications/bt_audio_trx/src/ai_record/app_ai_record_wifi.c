/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */
#if CONFIG_REALTEK_APP_AI_RECORD
/*============================================================================*
 *                              Header Files
 *============================================================================*/

#include <string.h>
#include <stdio.h>
#include "trace.h"
#include "app_main.h"
#include "app_cfg.h"
#include "app_timer.h"
#include "app_dlps.h"
#include "gap.h"
#include "gap_conn_le.h"
#include "app_fs_if.h"
#include "app_flags.h"
#include "wifi_transport.h"
#include "app_ai_record_protocol.h"
#include "app_ai_record_wifi.h"

/*============================================================================*
 *                              Module state
 *============================================================================*/

/** @brief WiFi link / bring-up state (moved from app_ai_record_file_trans.c).
 *         Owned solely by this module. */
typedef struct
{
    bool                 wifi_pwr_on;
    T_AI_REC_WIFI_STATE  wifi_state;
    char                 wifi_ssid[AI_REC_WIFI_SSID_MAX + 1];
    uint32_t             wifi_ip;
    int8_t               wifi_rssi;
    bool                 wifi_connect_pending;
    bool                 wifi_auto_connected;   /* module rejoined an AP on its own */
    bool                 wifi_pwr_on_timed_out; /* accept a late READY banner */
    char                 wifi_pass[AI_REC_WIFI_PASS_MAX + 1];
    uint8_t              connect_retry;
} T_AI_REC_WIFI_DB;

/* ATPN error codes (8710c fATPN): 4 assoc fail, 6 AP not found, 7 DHCP */
#define ATPN_ERR_CONNECT        4
#define ATPN_ERR_NO_AP          6
#define ATPN_ERR_DHCP           7
#define AI_REC_WIFI_CONNECT_RETRY_MAX   1

static T_AI_REC_WIFI_DB ai_rec_wifi = {0};

/* Covers the UART ~2.2s pad delay and the slower SPI 8711 boot. */
#define AI_REC_WIFI_READY_TIMEOUT_MS    20000
#define AI_REC_WIFI_TIMER_READY         0x01

static uint8_t ai_rec_wifi_timer_id = 0;
static uint8_t timer_handle_wifi_ready = 0;

/*============================================================================*
 *                              Interfaces
 *============================================================================*/

/* ---- EVT senders ---------------------------------------------------------*/

/**
 * @brief Send EVT_WIFI_CONNECT (8B body).
 *
 *  Spec x7.2 marks IPv4 as big-endian. Port lacks an explicit annotation
 *  but pairs naturally with IP - we use BE for both (network order),
 *  diverging from this protocol's otherwise-LE convention. Document
 *  prominently so the host parser doesn't byte-swap accidentally.
 *
 *  ip_host: address in host order (high byte first as a uint32). Use 0
 *  for non-success results. RSSI is int8 dBm; 0 if unknown.
 */
static void ai_rec_trans_send_wifi_connect_evt(uint8_t result, uint32_t ip_host,
                                               uint16_t port, int8_t rssi)
{
    uint8_t body[8];
    body[0] = result;

    if (result == WIFI_RESULT_SUCCESS ||
        result == WIFI_RESULT_ALREADY_CONNECTED)
    {

        body[1] = (uint8_t)(ip_host >> 24);   /* IP big-endian */
        body[2] = (uint8_t)(ip_host >> 16);
        body[3] = (uint8_t)(ip_host >> 8);
        body[4] = (uint8_t)(ip_host);
        body[5] = (uint8_t)(port >> 8);       /* port big-endian */
        body[6] = (uint8_t)(port);
        body[7] = (uint8_t)rssi;
    }
    else
    {
        memset(body + 1, 0, 7);
    }

    app_ai_record_protocol_send_event(EVT_WIFI_CONNECT, body, sizeof(body));
}

/** @brief Send EVT_WIFI_DISCONNECT (1B body). */
static void ai_rec_trans_send_wifi_disconnect_evt(uint8_t result)
{
    app_ai_record_protocol_send_event(EVT_WIFI_DISCONNECT, &result, 1);
}

/** @brief Send EVT_WIFI_POWER_ON (spec x7.2, 4B body: result, interface, init, rsv). */
static void ai_rec_trans_send_wifi_power_on_evt(uint8_t result, uint8_t interface)
{
    uint8_t body[4] = {0};
    body[0] = result;
    if (result == WIFI_RESULT_SUCCESS || result == WIFI_RESULT_ALREADY_CONNECTED)
    {
        body[1] = interface;
    }
    app_ai_record_protocol_send_event(EVT_WIFI_POWER_ON, body, sizeof(body));
}

/** @brief Send EVT_WIFI_POWER_OFF (spec x7.5, 1B body: result). */
static void ai_rec_trans_send_wifi_power_off_evt(uint8_t result)
{
    APP_PRINT_INFO1("wifi_power_off: send EVT_WIFI_POWER_OFF result=0x%02x", result);
    app_ai_record_protocol_send_event(EVT_WIFI_POWER_OFF, &result, 1);
}

/**
* @brief Send EVT_WIFI_GET_STATUS. Body length depends on state:
*
*    Connected:    state(1) + ssid_len(1) + ssid(N) + ip(4 BE) + rssi(1)
*    Other states: state(1) + ssid_len=0(1) + ip(4 BE, all 0) + rssi(1, 0)
*/
/**
 * @brief Map internal wifi_state to the spec's EVT_WIFI_GET_STATUS wire value.
 *         Internal ATPS/ATPI_PENDING (0x05/0x06) and POWERING_ON/POWERED_OFF
 *         (0x07/0x08) must NOT leak to the wire (spec 0x05 == powered off).
 */
static uint8_t ai_rec_wifi_state_to_wire(T_AI_REC_WIFI_STATE s)
{
    switch (s)
    {
    case WIFI_STATE_CONNECTED:      return 0x02;
    case WIFI_STATE_CONNECTING:
    case WIFI_STATE_ATPS_PENDING:
    case WIFI_STATE_ATPI_PENDING:   return 0x01;   /* all "connecting" to the host */
    case WIFI_STATE_DISCONNECTING:  return 0x03;
    case WIFI_STATE_FAIL:           return 0x04;
    case WIFI_STATE_POWERED_OFF:
    case WIFI_STATE_POWERING_ON:    return 0x05;   /* not yet ready -> powered off */
    case WIFI_STATE_DISCONNECTED:
    default:                        return 0x00;   /* powered, not connected */
    }
}

static void ai_rec_trans_send_wifi_status_evt(void)
{
    uint8_t  body[1 + 1 + AI_REC_WIFI_SSID_MAX + 4 + 1];
    uint8_t *q = body;
    bool     connected = (ai_rec_wifi.wifi_state == WIFI_STATE_CONNECTED);

    *q++ = ai_rec_wifi_state_to_wire(ai_rec_wifi.wifi_state);

    if (connected)
    {
        uint8_t nlen = (uint8_t)strlen(ai_rec_wifi.wifi_ssid);
        if (nlen > AI_REC_WIFI_SSID_MAX)
        {
            nlen = AI_REC_WIFI_SSID_MAX;
        }
        *q++ = nlen;
        memcpy(q, ai_rec_wifi.wifi_ssid, nlen);
        q += nlen;

        *q++ = (uint8_t)(ai_rec_wifi.wifi_ip >> 24);   /* IP big-endian */
        *q++ = (uint8_t)(ai_rec_wifi.wifi_ip >> 16);
        *q++ = (uint8_t)(ai_rec_wifi.wifi_ip >> 8);
        *q++ = (uint8_t)(ai_rec_wifi.wifi_ip);
        *q++ = (uint8_t)ai_rec_wifi.wifi_rssi;
    }
    else
    {
        *q++ = 0;       /* ssid_len */
        memset(q, 0, 5);
        q += 5;         /* ip(4) + rssi(1) */
    }

    app_ai_record_protocol_send_event(EVT_WIFI_GET_STATUS, body,
                                      (uint16_t)(q - body));
}

/* ---- Per-command AT rsp hooks -------------------------------------------*/

/**
 * @brief Complete Wi-Fi bring-up when the active transport reports MODULE_READY.
 *
 * Latches power state and reports the interface exposed by the transport.
 */
static void ai_rec_wifi_on_ready(void)
{
    if (ai_rec_wifi.wifi_state == WIFI_STATE_POWERING_ON)
    {
        const wifi_transport_ops_t *tport = wifi_transport_get();
        uint8_t wifi_if = tport ? tport->interface : WIFI_TRANSPORT_IF_UNKNOWN;

        app_stop_timer(&timer_handle_wifi_ready);
        ai_rec_wifi.wifi_pwr_on = true;
        ai_rec_wifi.wifi_state  = WIFI_STATE_DISCONNECTED;
        ai_rec_trans_send_wifi_power_on_evt(WIFI_RESULT_SUCCESS, wifi_if);
        APP_PRINT_INFO0("wifi_power_on: module ready, EVT success");
    }
    else if (!ai_rec_wifi.wifi_pwr_on && ai_rec_wifi.wifi_pwr_on_timed_out)
    {
        /* Late banner after the 0x13 timeout: latch so CONNECT is not 0x17. */
        ai_rec_wifi.wifi_pwr_on = true;
        ai_rec_wifi.wifi_pwr_on_timed_out = false;
        ai_rec_wifi.wifi_state  = WIFI_STATE_DISCONNECTED;
        APP_PRINT_WARN0("wifi_power_on: late module ready, latched");
    }
    else
    {
        /* Not requested (powered off meanwhile) or duplicate banner. */
        APP_PRINT_WARN1("wifi_power_on: ignore ready, state=%d",
                        ai_rec_wifi.wifi_state);
    }
}

/** @brief Cache an IP reported by the active transport. */
static void ai_rec_wifi_on_tcp_server_rsp(const wifi_at_result_t *p_result, void *p_ctx);

static void ai_rec_wifi_connect_fail(uint8_t result)
{
    ai_rec_wifi.wifi_state = WIFI_STATE_FAIL;
    ai_rec_wifi.wifi_connect_pending = false;
    ai_rec_trans_send_wifi_connect_evt(result, 0, 0, 0);
}

static bool ai_rec_wifi_start_tcp_server(void)
{
    const wifi_transport_ops_t *tport = wifi_transport_get();

    if (tport == NULL || tport->start_tcp_server == NULL)
    {
        return false;
    }

    ai_rec_wifi.wifi_state = WIFI_STATE_ATPS_PENDING;
    return tport->start_tcp_server(AI_REC_WIFI_TCP_PORT,
                                   ai_rec_wifi_on_tcp_server_rsp, NULL);
}

static void ai_rec_wifi_on_got_ip(const wifi_at_ip_addr_t *p_ip)
{
    if (p_ip == NULL)
    {
        return;
    }

    ai_rec_wifi.wifi_ip = ((uint32_t)p_ip->octets[0] << 24) |
                          ((uint32_t)p_ip->octets[1] << 16) |
                          ((uint32_t)p_ip->octets[2] << 8) |
                          ((uint32_t)p_ip->octets[3]);
    APP_PRINT_INFO4("[wifi] got ip %d.%d.%d.%d",
                    p_ip->octets[0], p_ip->octets[1],
                    p_ip->octets[2], p_ip->octets[3]);

    /* Auto-rejoin: no GOT_IP follows a later connect, so remember it. */
    if (ai_rec_wifi.wifi_pwr_on && !ai_rec_wifi.wifi_connect_pending &&
        ai_rec_wifi.wifi_state == WIFI_STATE_DISCONNECTED)
    {
        ai_rec_wifi.wifi_auto_connected = true;
        APP_PRINT_INFO0("[wifi] auto-connect captured");
    }
}

/** @brief Report the link to the host once both server and IP are known. */
static void ai_rec_wifi_connect_done(void)
{
    const wifi_transport_ops_t *tport = wifi_transport_get();
    uint16_t port = AI_REC_WIFI_TCP_PORT;

    if (tport != NULL && tport->get_tcp_port != NULL)
    {
        uint16_t reported_port = tport->get_tcp_port();
        if (reported_port != 0)
        {
            port = reported_port;
        }
    }

    ai_rec_wifi.wifi_state = WIFI_STATE_CONNECTED;
    ai_rec_wifi.wifi_connect_pending = false;
    ai_rec_trans_send_wifi_connect_evt(WIFI_RESULT_SUCCESS,
                                       ai_rec_wifi.wifi_ip,
                                       port,
                                       ai_rec_wifi.wifi_rssi);
    /* Report first, then widen the BLE CI to leave 2.4G airtime to WiFi. */
    app_ai_record_protocol_conn_param_request(AI_REC_CONN_REQ_WIFI, true);
}

/**
 * @brief Last link-setup step when neither connect nor server gave an IP.
 *
 * UART ATPI lists the module IP only on its server line, so it runs after ATPS.
 */
static void ai_rec_wifi_on_query_ip_rsp(const wifi_at_result_t *p_result, void *p_ctx)
{
    (void)p_ctx;

    if (p_result == NULL || p_result->state != WIFI_AT_RSP_OK)
    {
        ai_rec_wifi_connect_fail(WIFI_RESULT_HARDWARE_ERROR);
        return;
    }

    if (p_result->has_ip)
    {
        ai_rec_wifi_on_got_ip(&p_result->ip);
    }

    if (ai_rec_wifi.wifi_ip == 0)
    {
        ai_rec_wifi_connect_fail(WIFI_RESULT_DHCP_FAIL);
        return;
    }
    ai_rec_wifi_connect_done();
}

static void ai_rec_wifi_on_connect_rsp(const wifi_at_result_t *p_result, void *p_ctx)
{
    (void)p_ctx;

    if (p_result == NULL || p_result->state != WIFI_AT_RSP_OK)
    {
        uint8_t err = (p_result != NULL) ? p_result->err_code : 0;
        uint8_t result = WIFI_RESULT_AUTH_FAIL;
        const wifi_transport_ops_t *tport = wifi_transport_get();
        bool is_spi = (tport != NULL &&
                       tport->interface == WIFI_TRANSPORT_IF_SPI_8711);

        if (is_spi)
        {
            /* AT+WLCONN: 3 = no AP, else auth/assoc fail */
            ai_rec_wifi_connect_fail((err == 3) ? WIFI_RESULT_AP_NOT_FOUND :
                                     WIFI_RESULT_AUTH_FAIL);
            return;
        }

        /* Association fails now and then on a good AP; retry once. */
        if ((err == ATPN_ERR_CONNECT || err == ATPN_ERR_DHCP) &&
            ai_rec_wifi.connect_retry < AI_REC_WIFI_CONNECT_RETRY_MAX &&
            ai_rec_wifi.wifi_state == WIFI_STATE_CONNECTING &&
            tport != NULL && tport->connect_ap != NULL)
        {
            ai_rec_wifi.connect_retry++;
            APP_PRINT_WARN2("wifi_connect: ATPN err %d, retry %d", err,
                            ai_rec_wifi.connect_retry);
            if (tport->connect_ap(ai_rec_wifi.wifi_ssid, ai_rec_wifi.wifi_pass,
                                  ai_rec_wifi_on_connect_rsp, NULL))
            {
                return;
            }
        }

        if (err == ATPN_ERR_NO_AP)
        {
            result = WIFI_RESULT_AP_NOT_FOUND;
        }
        else if (err == ATPN_ERR_DHCP)
        {
            result = WIFI_RESULT_DHCP_FAIL;
        }
        else if (p_result != NULL && p_result->state == WIFI_AT_RSP_TIMEOUT)
        {
            result = WIFI_RESULT_TIMEOUT;
        }
        ai_rec_wifi_connect_fail(result);
        return;
    }

    if (p_result->has_ip)
    {
        ai_rec_wifi_on_got_ip(&p_result->ip);
    }

    /* Server first: ATPI has no IP to report before ATPS. */
    if (!ai_rec_wifi_start_tcp_server())
    {
        ai_rec_wifi_connect_fail(WIFI_RESULT_HARDWARE_ERROR);
    }
}

/**
 * @brief Init the file upload module once the TCP server listens, so incoming
 *        TCP commands (e.g. 0x0694) find a ready module.
 */
static void ai_rec_wifi_upload_init(const wifi_transport_ops_t *tport)
{
    /* Kept by pointer in the upload module, so static. Follows the runtime-
     * detected disk; resolve_path() adds the '/' before the file name. */
    static char sd_mount[24];

    if (tport == NULL || tport->file_upload_init == NULL ||
        g_fatfs_disk_name == NULL)
    {
        APP_PRINT_ERROR0("wifi upload init: no transport or disk");
        return;
    }
    snprintf(sd_mount, sizeof(sd_mount), "/%s:/audio", g_fatfs_disk_name);

    const wifi_upload_cfg_t cfg =
    {
        .mode             = 0x00,
        .ic_type          = 0x13,           /* RTL87x3EP */
        .song_format_type = 0x0F,           /* AAC|MP3|FLAC|WAV */
        .transport_cap    = 0x07,           /* BLE|SPP|WiFi */
        .tcp_port         = AI_REC_WIFI_TCP_PORT,
        .sd_mount         = sd_mount,
    };
    tport->file_upload_init(&cfg);
}

/**
 * @brief Complete Wi-Fi connection after TCP server setup.
 *
 * Reports the cached IP and the port exposed by the active transport.
 */
static void ai_rec_wifi_on_tcp_server_rsp(const wifi_at_result_t *p_result, void *p_ctx)
{
    (void)p_ctx;

    if (p_result == NULL || p_result->state != WIFI_AT_RSP_OK)
    {
        ai_rec_wifi_connect_fail(WIFI_RESULT_HARDWARE_ERROR);
        return;
    }

    const wifi_transport_ops_t *tport = wifi_transport_get();
    ai_rec_wifi_upload_init(tport);

    if (ai_rec_wifi.wifi_ip != 0)
    {
        ai_rec_wifi_connect_done();
        return;
    }

    if (tport == NULL || tport->query_ip == NULL)
    {
        ai_rec_wifi_connect_fail(WIFI_RESULT_HARDWARE_ERROR);
        return;
    }
    ai_rec_wifi.wifi_state = WIFI_STATE_ATPI_PENDING;
    if (!tport->query_ip(ai_rec_wifi_on_query_ip_rsp, NULL))
    {
        ai_rec_wifi_connect_fail(WIFI_RESULT_HARDWARE_ERROR);
    }
}

/**
 * @brief Complete disconnect, clear link state and release upload resources.
 */
static void ai_rec_wifi_on_disconnect_rsp(const wifi_at_result_t *p_result, void *p_ctx)
{
    (void)p_result;
    (void)p_ctx;

    if (ai_rec_wifi.wifi_state == WIFI_STATE_DISCONNECTING ||
        ai_rec_wifi.wifi_state == WIFI_STATE_CONNECTED)
    {
        ai_rec_wifi.wifi_state   = WIFI_STATE_DISCONNECTED;
        ai_rec_wifi.wifi_ip      = 0;
        ai_rec_wifi.wifi_rssi    = 0;
        ai_rec_wifi.wifi_ssid[0] = '\0';
        ai_rec_wifi.wifi_connect_pending = false;
        ai_rec_wifi.wifi_auto_connected = false;
        ai_rec_trans_send_wifi_disconnect_evt(WIFI_RESULT_SUCCESS);

        const wifi_transport_ops_t *tport = wifi_transport_get();
        if (tport)
        {
            if (tport->file_upload_restore_clk)
            {
                tport->file_upload_restore_clk();
            }
            if (tport->file_upload_deinit)
            {
                tport->file_upload_deinit();
            }
        }
    }
}

/* ---- Command handlers ----------------------------------------------------*/

/**
 * @brief CMD_WIFI_CONNECT (0x0691) handler.
 *
 *  Wire layout (same for SPI and UART):
 *    Byte0       SSID length (1..32)
 *    Byte1..M    SSID (UTF-8, not NUL-terminated on wire)
 *    ByteM+1     Password length (0..64; 0 means open network)
 *    ByteM+2..N  Password (UTF-8)
 *
 *  UART path: sends ATPN=<ssid>,<pwd> via app_uart_atcmd, multi-step
 *             state machine (ATPN -> ATPS -> ATPI -> CONNECTED).
 *  SPI path:  sends AT+WLCONN=ssid,<ssid>,pw,<pwd> via app_spi_atcmd,
 *             single-step state machine (AT+WLCONN -> GOT_IP -> CONNECTED).
 */
static void ai_rec_trans_handle_wifi_connect(uint8_t *p, uint16_t plen)
{
    /* ---------- Parameter validation and parsing (common) ---------- */
    if (plen < 2)
    {
        ai_rec_trans_send_wifi_connect_evt(WIFI_RESULT_HARDWARE_ERROR, 0, 0, 0);
        return;
    }

    /* Already linked: spec asks for ALREADY_CONNECTED with valid IP/port. */
    if (ai_rec_wifi.wifi_state == WIFI_STATE_CONNECTED)
    {
        ai_rec_trans_send_wifi_connect_evt(WIFI_RESULT_ALREADY_CONNECTED,
                                           ai_rec_wifi.wifi_ip,
                                           AI_REC_WIFI_TCP_PORT,
                                           ai_rec_wifi.wifi_rssi);
        return;
    }

    /* Mid-flight connect / disconnect: refuse new request. */
    if (ai_rec_wifi.wifi_state == WIFI_STATE_CONNECTING ||
        ai_rec_wifi.wifi_state == WIFI_STATE_DISCONNECTING
       )
    {
        ai_rec_trans_send_wifi_connect_evt(WIFI_RESULT_HARDWARE_ERROR, 0, 0, 0);
        return;
    }

    uint8_t ssid_len = p[0];
    if (ssid_len == 0 || ssid_len > AI_REC_WIFI_SSID_MAX ||
        plen < (uint16_t)(1 + ssid_len + 1))
    {
        ai_rec_trans_send_wifi_connect_evt(WIFI_RESULT_HARDWARE_ERROR, 0, 0, 0);
        return;
    }

    char ssid[AI_REC_WIFI_SSID_MAX + 1];
    memcpy(ssid, p + 1, ssid_len);
    ssid[ssid_len] = '\0';

    uint8_t pass_len = p[1 + ssid_len];
    if (pass_len > AI_REC_WIFI_PASS_MAX ||
        plen < (uint16_t)(1 + ssid_len + 1 + pass_len))
    {
        ai_rec_trans_send_wifi_connect_evt(WIFI_RESULT_HARDWARE_ERROR, 0, 0, 0);
        return;
    }

    char pass[AI_REC_WIFI_PASS_MAX + 1];
    if (pass_len > 0)
    {
        memcpy(pass, p + 1 + ssid_len + 1, pass_len);
    }
    pass[pass_len] = '\0';

    APP_PRINT_INFO2("wifi_connect: ssid=%s pass_len=%d",
                    TRACE_STRING(ssid), pass_len);

    if (!ai_rec_wifi.wifi_pwr_on)
    {
        APP_PRINT_WARN0("wifi_connect: module not powered on -> 0x17");
        ai_rec_trans_send_wifi_connect_evt(WIFI_RESULT_NOT_POWERED_ON, 0, 0, 0);
        return;
    }

    /* Stash SSID for later EVT_WIFI_GET_STATUS responses. */
    strncpy(ai_rec_wifi.wifi_ssid, ssid, AI_REC_WIFI_SSID_MAX);
    ai_rec_wifi.wifi_ssid[AI_REC_WIFI_SSID_MAX] = '\0';
    ai_rec_wifi.wifi_state = WIFI_STATE_CONNECTING;
    ai_rec_wifi.wifi_connect_pending = true;
    memcpy(ai_rec_wifi.wifi_pass, pass, pass_len + 1);
    ai_rec_wifi.connect_retry = 0;

    /* Already joined with a cached IP: skip the AP connect step. */
    if (ai_rec_wifi.wifi_auto_connected && ai_rec_wifi.wifi_ip != 0)
    {
        ai_rec_wifi.wifi_auto_connected = false;
        APP_PRINT_INFO0("wifi_connect: reuse auto-connected link");
        if (!ai_rec_wifi_start_tcp_server())
        {
            ai_rec_wifi_connect_fail(WIFI_RESULT_HARDWARE_ERROR);
        }
        return;
    }
    ai_rec_wifi.wifi_ip = 0;   /* a stale IP would skip the ATPI query */

    /* ---------- Transport-specific AT command send ---------- */
    const wifi_transport_ops_t *tport = wifi_transport_get();

    if (tport == NULL || tport->connect_ap == NULL ||
        !tport->connect_ap(ssid, pass, ai_rec_wifi_on_connect_rsp, NULL))
    {
        ai_rec_wifi.wifi_state = WIFI_STATE_DISCONNECTED;
        ai_rec_wifi.wifi_connect_pending = false;
        ai_rec_trans_send_wifi_connect_evt(WIFI_RESULT_HARDWARE_ERROR, 0, 0, 0);
        APP_PRINT_ERROR0("wifi_connect: transport queue failed");
        return;
    }
}

/**
 * @brief CMD_WIFI_DISCONNECT (0x0692) handler.
 *
 *  Wire layout:
 *    Byte0   Flags (Bit0 = forget credential - informational only;
 *                   the AT module doesn't currently expose credential
 *                   storage, so this firmware always behaves as if
 *                   credentials are forgotten)
 *
 *  UART path: sends ATWD via app_uart_atcmd.
 *  SPI path:  sends AT+WLDISCONN via app_spi_atcmd.
 */
static void ai_rec_trans_handle_wifi_disconnect(uint8_t *p, uint16_t plen)
{
    uint8_t flags = (plen >= 1) ? p[0] : 0;
    APP_PRINT_INFO2("wifi_disconnect: flags=0x%02x state=%d",
                    flags, ai_rec_wifi.wifi_state);

    if (ai_rec_wifi.wifi_state == WIFI_STATE_DISCONNECTED ||
        ai_rec_wifi.wifi_state == WIFI_STATE_FAIL ||
        ai_rec_wifi.wifi_state == WIFI_STATE_POWERED_OFF)
    {
        if (ai_rec_wifi.wifi_state == WIFI_STATE_FAIL)
        {
            ai_rec_wifi.wifi_state = WIFI_STATE_DISCONNECTED;
        }
        ai_rec_trans_send_wifi_disconnect_evt(WIFI_RESULT_SUCCESS);
        return;
    }

    const wifi_transport_ops_t *tport = wifi_transport_get();
    ai_rec_wifi.wifi_state = WIFI_STATE_DISCONNECTING;
    if (tport == NULL || tport->disconnect_ap == NULL ||
        !tport->disconnect_ap(ai_rec_wifi_on_disconnect_rsp, NULL))
    {
        ai_rec_wifi.wifi_state = WIFI_STATE_CONNECTED;
        ai_rec_trans_send_wifi_disconnect_evt(0x00);
    }
}


/**
 * @brief CMD_WIFI_GET_STATUS (0x0693) handler. No params.
 *
 *  Synchronous: reports whatever state the AT-callback last observed.
 *  RSSI is best-effort; this firmware doesn't poll RSSI via AT yet, so
 *  the value is whatever was sampled at connect time (0 on cold boot).
 */
static void ai_rec_trans_handle_wifi_get_status(uint8_t *p, uint16_t plen)
{
    (void)p;
    (void)plen;
    APP_PRINT_INFO1("wifi_get_status: state=%d", ai_rec_wifi.wifi_state);
    ai_rec_trans_send_wifi_status_evt();
}

/* No DLPS from power-on to power-off, on every transport (uart3 RX DMA dies
 * across DLPS; SPI is held too). */
static void ai_rec_wifi_dlps_hold(bool hold)
{
    if (hold)
    {
        app_dlps_disable(APP_DLPS_ENTER_CHECK_WIFI_PWR_ON);
    }
    else
    {
        app_dlps_enable(APP_DLPS_ENTER_CHECK_WIFI_PWR_ON);
    }
}

/**
 * @brief CMD_WIFI_POWER_ON (0x0697) handler. spec x7.2.
 *
 *  Powers the WiFi module and, once it signals ready (SPI "ATCMD READY" / SDIO
 *  "COMMAND READY"), asynchronously replies EVT_WIFI_POWER_ON. The multi-second
 *  bring-up runs on the WiFi task (never this BLE callback). Idempotent:
 *  already-powered -> 0x15 immediately; a bring-up already in flight is ignored.
 */
static void ai_rec_trans_handle_wifi_power_on(uint8_t *p, uint16_t plen)
{
    (void)p;
    (void)plen;   /* Byte0 Flags currently all Reserved */

    const wifi_transport_ops_t *tport = wifi_transport_get();

    if (ai_rec_wifi.wifi_pwr_on)
    {
        APP_PRINT_INFO0("wifi_power_on: already powered on -> 0x01 (report success)");
        uint8_t wifi_if = tport ? tport->interface : WIFI_TRANSPORT_IF_UNKNOWN;
        ai_rec_trans_send_wifi_power_on_evt(WIFI_RESULT_SUCCESS, wifi_if);
        return;
    }

    /* Bring-up in flight: the pending READY/timeout answers this one too. */
    if (ai_rec_wifi.wifi_state == WIFI_STATE_POWERING_ON)
    {
        APP_PRINT_INFO0("wifi_power_on: already powering on, ignored");
        return;
    }

    ai_rec_wifi_dlps_hold(true);
    ai_rec_wifi.wifi_state = WIFI_STATE_POWERING_ON;
    ai_rec_wifi.wifi_pwr_on_timed_out = false;
    app_start_timer(&timer_handle_wifi_ready, "ai_rec_wifi_ready",
                    ai_rec_wifi_timer_id, AI_REC_WIFI_TIMER_READY, 0, false,
                    AI_REC_WIFI_READY_TIMEOUT_MS);

    if (tport == NULL || tport->power_on == NULL ||
        !tport->power_on(NULL, NULL))
    {
        APP_PRINT_ERROR0("wifi_power_on: post power-on msg failed");
        app_stop_timer(&timer_handle_wifi_ready);
        ai_rec_wifi.wifi_state = WIFI_STATE_POWERED_OFF;
        ai_rec_wifi_dlps_hold(false);
        ai_rec_trans_send_wifi_power_on_evt(WIFI_RESULT_HARDWARE_ERROR, WIFI_IF_UNKNOWN);
    }
}

static void ai_rec_wifi_timeout_cb(uint8_t timer_evt, uint16_t param)
{
    (void)param;

    if (timer_evt == AI_REC_WIFI_TIMER_READY)
    {
        app_stop_timer(&timer_handle_wifi_ready);
        if (ai_rec_wifi.wifi_state == WIFI_STATE_POWERING_ON)
        {
            APP_PRINT_ERROR0("wifi_power_on: module ready timeout -> 0x13");
            ai_rec_wifi.wifi_state = WIFI_STATE_POWERED_OFF;
            ai_rec_wifi.wifi_pwr_on_timed_out = true;
            ai_rec_trans_send_wifi_power_on_evt(WIFI_RESULT_TIMEOUT, WIFI_IF_UNKNOWN);
        }
    }
}

/**
 * @brief CMD_WIFI_POWER_OFF (0x0698) handler. spec x7.5.
 *
 *  Byte0 Flags: Bit0=Force (power off even if linked; disconnect first),
 *               Bit1=Forget credential (informational - no persistent store yet).
 *  Powers the module down (SPI WIFI_EN low / SDIO wifi_enable(false)); the reply
 *  is near-synchronous (no banner wait).
 */
static void ai_rec_trans_handle_wifi_power_off(uint8_t *p, uint16_t plen)
{
    uint8_t flags  = (plen >= 1) ? p[0] : 0;
    bool    force  = (flags & 0x01) != 0;
    bool    forget = (flags & 0x02) != 0;   /* informational */
    APP_PRINT_INFO2("wifi_power_off: flags=0x%02x state=%d",
                    flags, ai_rec_wifi.wifi_state);

    const wifi_transport_ops_t *tport = wifi_transport_get();

    /* Abort an in-flight bring-up so a later READY is not latched. */
    if (ai_rec_wifi.wifi_state == WIFI_STATE_POWERING_ON ||
        ai_rec_wifi.wifi_pwr_on_timed_out)
    {
        app_stop_timer(&timer_handle_wifi_ready);
        ai_rec_wifi.wifi_pwr_on_timed_out = false;
        if (tport && tport->power_down)
        {
            tport->power_down(true, NULL, NULL);
        }
        ai_rec_wifi_dlps_hold(false);
    }

    /* Already off -> idempotent 0x15. */
    if (!ai_rec_wifi.wifi_pwr_on)
    {
        ai_rec_wifi.wifi_state = WIFI_STATE_POWERED_OFF;
        ai_rec_trans_send_wifi_power_off_evt(WIFI_RESULT_SUCCESS);
        return;
    }

    bool linked = (ai_rec_wifi.wifi_state == WIFI_STATE_CONNECTING   ||
                   ai_rec_wifi.wifi_state == WIFI_STATE_CONNECTED    ||
                   ai_rec_wifi.wifi_state == WIFI_STATE_ATPS_PENDING ||
                   ai_rec_wifi.wifi_state == WIFI_STATE_ATPI_PENDING ||
                   ai_rec_wifi.wifi_state == WIFI_STATE_DISCONNECTING);

    /* Linked and not forced -> reject; host must CMD_WIFI_DISCONNECT first. */
    if (linked && !force)
    {
        APP_PRINT_WARN0("wifi_power_off: still linked and Force=0 -> 0x18 busy");
        ai_rec_trans_send_wifi_power_off_evt(WIFI_RESULT_BUSY);
        return;
    }

    if (tport && tport->power_down)
    {
        tport->power_down(true, NULL, NULL);
    }
    ai_rec_wifi_dlps_hold(false);

    /* Reset all WiFi state to powered-off. */
    ai_rec_wifi.wifi_pwr_on     = false;
    ai_rec_wifi.wifi_auto_connected = false;
    ai_rec_wifi.wifi_state      = WIFI_STATE_POWERED_OFF;
    ai_rec_wifi.wifi_ip         = 0;
    ai_rec_wifi.wifi_rssi       = 0;
    ai_rec_wifi.wifi_connect_pending = false;
    /* Drop the WiFi CI request without an update; the next BLE transfer
     * sets the CI. */
    app_ai_record_protocol_conn_param_clear(AI_REC_CONN_REQ_WIFI);
    if (forget)
    {
        ai_rec_wifi.wifi_ssid[0] = '\0';   /* informational: clear runtime SSID */
    }
    ai_rec_trans_send_wifi_power_off_evt(WIFI_RESULT_SUCCESS);
}

/* ---- Interfaces -----------------------------------------------------------*/

static void ai_rec_wifi_event_handler(wifi_at_evt_type_t evt, void *p_data, uint16_t len)
{
    (void)len;

    switch (evt)
    {
    case WIFI_AT_EVT_MODULE_READY:
        ai_rec_wifi_on_ready();
        break;

    case WIFI_AT_EVT_WIFI_GOT_IP:
        ai_rec_wifi_on_got_ip((const wifi_at_ip_addr_t *)p_data);
        break;

    case WIFI_AT_EVT_WIFI_DISCONNECTED:
        ai_rec_wifi.wifi_auto_connected = false;
        if (ai_rec_wifi.wifi_state == WIFI_STATE_CONNECTED)
        {
            ai_rec_wifi_on_disconnect_rsp(NULL, NULL);
        }
        break;

    default:
        break;
    }
}

void app_ai_record_wifi_init(void)
{
    if (ai_rec_wifi_timer_id == 0)
    {
        app_timer_reg_cb(ai_rec_wifi_timeout_cb, &ai_rec_wifi_timer_id);
    }

    if (!wifi_transport_register_callback(ai_rec_wifi_event_handler))
    {
        APP_PRINT_ERROR0("app_ai_record_wifi_init: event callback register failed");
    }
}

void app_ai_record_wifi_shutdown(void)
{
    /* System power-off: drop WIFI_EN and the DLPS hold in any state. */
    const wifi_transport_ops_t *tport = wifi_transport_get();

    app_stop_timer(&timer_handle_wifi_ready);
    if (tport && tport->power_down)
    {
        tport->power_down(true, NULL, NULL);
    }
    ai_rec_wifi_dlps_hold(false);
    ai_rec_wifi.wifi_pwr_on           = false;
    ai_rec_wifi.wifi_pwr_on_timed_out = false;
    ai_rec_wifi.wifi_auto_connected   = false;
    ai_rec_wifi.wifi_connect_pending  = false;
    ai_rec_wifi.wifi_state            = WIFI_STATE_POWERED_OFF;
}

void app_ai_record_wifi_power_off_from_tcp(const uint8_t *body, uint16_t body_len)
{
    app_ai_record_wifi_handle_cmd(CMD_WIFI_POWER_OFF, (uint8_t *)body, body_len);
}

void app_ai_record_wifi_handle_cmd(uint16_t cmd_id, uint8_t *p, uint16_t plen)
{
    switch (cmd_id)
    {
    case CMD_WIFI_CONNECT:
        ai_rec_trans_handle_wifi_connect(p, plen);
        break;

    case CMD_WIFI_DISCONNECT:
        ai_rec_trans_handle_wifi_disconnect(p, plen);
        break;

    case CMD_WIFI_GET_STATUS:
        ai_rec_trans_handle_wifi_get_status(p, plen);
        break;

    case CMD_WIFI_POWER_ON:
        ai_rec_trans_handle_wifi_power_on(p, plen);
        break;

    case CMD_WIFI_POWER_OFF:
        ai_rec_trans_handle_wifi_power_off(p, plen);
        break;
    default:
        APP_PRINT_WARN1("unknown cmd_id 0x%04x", cmd_id);
        break;
    }
}
#endif
