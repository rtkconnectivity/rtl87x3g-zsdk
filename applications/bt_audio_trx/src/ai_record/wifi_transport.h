/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#ifndef _WIFI_TRANSPORT_H_
#define _WIFI_TRANSPORT_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "wifi_transport_types.h"

typedef struct
{
    uint8_t mode;
    uint8_t ic_type;
    uint8_t song_format_type;
    uint8_t transport_cap;
    uint16_t tcp_port;
    const char *sd_mount;
} wifi_upload_cfg_t;

typedef struct
{
    const char *name;
    wifi_transport_interface_t interface;

    bool (*init)(void);
    void (*deinit)(void);
    bool (*register_callback)(wifi_at_evt_cb_t cb);

    bool (*queue_fill)(uint8_t cmd_type, const char *param,
                       wifi_at_done_cb_t done_cb, void *p_ctx);
    void (*trigger_send)(void);
    bool (*sendraw)(const char *cmd_line, const uint8_t *raw, uint16_t raw_len,
                    wifi_at_done_cb_t done_cb, void *p_ctx);

    int (*file_upload_init)(const wifi_upload_cfg_t *cfg);
    void (*file_upload_deinit)(void);
    bool (*file_upload_is_busy)(void);
    void (*file_upload_restore_clk)(void);

    void (*prepare_boot)(void);
    void (*rx_gate_open)(void);
    uint16_t (*get_tcp_port)(void);

    bool (*power_on)(wifi_at_done_cb_t done_cb, void *p_ctx);
    bool (*power_down)(bool disable_pin, wifi_at_done_cb_t done_cb, void *p_ctx);

    bool (*connect_ap)(const char *ssid, const char *password,
                       wifi_at_done_cb_t done_cb, void *p_ctx);
    bool (*disconnect_ap)(wifi_at_done_cb_t done_cb, void *p_ctx);
    bool (*start_tcp_server)(uint16_t port, wifi_at_done_cb_t done_cb,
                             void *p_ctx);
    bool (*query_ip)(wifi_at_done_cb_t done_cb, void *p_ctx);
} wifi_transport_ops_t;

bool wifi_transport_register(const wifi_transport_ops_t *transport);
const wifi_transport_ops_t *wifi_transport_get(void);
bool wifi_transport_register_callback(wifi_at_evt_cb_t cb);

#ifdef __cplusplus
}
#endif

#endif /* _WIFI_TRANSPORT_H_ */
