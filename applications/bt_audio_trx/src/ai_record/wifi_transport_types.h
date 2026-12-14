/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#ifndef _WIFI_TRANSPORT_TYPES_H_
#define _WIFI_TRANSPORT_TYPES_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#define WIFI_TRANSPORT_MAX_CBS          8
#define WIFI_TRANSPORT_SSID_MAX         32
#define WIFI_TRANSPORT_PASS_MAX         64

typedef enum
{
    WIFI_TRANSPORT_IF_SPI_8711  = 0x00,
    WIFI_TRANSPORT_IF_SDIO_8783 = 0x01,
    WIFI_TRANSPORT_IF_UNKNOWN   = 0xFF,
} wifi_transport_interface_t;

typedef enum
{
    WIFI_AT_EVT_CMD_RESPONSE,
    WIFI_AT_EVT_WIFI_CONNECTED,
    WIFI_AT_EVT_WIFI_GOT_IP,
    WIFI_AT_EVT_WIFI_DISCONNECTED,
    WIFI_AT_EVT_UNKNOWN_DATA,
    WIFI_AT_EVT_MODULE_READY,
} wifi_at_evt_type_t;

typedef enum
{
    WIFI_AT_RSP_OK,
    WIFI_AT_RSP_ERROR,
    WIFI_AT_RSP_TIMEOUT,
} wifi_at_rsp_state_t;

typedef union
{
    uint32_t addr;
    uint8_t octets[4];
} wifi_at_ip_addr_t;

typedef struct
{
    wifi_at_rsp_state_t state;
    const char *p_rsp;
    wifi_at_ip_addr_t ip;
    uint16_t port;
    bool has_ip;
    bool has_port;
    uint8_t err_code;
} wifi_at_result_t;

typedef void (*wifi_at_done_cb_t)(const wifi_at_result_t *p_result, void *p_ctx);
typedef void (*wifi_at_evt_cb_t)(wifi_at_evt_type_t evt, void *p_data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* _WIFI_TRANSPORT_TYPES_H_ */
