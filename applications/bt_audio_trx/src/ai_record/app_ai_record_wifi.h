/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#ifndef _APP_AI_RECORD_WIFI_H_
#define _APP_AI_RECORD_WIFI_H_

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdint.h>
#include <stdbool.h>
#include "wifi_transport_types.h"
#include "app_ai_record_protocol.h"

/*============================================================================*
 *                              CMD_WIFI_*  Definitions  (spec V4.1 x7)
 *============================================================================*/

/** @brief Spec-imposed length caps. */
#define AI_REC_WIFI_SSID_MAX                WIFI_TRANSPORT_SSID_MAX
#define AI_REC_WIFI_PASS_MAX                WIFI_TRANSPORT_PASS_MAX

/**< TCP server port for file transfer */
#define AI_REC_WIFI_TCP_PORT                5001

/** @brief WiFi result codes (EVT_WIFI_CONNECT / DISCONNECT byte 0). */
typedef enum
{
    WIFI_RESULT_SUCCESS             = 0x01,
    WIFI_RESULT_AP_NOT_FOUND        = 0x10,
    WIFI_RESULT_AUTH_FAIL           = 0x11,
    WIFI_RESULT_DHCP_FAIL           = 0x12,
    WIFI_RESULT_TIMEOUT             = 0x13,
    WIFI_RESULT_HARDWARE_ERROR      = 0x14,
    WIFI_RESULT_ALREADY_CONNECTED   = 0x15,
    WIFI_RESULT_NOT_SUPPORTED       = 0x16,
    WIFI_RESULT_NOT_POWERED_ON      = 0x17,
    WIFI_RESULT_BUSY                = 0x18,
} T_AI_REC_WIFI_RESULT;

/** @brief EVT_WIFI_POWER_ON byte 1 values reported by the active transport. */
typedef wifi_transport_interface_t T_AI_REC_WIFI_INTERFACE;

#define WIFI_IF_SPI_8711   WIFI_TRANSPORT_IF_SPI_8711
#define WIFI_IF_SDIO_8783  WIFI_TRANSPORT_IF_SDIO_8783
#define WIFI_IF_UNKNOWN    WIFI_TRANSPORT_IF_UNKNOWN

/** @brief WiFi state machine (EVT_WIFI_GET_STATUS byte 0).
 *         Initial value is DISCONNECTED (0x00) - works with the bss
 *         memset-zero initialisation of T_AI_REC_TRANS_DB. */
typedef enum
{
    WIFI_STATE_DISCONNECTED  = 0x00,
    WIFI_STATE_CONNECTING    = 0x01,
    WIFI_STATE_CONNECTED     = 0x02,
    WIFI_STATE_DISCONNECTING = 0x03,
    WIFI_STATE_FAIL          = 0x04,
    WIFI_STATE_ATPS_PENDING  = 0x05,
    WIFI_STATE_ATPI_PENDING  = 0x06,
    WIFI_STATE_POWERING_ON   = 0x07,
    WIFI_STATE_POWERED_OFF   = 0x08,
} T_AI_REC_WIFI_STATE;

/*============================================================================*
 *                              Interfaces
 *============================================================================*/

/* Init the WiFi module. Called from app_ai_record_file_trans_init(). */
void app_ai_record_wifi_init(void);
void app_ai_record_wifi_power_off_from_tcp(const uint8_t *body, uint16_t body_len);
/* Power the module off on SYS_EVENT_POWER_OFF; sends no EVT. */
void app_ai_record_wifi_shutdown(void);

/* Dispatch a CMD_WIFI_* (0x069x) received from the host, or 0 / non-wifi. */
void app_ai_record_wifi_handle_cmd(uint16_t cmd_id, uint8_t *p, uint16_t plen);


#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* _APP_AI_RECORD_WIFI_H_ */
