/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#ifndef _APP_AI_RECORD_PROTOCOL_H_
#define _APP_AI_RECORD_PROTOCOL_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>
#include "app_ai_record_service.h"

#define PKT_SINC_WORD                       0xAA
#define PKT_HEADER_LEN                      4
#define PKT_OP_CODE_LEN                     2
#define AI_REC_NOTIFY_HDR_LEN               (PKT_HEADER_LEN + PKT_OP_CODE_LEN)

/* Phone to Record_pen commands. */
#define CMD_EVENT_ACK                       0x0000
#define CMD_QUERY_INFO                      0x0680
#define CMD_WIFI_CONNECT                    0x0691
#define CMD_WIFI_DISCONNECT                 0x0692
#define CMD_WIFI_GET_STATUS                 0x0693
#define CMD_UPLOAD_FILE                     0x0694
#define CMD_UPLOAD_CANCEL                   0x0695
#define CMD_SCAN_FILES                      0x0696
#define CMD_WIFI_POWER_ON                   0x0697
#define CMD_WIFI_POWER_OFF                  0x0698

/* Record_pen to Phone events. */
#define EVT_QUERY_INFO                      0x0680
#define EVT_WIFI_CONNECT                    0x0690
#define EVT_WIFI_DISCONNECT                 0x0691
#define EVT_WIFI_GET_STATUS                 0x0692
#define EVT_UPLOAD_FILE                     0x0693
#define EVT_UPLOAD_CANCEL                   0x0694
#define EVT_SCAN_FILES                      0x0695
#define EVT_WIFI_POWER_ON                   0x0696
#define EVT_WIFI_POWER_OFF                  0x0697

typedef T_RECORD_TRANS_LINK T_AI_RECORD_PROTOCOL_LINK;

/** @brief LE connection parameter requests; BLE_XFER wins over WIFI. */
typedef enum
{
    AI_REC_CONN_REQ_BLE_XFER = 0x01,   /* BLE file transfer: short interval */
    AI_REC_CONN_REQ_WIFI     = 0x02,   /* WiFi server started: long interval */
} T_AI_REC_CONN_REQ;

void app_ai_record_protocol_init(void);

/** @brief Set or clear a request; re-applies the profile only on change. */
void app_ai_record_protocol_conn_param_request(T_AI_REC_CONN_REQ req, bool enable);

/** @brief Clear a request without updating the link; the next change re-applies. */
void app_ai_record_protocol_conn_param_clear(T_AI_REC_CONN_REQ req);

bool app_ai_record_protocol_send_event(uint16_t event_id,
                                       const uint8_t *body,
                                       uint16_t body_len);
bool app_ai_record_protocol_send_packet(uint8_t *packet, uint16_t packet_len);
uint8_t app_ai_record_protocol_next_seq(void);

bool app_ai_record_protocol_get_link(T_AI_RECORD_PROTOCOL_LINK *link);
bool app_ai_record_protocol_notify_enabled(void);
void app_ai_record_protocol_disconnect(uint16_t conn_handle);

#if CONFIG_RECORD_TRANS_GATT_OVER_BREDR
void app_ai_record_protocol_register_sdp(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* _APP_AI_RECORD_PROTOCOL_H_ */
