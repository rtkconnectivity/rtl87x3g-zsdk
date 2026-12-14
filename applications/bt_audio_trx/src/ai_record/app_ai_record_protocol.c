/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#if CONFIG_REALTEK_APP_AI_RECORD

#include <stdlib.h>
#include <string.h>
#include "trace.h"
#include "gatt.h"
#include "ble_conn.h"
#include "app_ai_record_protocol.h"
#include "app_ai_record_file_trans.h"
#include "app_ai_record_wifi.h"

/** @brief LE connection parameter profiles (interval units: 1.25 ms,
 *         timeout units: 10 ms). */
typedef enum
{
    AI_REC_CONN_PROFILE_IDLE     = 0,
    AI_REC_CONN_PROFILE_BLE_XFER = 1,
    AI_REC_CONN_PROFILE_WIFI     = 2,
    AI_REC_CONN_PROFILE_NONE     = 0xFF,   /* nothing applied on this link yet */
} T_AI_REC_CONN_PROFILE;

typedef struct
{
    uint16_t interval_min;
    uint16_t interval_max;
    uint16_t latency;
    uint16_t supervision_timeout;
} T_AI_REC_CONN_PARAM;

static const T_AI_REC_CONN_PARAM ai_rec_conn_param_table[] =
{
    [AI_REC_CONN_PROFILE_IDLE]     = {0x18, 0x28, 0, 500},   /* 30-50 ms, GAP default */
    [AI_REC_CONN_PROFILE_BLE_XFER] = {0x06, 0x0C, 0, 500},   /* 7.5-15 ms */
    [AI_REC_CONN_PROFILE_WIFI]     = {0x184, 0x190, 0, 600}, /* 485-500 ms */
};

static struct
{
    T_AI_RECORD_PROTOCOL_LINK link;
    bool valid;
    bool notify_enabled;
    uint8_t tx_seq;
    uint8_t conn_req_mask;          /* T_AI_REC_CONN_REQ bits */
    uint8_t conn_profile_applied;   /* T_AI_REC_CONN_PROFILE */
} protocol_db;

static T_AI_REC_CONN_PROFILE app_ai_record_protocol_conn_profile_select(void)
{
    if (protocol_db.conn_req_mask & AI_REC_CONN_REQ_BLE_XFER)
    {
        return AI_REC_CONN_PROFILE_BLE_XFER;
    }
    if (protocol_db.conn_req_mask & AI_REC_CONN_REQ_WIFI)
    {
        return AI_REC_CONN_PROFILE_WIFI;
    }
    return AI_REC_CONN_PROFILE_IDLE;
}

/**
 * @brief Request the profile for the current mask if it changed.
 *
 * Does not wait for the update result; LE credits pace notifications and
 * the LL keeps ACL data flowing across the update instant.
 */
static void app_ai_record_protocol_conn_param_apply(void)
{
    T_AI_REC_CONN_PROFILE profile = app_ai_record_protocol_conn_profile_select();

    if (profile == protocol_db.conn_profile_applied)
    {
        return;
    }
    if (!protocol_db.valid ||
        (protocol_db.link.chann_type != GAP_CHANN_TYPE_LE_ATT &&
         protocol_db.link.chann_type != GAP_CHANN_TYPE_LE_ECFC))
    {
        return;
    }

    const T_AI_REC_CONN_PARAM *param = &ai_rec_conn_param_table[profile];
    bool ret = ble_set_prefer_conn_param(protocol_db.link.conn_id,
                                         param->interval_min,
                                         param->interval_max,
                                         param->latency,
                                         param->supervision_timeout);
    APP_PRINT_INFO6("ai_record_protocol: conn profile %d -> %d, CI 0x%02x-0x%02x "
                    "timeout %d ret %d",
                    protocol_db.conn_profile_applied, profile,
                    param->interval_min, param->interval_max,
                    param->supervision_timeout, ret);
    protocol_db.conn_profile_applied = (uint8_t)profile;
}

void app_ai_record_protocol_conn_param_request(T_AI_REC_CONN_REQ req, bool enable)
{
    if (enable)
    {
        protocol_db.conn_req_mask |= (uint8_t)req;
    }
    else
    {
        protocol_db.conn_req_mask &= (uint8_t)~req;
    }
    app_ai_record_protocol_conn_param_apply();
}

void app_ai_record_protocol_conn_param_clear(T_AI_REC_CONN_REQ req)
{
    protocol_db.conn_req_mask &= (uint8_t)~req;
}

uint8_t app_ai_record_protocol_next_seq(void)
{
    protocol_db.tx_seq++;
    if (protocol_db.tx_seq == 0)
    {
        protocol_db.tx_seq = 1;
    }
    return protocol_db.tx_seq;
}

static bool app_ai_record_protocol_link_matches(const T_RECORD_TRANS_LINK *link)
{
    return protocol_db.valid && link != NULL &&
           protocol_db.link.conn_handle == link->conn_handle &&
           protocol_db.link.cid == link->cid;
}

static void app_ai_record_protocol_bind(const T_RECORD_TRANS_LINK *link)
{
    protocol_db.link.conn_id = link->conn_id;
    protocol_db.link.conn_handle = link->conn_handle;
    protocol_db.link.cid = link->cid;
    protocol_db.link.chann_type = link->chann_type;
    protocol_db.valid = true;
}

static T_APP_RESULT app_ai_record_protocol_dispatch(uint16_t length, uint8_t *p_value)
{
    if (p_value == NULL || length < (PKT_HEADER_LEN + PKT_OP_CODE_LEN))
    {
        return APP_RESULT_INVALID_PDU;
    }
    if (p_value[0] != PKT_SINC_WORD)
    {
        return APP_RESULT_INVALID_PDU;
    }

    uint16_t packet_len = (uint16_t)p_value[2] | ((uint16_t)p_value[3] << 8);
    if (packet_len < PKT_OP_CODE_LEN ||
        length != (uint16_t)(PKT_HEADER_LEN + packet_len))
    {
        return APP_RESULT_INVALID_PDU;
    }

    uint16_t cmd_id = (uint16_t)p_value[4] | ((uint16_t)p_value[5] << 8);
    uint8_t *params = p_value + AI_REC_NOTIFY_HDR_LEN;
    uint16_t params_len = (uint16_t)(packet_len - PKT_OP_CODE_LEN);

    switch (cmd_id)
    {
    case CMD_WIFI_CONNECT:
    case CMD_WIFI_DISCONNECT:
    case CMD_WIFI_GET_STATUS:
    case CMD_WIFI_POWER_ON:
    case CMD_WIFI_POWER_OFF:
        app_ai_record_wifi_handle_cmd(cmd_id, params, params_len);
        break;

    case CMD_EVENT_ACK:
    case CMD_QUERY_INFO:
    case CMD_UPLOAD_FILE:
    case CMD_UPLOAD_CANCEL:
    case CMD_SCAN_FILES:
        return app_ai_record_file_trans_handle_cmd(cmd_id, params, params_len);

    default:
        APP_PRINT_WARN1("ai_record_protocol: unknown cmd 0x%04x", cmd_id);
        break;
    }

    return APP_RESULT_SUCCESS;
}

static T_APP_RESULT app_ai_record_protocol_service_cb(uint8_t type, void *p_data)
{
    if (p_data == NULL)
    {
        return APP_RESULT_APP_ERR;
    }

    T_RECORD_TRANS_CALLBACK_DATA *data = p_data;

    switch (type)
    {
    case GATT_MSG_RECORD_TRANS_SERVER_WRITE:
        if (protocol_db.valid &&
            !app_ai_record_protocol_link_matches(&data->link))
        {
            return APP_RESULT_APP_ERR;
        }
        /* The stack may handle the CCCD write without our cb, so a valid
         * write also binds the link and arms notify. */
        if (!protocol_db.notify_enabled)
        {
            app_ai_record_protocol_bind(&data->link);
            protocol_db.notify_enabled = true;
            protocol_db.tx_seq = 0;
            app_ai_record_file_trans_session_open();
        }
        return app_ai_record_protocol_dispatch(data->msg_data.write.length,
                                               data->msg_data.write.p_value);

    case GATT_MSG_RECORD_TRANS_SERVER_CCCD_UPDATE:
        if (data->msg_data.cccd.cccd_bits & GATT_CLIENT_CHAR_CONFIG_NOTIFY)
        {
            if (protocol_db.valid &&
                !app_ai_record_protocol_link_matches(&data->link))
            {
                return APP_RESULT_APP_ERR;
            }
            app_ai_record_protocol_bind(&data->link);
            if (!protocol_db.notify_enabled)
            {
                protocol_db.notify_enabled = true;
                protocol_db.tx_seq = 0;
                app_ai_record_file_trans_session_open();
            }
            /* Re-apply surviving requests (e.g. WiFi still up after reconnect);
             * leave the central's choice alone when nothing is requested. */
            if (protocol_db.conn_req_mask != 0)
            {
                app_ai_record_protocol_conn_param_apply();
            }
        }
        else if (app_ai_record_protocol_link_matches(&data->link))
        {
            protocol_db.notify_enabled = false;
            app_ai_record_file_trans_session_close();
            memset(&protocol_db.link, 0, sizeof(protocol_db.link));
            protocol_db.valid = false;
            protocol_db.tx_seq = 0;
            /* Keep conn_req_mask: WiFi requests outlive the BLE link. */
            protocol_db.conn_profile_applied = AI_REC_CONN_PROFILE_NONE;
        }
        return APP_RESULT_SUCCESS;

    default:
        return APP_RESULT_APP_ERR;
    }
}

void app_ai_record_protocol_init(void)
{
    memset(&protocol_db, 0, sizeof(protocol_db));
    protocol_db.conn_profile_applied = AI_REC_CONN_PROFILE_NONE;
    record_trans_reg_srv(app_ai_record_protocol_service_cb);
}

bool app_ai_record_protocol_send_event(uint16_t event_id,
                                       const uint8_t *body,
                                       uint16_t body_len)
{
    if (!protocol_db.valid || !protocol_db.notify_enabled)
    {
        return false;
    }

    uint16_t payload_len = (uint16_t)(PKT_OP_CODE_LEN + body_len);
    uint16_t total_len = (uint16_t)(PKT_HEADER_LEN + payload_len);
    uint8_t *buffer = malloc(total_len);
    if (buffer == NULL)
    {
        return false;
    }

    buffer[0] = PKT_SINC_WORD;
    buffer[1] = app_ai_record_protocol_next_seq();
    buffer[2] = (uint8_t)(payload_len & 0xFF);
    buffer[3] = (uint8_t)(payload_len >> 8);
    buffer[4] = (uint8_t)(event_id & 0xFF);
    buffer[5] = (uint8_t)(event_id >> 8);
    if (body != NULL && body_len != 0)
    {
        memcpy(buffer + AI_REC_NOTIFY_HDR_LEN, body, body_len);
    }

    bool result = app_ai_record_protocol_send_packet(buffer, total_len);
    free(buffer);
    return result;
}

bool app_ai_record_protocol_send_packet(uint8_t *packet, uint16_t packet_len)
{
    if (!protocol_db.valid || !protocol_db.notify_enabled || packet == NULL)
    {
        return false;
    }

    return record_trans_service_send_notification(protocol_db.link.conn_handle,
                                                  protocol_db.link.cid,
                                                  packet, packet_len);
}

bool app_ai_record_protocol_get_link(T_AI_RECORD_PROTOCOL_LINK *link)
{
    if (!protocol_db.valid || link == NULL)
    {
        return false;
    }

    *link = protocol_db.link;
    return true;
}

bool app_ai_record_protocol_notify_enabled(void)
{
    return protocol_db.valid && protocol_db.notify_enabled;
}

void app_ai_record_protocol_disconnect(uint16_t conn_handle)
{
    if (!protocol_db.valid || protocol_db.link.conn_handle != conn_handle)
    {
        return;
    }

    protocol_db.notify_enabled = false;
    app_ai_record_file_trans_session_close();
    memset(&protocol_db.link, 0, sizeof(protocol_db.link));
    protocol_db.valid = false;
    protocol_db.tx_seq = 0;
    protocol_db.conn_profile_applied = AI_REC_CONN_PROFILE_NONE;
}

#if CONFIG_RECORD_TRANS_GATT_OVER_BREDR
void app_ai_record_protocol_register_sdp(void)
{
    record_trans_sdp_register();
}
#endif

#endif /* CONFIG_REALTEK_APP_AI_RECORD */
