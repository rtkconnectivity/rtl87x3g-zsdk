/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#include "app_spi_common.h"
#include "app_spi_api.h"
#include "app_spi_atcmd.h"   /* frame header layout (magic, HDR/cksum lengths) */
#include "app_dlps.h"
#include "wifi_8711_app.h"   /* dedicated wifi_8711 task + message queue */
#include "trace.h"
#include "os_sync.h"

#if defined(CONFIG_WIFI_8711_CMD)
#include "spi_atcmd_bulk.h"  /* bulk RX tap */
#endif

static uint8_t app_spi_xmit_status_bitmask = 0;

/* app_spi_disable_dlps() is called from the SPI completion callback (ISR
 * context) as well as task context, so the read-modify-write of the refcount
 * mask must be atomic; os_lock() masks interrupts around it (app_dlps.c guards
 * its own bitmap the same way). */
void app_spi_disable_dlps(uint8_t bit)
{
    uint32_t s = os_lock();
    app_spi_xmit_status_bitmask |= bit;
    os_unlock(s);

    app_dlps_disable(APP_DLPS_ENTER_CHECK_SPI);
}

void app_spi_enable_dlps(uint8_t bit)
{
    uint32_t s = os_lock();
    app_spi_xmit_status_bitmask &= ~bit;
    bool all_released = (app_spi_xmit_status_bitmask == 0);
    os_unlock(s);

    /* Only re-allow DLPS once the last holder (per-frame XFER + any active blast)
     * has released - this is what collapses the per-frame enable/disable churn
     * into a single disable at blast start and a single enable at blast end. */
    if (all_released)
    {
        app_dlps_enable(APP_DLPS_ENTER_CHECK_SPI);
    }
}

bool app_spi_is_transmit_done(void)
{
    return (app_spi_xmit_status_bitmask == 0) ? true : false;
}

/*============================================================================*
 *                    SPI RX frame dispatch (the one receive cb)
 *============================================================================*/

/* The frame header the 8711 puts in front of every payload. */
typedef struct
{
    uint8_t  magic[2];      /* 'A','T' */
    uint16_t len;           /* payload length */
    uint8_t  payload[0];
} spi_rx_frame_hdr_t;

static app_spi_at_text_cb_t     s_at_text_cb;
static app_spi_data_filter_cb_t s_data_filter;
static app_spi_data_claim_cb_t  s_data_claim;

void app_spi_rx_set_at_handler(app_spi_at_text_cb_t cb)
{
    s_at_text_cb = cb;
}

void app_spi_rx_set_data_filter(app_spi_data_filter_cb_t cb,
                                app_spi_data_claim_cb_t claim_fn)
{
    s_data_filter = cb;
    s_data_claim  = claim_fn;
}

void app_spi_at_text_forward(const uint8_t *text, uint16_t len)
{
    if (s_at_text_cb != NULL && text != NULL && len > 0)
    {
        s_at_text_cb(text, len);
    }
}

/**
 * @brief The single SPI receive callback: validate the frame, then route its
 *        payload by kind. Everything the 8711 sends arrives here.
 *
 *   oversized / TP window   raw bulk downlink -> counted by the tap, dropped
 *   anything else           the app's data filter, which pulls out the inbound
 *                           "[$][SKT][DATA]" records and forwards the rest as
 *                           AT text (or straight to the AT handler if no filter
 *                           is installed)
 *
 * Routing lives here rather than in the app because it is a property of the
 * wire format; only the AT-text share needs interpreting, and that is the app's.
 */
static void app_spi_rx_frame_cb(uint8_t *p_data, uint16_t data_len)
{
    if (p_data == NULL || data_len < (SPI_FRAME_HDR_LEN + SPI_FRAME_CKSUM_LEN))
    {
        return;
    }

    spi_rx_frame_hdr_t *hdr = (spi_rx_frame_hdr_t *)p_data;

    if (hdr->magic[0] != SPI_PROTO_MAGIC_0 || hdr->magic[1] != SPI_PROTO_MAGIC_1)
    {
        return;
    }

    uint16_t payload_len = hdr->len;

    if (SPI_FRAME_HDR_LEN + payload_len + SPI_FRAME_CKSUM_LEN > data_len)
    {
        APP_PRINT_ERROR2("[wifi] rx frame: req %d, act %d",
                         SPI_FRAME_HDR_LEN + payload_len + SPI_FRAME_CKSUM_LEN, data_len);
        return;
    }
    if (payload_len == 0)
    {
        return;
    }

    const uint8_t *payload = hdr->payload;

#if defined(CONFIG_WIFI_8711_CMD)
    /* 0. The data filter claims this frame: it is mid-record, or the payload
     *    holds a record tag (maybe after AT text). Either way it is a record's
     *    bytes, so the bulk tap below must not swallow it (a record is bigger
     *    than any AT line). */
    bool claimed = (s_data_claim != NULL) ? s_data_claim(payload, payload_len)
                   : false;

    if (!claimed)
    {
        /* 1. Raw bulk downlink: counted and traced by the byte tap, and kept off
         *    the AT parser (no newline, it would only overflow its buffer). */
        if (spi_atcmd_bulk_rx_tap(payload_len))
        {
            return;
        }
    }
#endif

    /* 2. AT text, possibly interleaved with "[$][SKT][DATA]" records. The data
     *    filter splits the two and forwards the text share itself. */
    if (s_data_filter != NULL)
    {
        s_data_filter(payload, payload_len);
        return;
    }

    /* 3. No data filter: pure AT text, and what it MEANS is the app's business. */
    app_spi_at_text_forward(payload, payload_len);
}

void app_spi_rx_init(void)
{
    app_spi_master_module_register(app_spi_rx_frame_cb, 0);
}

bool app_spi_msg_send(IO_SPI_MSG_TYPE subtype, void *param_buf)
{
    /* Post to the dedicated wifi_8711 task instead of the shared app task.
     * WIFI_8711_EVENT_SPI_* mirror IO_SPI_MSG_TYPE one-to-one, so the subtype
     * doubles as the event id. */
    T_WIFI_8711_MSG msg;

    msg.event = (uint16_t)subtype;
    msg.buf   = param_buf;
    // APP_PRINT_INFO1("app_spi_msg_send: subtype %d", subtype);
    return app_send_msg_to_wifi_8711_task(&msg);
}

void app_spi_msg_handle(uint8_t subtype, void *buf)
{
    IO_SPI_MSG_TYPE sub_type = (IO_SPI_MSG_TYPE)subtype;
    /* NOTE: no per-message log here - this runs on the SPI hot path (once or
     * twice per 16K frame during a bulk upload). A trace print per frame added
     * measurable per-frame latency; keep this path log-free. */
    switch (sub_type)
    {
    case IO_SPI_MASTER_DATA_IN:
        {
            app_spi_master_rx_parser(buf);
        }
        break;

    case IO_SPI_MASTER_TRIGGER:
        {
            app_spi_master_send_raw_data_trigger();
        }
    default:
        break;
    }
}
