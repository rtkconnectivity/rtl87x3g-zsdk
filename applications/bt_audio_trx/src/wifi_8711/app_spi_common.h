/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#ifndef APP_TRANSFER_PATH_MSG_H
#define APP_TRANSFER_PATH_MSG_H

#include <stdbool.h>
#include <stdint.h>
/* app_spi_msg_send() posts SPI events to the dedicated wifi_8711 task
 * (app_send_msg_to_wifi_8711_task(), see app_spi_common.c / wifi_8711_app.c)
 * rather than the shared app task. app_msg.h / os_msg.h are kept for the other
 * sources that pull them in transitively through this header. */
#include "app_msg.h"
#include "os_msg.h"

#define APP_SPI_USE_FIXED_DMA_CHANNEL   1
#define APP_SPI_FIXED_CHANNEL           8

#if (CONFIG_SOC_SERIES_RTL87X3G == 1)
#undef APP_SPI_USE_FIXED_DMA_CHANNEL
#define APP_SPI_USE_FIXED_DMA_CHANNEL   0
#endif

typedef enum
{
    IO_SPI_MASTER_DATA_IN,
    IO_SPI_MASTER_TRIGGER,
} IO_SPI_MSG_TYPE;

/**
 * @brief Handler for the AT-text share of the RX stream. Gets the frame payload
 *        verbatim: not NUL-terminated and possibly ending mid-line, so it must
 *        buffer across calls. Runs on the wifi_8711 task.
 */
typedef void (*app_spi_at_text_cb_t)(const uint8_t *payload, uint16_t len);

/**
 * @brief Install the AT-text handler. Installed by the AT engine
 *        (app_spi_atcmd_init), not called by the app directly.
 */
void app_spi_rx_set_at_handler(app_spi_at_text_cb_t cb);

/**
 * @brief Inbound transparent-DATA filter, installed by the data path outside
 *        this module. Not installed: the payload goes straight on.
 * @note  Sees every non-bulk payload BEFORE the AT engine (a binary body may
 *        contain CRLF) and forwards the AT text share itself.
 */
typedef void (*app_spi_data_filter_cb_t)(const uint8_t *payload, uint16_t len);

/**
 * @brief "This frame is mine": mid-record, or this payload starts a record.
 * @note  Such a frame must bypass the bulk tap, which would swallow a 16K
 *        record whole and drop every multi-frame one.
 *
 * @param payload  the frame payload (only its head is of interest).
 * @param len      its length.
 */
typedef bool (*app_spi_data_claim_cb_t)(const uint8_t *payload, uint16_t len);

/**
 * @brief Install the inbound-data filter above. Both NULL restores the direct
 *        path (payload -> AT engine).
 *
 * @param cb        the filter.
 * @param claim_fn  its "this frame is mine" query; NULL means "never claims".
 */
void app_spi_rx_set_data_filter(app_spi_data_filter_cb_t cb,
                                app_spi_data_claim_cb_t claim_fn);

/** @brief Hand a run of AT text to the engine. Only the data filter calls this,
 *         to pass on the text share of a mixed frame. */
void app_spi_at_text_forward(const uint8_t *text, uint16_t len);

/** @brief Attach the frame dispatcher to the SPI master. Call before
 *         app_spi_master_init(). */
void app_spi_rx_init(void);

typedef enum
{
    SPI_GPIO_STATE_INACTIVE,
    SPI_GPIO_STATE_ACTIVE,
} SPI_GPIO_STATE;

/* Software refcount over the single APP_DLPS_ENTER_CHECK_SPI hardware bit: DLPS
 * is re-allowed only once every holder released. XFER is per transaction, BLAST
 * spans a whole blast, so per-frame churn cannot clear the lock mid-stream. */
#define APP_SPI_TX_BIT                0x00000001
#define APP_SPI_RX_BIT                0x00000002
#define APP_SPI_XFER_BIT              0x00000004   /* one in-flight SPI transfer */
#define APP_SPI_BLAST_BIT             0x00000008   /* a TP uplink blast is active */

void app_spi_disable_dlps(uint8_t bit);
void app_spi_enable_dlps(uint8_t bit);
bool app_spi_is_transmit_done(void);
bool app_spi_msg_send(IO_SPI_MSG_TYPE subtype, void *param_buf);
void app_spi_clear_rx_fifo(void);
/* Dispatch one SPI event on the dedicated wifi_8711 task. @p subtype is an
 * IO_SPI_MSG_TYPE value; @p buf is the SPI rx_msg for the *_DATA_IN subtypes. */
void app_spi_msg_handle(uint8_t subtype, void *buf);

#endif
