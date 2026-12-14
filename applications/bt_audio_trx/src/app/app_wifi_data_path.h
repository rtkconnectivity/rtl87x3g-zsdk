/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#ifndef _APP_WIFI_DATA_PATH_H_
#define _APP_WIFI_DATA_PATH_H_

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdint.h>
#include <stdbool.h>

/**
 * @file  app_wifi_data_path.h
 * @brief tt DATA traffic of the AT-over-SPI link: uplink push, downlink
 *        reassembly. App side, deliberately outside wifi_8711.
 */

/** @brief Install both data hooks and start the streaming TX task.
 *  @note  Call after wifi_8711_init(): the AT engine must already be up. */
void app_wifi_data_path_init(void);

/**
 * @brief Is a transparent transfer still open (">>>" seen, not yet closed)?
 *
 * While true the link is committed to ONE transfer: injecting other SPI data
 * loses sync, as the slave reads everything as payload.
 *
 * @return true while the data phase is open.
 */
bool app_wifi_data_path_is_busy(void);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* _APP_WIFI_DATA_PATH_H_ */
