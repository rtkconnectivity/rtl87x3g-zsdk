/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#ifndef _SPI_ATCMD_DEMO_H_
#define _SPI_ATCMD_DEMO_H_

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdint.h>

/**
 * @brief Run one canned AT flow for CMD_AT_CMD_WLCONN: connect to a built-in
 *        test AP, or disconnect. Debug/bring-up aid only.
 *
 * @param act  the host's raw payload byte (T_HOST_WIFI_AT_ACT in app_cmd.h).
 */
void app_spi_atcmd_demo(uint8_t act);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* _SPI_ATCMD_DEMO_H_ */
