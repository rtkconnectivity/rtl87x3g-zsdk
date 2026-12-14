/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#ifndef _APP_WIFI_UART_H_
#define _APP_WIFI_UART_H_

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief Initialize the Wi-Fi UART device, RX buffers, and MP semaphore.
 */
void app_wifi_uart_init(void);

/* Restart uart3 DMA RX (DMA channel is lost across DLPS). */
void app_wifi_uart_rx_rearm(void);

/**
 * @brief Store received UART data in the console ring buffer.
 *
 * @param recv_buf Received data buffer.
 * @param recv_len Received data length in bytes.
 */
void wifi_uart_console_recv(uint8_t *recv_buf, uint16_t recv_len);

/* AT command interface. */

/**
 * @brief Send an AT command asynchronously.
 *
 * @param tx_data Command data.
 * @param size Command length in bytes.
 * @return true if transmission starts successfully, false otherwise.
 */
bool atcmd_send(const uint8_t *tx_data, int size);

/**
 * @brief Read data from the AT command receive buffer.
 *
 * @param recv_buf Output buffer.
 * @param recv_len Output buffer size in bytes.
 * @return Number of bytes read.
 */
uint16_t atcmd_recv(uint8_t *recv_buf, uint16_t recv_len);

/* MP command interface. */

/**
 * @brief Switch the UART receive path to MP command mode.
 *
 * @return 0 on success.
 */
int mp_open(void);

/**
 * @brief Reset the UART receive path after MP operations.
 *
 * @return 0 on success.
 */
int mp_close(void);

/**
 * @brief Send an MP command asynchronously.
 *
 * @param cmd_buf Command data.
 * @param cmd_len Command length in bytes.
 */
void mp_send(uint8_t *cmd_buf, uint16_t cmd_len);

/**
 * @brief Wait for and read an MP command response.
 *
 * @param recv_buf Output buffer.
 * @param recv_len Output buffer size in bytes.
 * @return Number of bytes read, or 0 if no response is received.
 */
uint16_t mp_recv(uint8_t *recv_buf, uint16_t recv_len);

/**
 * @brief Set the UART baud rate and restart reception.
 *
 * @param baud Target baud rate.
 * @return 0 on success, otherwise an error code.
 */
int mp_set_baudrate(uint32_t baud);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* _APP_WIFI_UART_H_ */
