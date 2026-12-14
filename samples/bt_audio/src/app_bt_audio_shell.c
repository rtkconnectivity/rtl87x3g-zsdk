/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#include <zephyr/shell/shell.h>
#include <zephyr/shell/shell_uart.h>
#include "app_bt_audio_shell.h"

bool console_write(uint8_t *buf, uint32_t len)
{
    const struct shell *shell = shell_backend_uart_get_ptr();

    if ((shell == NULL) || (buf == NULL))
    {
        return false;
    }

    shell_fprintf(shell, SHELL_NORMAL, "%.*s", (int)len, (const char *)buf);
    return true;
}
