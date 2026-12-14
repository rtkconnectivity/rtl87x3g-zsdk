/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */
#if CONFIG_REALTEK_APP_AI_RECORD

#include "wifi_transport.h"

static const wifi_transport_ops_t *s_active_transport = NULL;

bool wifi_transport_register(const wifi_transport_ops_t *t)
{
    s_active_transport = t;
    return (t != NULL);
}

const wifi_transport_ops_t *wifi_transport_get(void)
{
    return s_active_transport;
}

bool wifi_transport_register_callback(wifi_at_evt_cb_t cb)
{
    const wifi_transport_ops_t *t = wifi_transport_get();
    if (t && t->register_callback)
    {
        return t->register_callback(cb);
    }
    return false;
}
#endif
