/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */
#include <zephyr/kernel.h>
#include "trace.h"
#include "os_msg.h"
#include "os_task.h"
#include "os_sched.h"
#include "wdg.h"
#include "wifi_8711_app.h"
#include "wifi_transport.h"
#include "wifi_transport_spi.h"
#include "app_spi_common.h"
#include "app_spi_api.h"
#include "app_spi_atcmd.h"
#include "rtl876x_pinmux.h"
#include "app_flags.h"

#if F_APP_WIFI_PTA_SUPPORT
#include <gap_vendor.h>
#include "app_ai_record.h"
#endif


#define WIFI_8711_WIFI_EN_PIN       ADC_0

BUILD_ASSERT((int)WIFI_8711_EVENT_SPI_MASTER_DATA_IN == (int)IO_SPI_MASTER_DATA_IN);
BUILD_ASSERT((int)WIFI_8711_EVENT_SPI_MASTER_TRIGGER == (int)IO_SPI_MASTER_TRIGGER);

#define WIFI_8711_MSG_QUEUE_DEPTH   0x10
#define WIFI_8711_TASK_STACK_SIZE   (1024 * 6)
#define WIFI_8711_TASK_PRIORITY     2   /* same band as the app / wifi tasks */

static void *wifi_8711_msg_queue_handle = NULL;
static void *wifi_8711_task_handle      = NULL;

static void wifi_8711_task(void *p_param);

bool app_send_msg_to_wifi_8711_task(T_WIFI_8711_MSG *p_msg)
{
    if (wifi_8711_msg_queue_handle == NULL ||
        os_msg_send(wifi_8711_msg_queue_handle, p_msg, 0) == false)
    {
        APP_PRINT_ERROR0("[wifi8711] send msg to wifi_8711 task fail !");
        return false;
    }
    return true;
}

static void wifi_8711_task(void *p_param)
{
    T_WIFI_8711_MSG msg;

    (void)p_param;

    while (1)
    {
        wdg_kick();

        if (os_msg_recv(wifi_8711_msg_queue_handle, &msg, 0xFFFFFFFF) == true)
        {
            switch ((T_WIFI_8711_EVENT)msg.event)
            {
#if defined(CONFIG_WIFI_8711_ROLE_MASTER)
            case WIFI_8711_EVENT_SPI_MASTER_DATA_IN:
            case WIFI_8711_EVENT_SPI_MASTER_TRIGGER:
                /* event id == IO_SPI_MSG_TYPE subtype (enums kept in sync) */
                app_spi_msg_handle((uint8_t)msg.event, msg.buf);
                break;
#endif

#if defined(CONFIG_WIFI_8711_CMD)
            case WIFI_8711_EVENT_ATCMD_FLOW_CTRL:
                spi_atcmd_flow_ctrl_handler();
                break;
#endif

            case WIFI_8711_EVENT_USER_CB:
                if (msg.msg_cb != NULL)
                {
                    msg.msg_cb(msg.buf);
                }
                break;

            default:
                break;
            }
        }
    }
}

void wifi_8711_init(void)
{
#if defined(CONFIG_WIFI_8711_CMD)
    wifi_transport_register(&g_spi_transport);
    Pad_Config(WIFI_8711_WIFI_EN_PIN, PAD_SW_MODE, PAD_IS_PWRON, PAD_PULL_DOWN, PAD_OUT_ENABLE,
               PAD_OUT_LOW);
#endif

    if (wifi_8711_msg_queue_handle == NULL)
    {
        os_msg_queue_create(&wifi_8711_msg_queue_handle, "wifi_8711 msg queue",
                            WIFI_8711_MSG_QUEUE_DEPTH, sizeof(T_WIFI_8711_MSG));
    }
    if (wifi_8711_task_handle == NULL)
    {
        os_task_create(&wifi_8711_task_handle, "wifi_8711 task", wifi_8711_task,
                       NULL, WIFI_8711_TASK_STACK_SIZE, WIFI_8711_TASK_PRIORITY);
    }

#if defined(CONFIG_WIFI_8711_CMD)
    app_spi_atcmd_init();
#endif

#if defined(CONFIG_WIFI_8711_ROLE_MASTER)
    app_spi_master_init();
#endif

    APP_PRINT_INFO0("[wifi8711] module init done");
}

#if defined(CONFIG_WIFI_8711_CMD)
/* Power control is driven only by the AT transport (wifi_transport_spi.c). */
void wifi_8711_power_down(void)
{
    const wifi_transport_ops_t *tport = wifi_transport_get();

    /* Stop the bus before cutting power so SPI1 never drives an unpowered 8711. */
    if (tport != NULL && tport->deinit != NULL)
    {
        tport->deinit();
    }

    APP_PRINT_INFO0("[wifi8711] power down (WIFI_EN low)");
    Pad_Config(WIFI_8711_WIFI_EN_PIN, PAD_SW_MODE, PAD_IS_PWRON, PAD_PULL_DOWN, PAD_OUT_ENABLE,
               PAD_OUT_LOW);

    if (tport != NULL && tport->file_upload_deinit != NULL)
    {
        tport->file_upload_deinit();
    }
    app_spi_atcmd_reset();
}

void wifi_8711_power_on(void *p_arg)
{
    (void)p_arg;
    app_spi_atcmd_reset();
    app_spi_master_init();

    /* WIFI_EN (P0_0/GPIOA0) high */
    Pad_Config(WIFI_8711_WIFI_EN_PIN, PAD_SW_MODE, PAD_IS_PWRON, PAD_PULL_UP, PAD_OUT_ENABLE,
               PAD_OUT_HIGH);

#if F_APP_WIFI_PTA_SUPPORT
    Pinmux_Config(PIN_WL_ACT, BT_COEX_I_0);
    Pinmux_Config(PIN_BT_ACT, BT_COEX_O_1);
    Pinmux_Config(PIN_BT_STAT, BT_COEX_O_2);
    Pad_Config(PIN_WL_ACT, PAD_PINMUX_MODE, PAD_IS_PWRON, PAD_PULL_NONE, PAD_OUT_DISABLE, PAD_OUT_HIGH);
    Pad_Config(PIN_BT_ACT, PAD_PINMUX_MODE, PAD_IS_PWRON, PAD_PULL_DOWN, PAD_OUT_DISABLE, PAD_OUT_HIGH);
    Pad_Config(PIN_BT_STAT, PAD_PINMUX_MODE, PAD_IS_PWRON, PAD_PULL_DOWN, PAD_OUT_DISABLE,
               PAD_OUT_HIGH);
    uint8_t param[1] = {1};
    gap_vendor_cmd_req(0xfdad, 1, param);
#endif

    APP_PRINT_INFO0("wifi_power_on(spi): SPI re-synced, 8711 powered, waiting for ATCMD READY");
}
#endif /* CONFIG_WIFI_8711_CMD */
