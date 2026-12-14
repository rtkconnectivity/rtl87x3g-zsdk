/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#include <errno.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <zephyr/shell/shell.h>
#include "bt_types.h"
#include "app_io_msg.h"
#include "app_bt_audio_console.h"

#define BT_AUDIO_CONSOLE_PARAM_BUF_SIZE       40
#define BT_AUDIO_CONSOLE_NAME_MAX_LEN         (BT_AUDIO_CONSOLE_PARAM_BUF_SIZE - 4)

bool app_bt_audio_send_msg(T_IO_CONSOLE subtype, void *param_buf)
{
    T_IO_MSG msg;

    msg.type    = IO_MSG_TYPE_CONSOLE;
    msg.subtype = subtype;
    msg.u.buf   = param_buf;

    return app_io_send_msg(&msg);
}

static int app_bt_audio_send_param(const struct shell *shell, void *param_buf)
{
    if (app_bt_audio_send_msg(IO_MSG_CONSOLE_STRING_RX, param_buf) == false)
    {
        free(param_buf);
        shell_error(shell, "Failed to send command.");
        return -EIO;
    }

    return 0;
}

static int console_bredr(const struct shell *shell, size_t argc, char **argv)
{
    char       *subcmd;
    uint8_t     action;
    uint8_t     addr[6] = {0};
    uint8_t     value = 0;
    void       *param_buf;

    if (argc < 2)
    {
        goto err;
    }

    subcmd = argv[1];

    if (!strcmp(subcmd, "addr_set"))
    {
        if (argc != 9)
        {
            goto err;
        }

        if (!strcmp(argv[2], "local"))
        {
            action = BT_AUDIO_ACTION_BREDR_LOCAL_ADDR_SET;
        }
        else if (!strcmp(argv[2], "remote"))
        {
            action = BT_AUDIO_ACTION_BREDR_REMOTE_ADDR_SET;
        }
        else
        {
            goto err;
        }

        for (uint8_t i = 0; i < 6; i++)
        {
            addr[i] = (uint8_t)strtol(argv[i + 3], NULL, 0);
        }
    }
    else if (!strcmp(subcmd, "inquiry"))
    {
        if (argc != 2)
        {
            goto err;
        }

        action = BT_AUDIO_ACTION_BREDR_INQUIRY_START;
    }
    else if (!strcmp(subcmd, "name_set"))
    {
        if (argc < 3)
        {
            goto err;
        }

        action = BT_AUDIO_ACTION_BREDR_NAME_SET;
    }
    else if (!strcmp(subcmd, "device_mode_set"))
    {
        if (argc != 3)
        {
            goto err;
        }

        if (!strcmp(argv[2], "idle"))
        {
            value = 0;
        }
        else if (!strcmp(argv[2], "discoverable"))
        {
            value = 1;
        }
        else if (!strcmp(argv[2], "connectable"))
        {
            value = 2;
        }
        else if (!strcmp(argv[2], "discoverable_connectable"))
        {
            value = 3;
        }
        else
        {
            goto err;
        }

        action = BT_AUDIO_ACTION_BREDR_DEVICE_MODE_SET;
    }
    else
    {
        goto err;
    }

    param_buf = malloc(BT_AUDIO_CONSOLE_PARAM_BUF_SIZE);
    if (param_buf == NULL)
    {
        shell_error(shell, "Failed to allocate command buffer.");
        return -ENOMEM;
    }

    uint8_t *p = param_buf;

    LE_UINT16_TO_STREAM(p, GAP_BREDR_ID);
    LE_UINT8_TO_STREAM(p, action);

    if ((action == BT_AUDIO_ACTION_BREDR_LOCAL_ADDR_SET) ||
        (action == BT_AUDIO_ACTION_BREDR_REMOTE_ADDR_SET))
    {
        ARRAY_TO_STREAM(p, addr, 6);
    }
    else if (action == BT_AUDIO_ACTION_BREDR_NAME_SET)
    {
        uint8_t *name_len_pos = p++;
        size_t name_len = 0;

        for (size_t i = 2; (i < argc) && (name_len < BT_AUDIO_CONSOLE_NAME_MAX_LEN); i++)
        {
            if ((i > 2) && (name_len < BT_AUDIO_CONSOLE_NAME_MAX_LEN))
            {
                p[name_len++] = ' ';
            }

            size_t part_len = strlen(argv[i]);
            size_t remaining = BT_AUDIO_CONSOLE_NAME_MAX_LEN - name_len;

            if (part_len > remaining)
            {
                part_len = remaining;
            }

            memcpy(p + name_len, argv[i], part_len);
            name_len += part_len;
        }

        *name_len_pos = (uint8_t)name_len;
    }
    else if (action == BT_AUDIO_ACTION_BREDR_DEVICE_MODE_SET)
    {
        LE_UINT8_TO_STREAM(p, value);
    }

    int ret = app_bt_audio_send_param(shell, param_buf);
    if (ret != 0)
    {
        return ret;
    }

    shell_print(shell, "BREDR %s from bt audio.", subcmd);
    return 0;

err:
    shell_error(shell,
                "Usage: bredr <addr_set local|remote addr[6] | inquiry | name_set name | "
                "device_mode_set mode>");
    return -EINVAL;
}

#if (A2DP_DEMO_SUPPORT == 1)
static int console_a2dp(const struct shell *shell, size_t argc, char **argv)
{
    char       *subcmd;
    uint8_t     action;
    void       *param_buf;

    if (argc != 2)
    {
        goto err;
    }

    subcmd = argv[1];

    if (!strcmp(subcmd, "connect"))
    {
        action = BT_AUDIO_ACTION_A2DP_CONNECT;
    }
    else if (!strcmp(subcmd, "disconnect"))
    {
        action = BT_AUDIO_ACTION_A2DP_DISCONNECT;
    }
    else if (!strcmp(subcmd, "start"))
    {
        action = BT_AUDIO_ACTION_A2DP_START;
    }
    else if (!strcmp(subcmd, "suspend"))
    {
        action = BT_AUDIO_ACTION_A2DP_SUSPEND;
    }
    else if (!strcmp(subcmd, "vol+"))
    {
        action = BT_AUDIO_ACTION_A2DP_VOLUME_UP;
    }
    else if (!strcmp(subcmd, "vol-"))
    {
        action = BT_AUDIO_ACTION_A2DP_VOLUME_DOWN;
    }
    else
    {
        goto err;
    }

    param_buf = malloc(BT_AUDIO_CONSOLE_PARAM_BUF_SIZE);
    if (param_buf == NULL)
    {
        shell_error(shell, "Failed to allocate command buffer.");
        return -ENOMEM;
    }

    uint8_t *p = param_buf;

    LE_UINT16_TO_STREAM(p, A2DP_ID);
    LE_UINT8_TO_STREAM(p, action);

    int ret = app_bt_audio_send_param(shell, param_buf);
    if (ret != 0)
    {
        return ret;
    }

    shell_print(shell, "A2DP %s from bt audio.", subcmd);
    return 0;

err:
    shell_error(shell, "Usage: a2dp <connect|disconnect|start|suspend|vol+|vol->");
    return -EINVAL;
}

static int console_avrcp(const struct shell *shell, size_t argc, char **argv)
{
    char       *subcmd;
    uint8_t     action;
    uint8_t     attr_id = 0;
    void       *param_buf;

    if (argc < 2)
    {
        goto err;
    }

    subcmd = argv[1];

    if (!strcmp(subcmd, "cover_art_connect"))
    {
        if (argc != 2)
        {
            goto err;
        }

        action = BT_AUDIO_ACTION_AVRCP_COVER_ART_CONNECT;
    }
    else if (!strcmp(subcmd, "cover_art_disconnect"))
    {
        if (argc != 2)
        {
            goto err;
        }

        action = BT_AUDIO_ACTION_AVRCP_COVER_ART_DISCONNECT;
    }
    else if (!strcmp(subcmd, "cover_art_get"))
    {
        if (argc != 2)
        {
            goto err;
        }

        action = BT_AUDIO_ACTION_AVRCP_COVER_ART_GET;
    }
    else if (!strcmp(subcmd, "attr_get"))
    {
        if (argc != 3)
        {
            goto err;
        }

        attr_id = (uint8_t)strtol(argv[2], NULL, 0);
        action = BT_AUDIO_ACTION_AVRCP_ELEM_ATTR_GET;
    }
    else
    {
        goto err;
    }

    param_buf = malloc(BT_AUDIO_CONSOLE_PARAM_BUF_SIZE);
    if (param_buf == NULL)
    {
        shell_error(shell, "Failed to allocate command buffer.");
        return -ENOMEM;
    }

    uint8_t *p = param_buf;

    LE_UINT16_TO_STREAM(p, AVRCP_ID);
    LE_UINT8_TO_STREAM(p, action);
    if (action == BT_AUDIO_ACTION_AVRCP_ELEM_ATTR_GET)
    {
        LE_UINT8_TO_STREAM(p, attr_id);
    }

    int ret = app_bt_audio_send_param(shell, param_buf);
    if (ret != 0)
    {
        return ret;
    }

    shell_print(shell, "AVRCP %s from bt audio.", subcmd);
    return 0;

err:
    shell_error(shell,
                "Usage: avrcp <cover_art_connect|cover_art_disconnect|cover_art_get|attr_get id>");
    return -EINVAL;
}
#endif

#if (HFP_DEMO_SUPPORT == 1)
static int console_hfp(const struct shell *shell, size_t argc, char **argv)
{
    char       *subcmd;
    uint8_t     action;
    void       *param_buf;

    if (argc != 2)
    {
        goto err;
    }

    subcmd = argv[1];

    if (!strcmp(subcmd, "connect"))
    {
        action = BT_AUDIO_ACTION_HFP_CONNECT;
    }
    else if (!strcmp(subcmd, "disconnect"))
    {
        action = BT_AUDIO_ACTION_HFP_DISCONNECT;
    }
    else if (!strcmp(subcmd, "sco_connect"))
    {
        action = BT_AUDIO_ACTION_HFP_SCO_CONNECT;
    }
    else if (!strcmp(subcmd, "call_incoming"))
    {
        action = BT_AUDIO_ACTION_HFP_CALL_INCOMING;
    }
    else if (!strcmp(subcmd, "call_answer"))
    {
        action = BT_AUDIO_ACTION_HFP_CALL_ANSWER;
    }
    else if (!strcmp(subcmd, "call_terminate"))
    {
        action = BT_AUDIO_ACTION_HFP_CALL_TERMINATE;
    }
    else if (!strcmp(subcmd, "sco_disconnect"))
    {
        action = BT_AUDIO_ACTION_HFP_SCO_DISCONNECT;
    }
    else if (!strcmp(subcmd, "vendor_at_cmd"))
    {
        action = BT_AUDIO_ACTION_HFP_VENDOR_AT_CMD;
    }
    else
    {
        goto err;
    }

    param_buf = malloc(BT_AUDIO_CONSOLE_PARAM_BUF_SIZE);
    if (param_buf == NULL)
    {
        shell_error(shell, "Failed to allocate command buffer.");
        return -ENOMEM;
    }

    uint8_t *p = param_buf;

    LE_UINT16_TO_STREAM(p, HFP_ID);
    LE_UINT8_TO_STREAM(p, action);

    int ret = app_bt_audio_send_param(shell, param_buf);
    if (ret != 0)
    {
        return ret;
    }

    shell_print(shell, "HFP %s from bt audio.", subcmd);
    return 0;

err:
    shell_error(shell,
                "Usage: hfp <connect|disconnect|sco_connect|sco_disconnect|call_incoming|"
                "call_answer|call_terminate|vendor_at_cmd>");
    return -EINVAL;
}
#endif

SHELL_CMD_REGISTER(bredr, NULL, "Configure Bluetooth BR/EDR parameters", console_bredr);

#if (A2DP_DEMO_SUPPORT == 1)
SHELL_CMD_REGISTER(a2dp, NULL, "Control the A2DP demo", console_a2dp);
SHELL_CMD_REGISTER(avrcp, NULL, "Control the AVRCP demo", console_avrcp);
#endif

#if (HFP_DEMO_SUPPORT == 1)
SHELL_CMD_REGISTER(hfp, NULL, "Control the HFP demo", console_hfp);
#endif
