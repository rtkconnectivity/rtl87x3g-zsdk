/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
 */

#include "lvgl.h"

#if defined(__ZEPHYR__) && (CONFIG_THREAD_RUNTIME_STATS)
#include <zephyr/kernel.h>

static bool rtk_sysmon_idle_first = true;
static k_thread_runtime_stats_t rtk_sysmon_idle_prev;
#endif

uint32_t rtk_lvgl_get_idle_percent(void)
{
#if defined(__ZEPHYR__) && (CONFIG_THREAD_RUNTIME_STATS)
    k_thread_runtime_stats_t now = {0};
    if (k_thread_runtime_stats_all_get(&now) == 0)
    {
        if (rtk_sysmon_idle_first)
        {
            rtk_sysmon_idle_first = false;
            rtk_sysmon_idle_prev = now;
            return lv_timer_get_idle();
        }
        uint64_t d_total = now.execution_cycles - rtk_sysmon_idle_prev.execution_cycles;
        uint64_t d_idle  = now.idle_cycles - rtk_sysmon_idle_prev.idle_cycles;
        rtk_sysmon_idle_prev = now;
        if (d_total)
        {
            return (uint32_t)((d_idle * 100) / d_total);
        }
    }
#endif
    return lv_timer_get_idle();
}
