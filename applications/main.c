/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-05-13     RT-Thread    first version
 */

#include <rtthread.h>

#include "solar_monitor.h"

int main(void)
{
    solar_monitor_start();

    while (1)
    {
        solar_monitor_oled_update_once();
        rt_thread_mdelay(500);
    }

    return RT_EOK;
}
