/*================================================================
  Copyright (c) 2020 Quectel Wireless Solution, Co., Ltd.  All Rights Reserved.
  Quectel Wireless Solution Proprietary and Confidential.
=================================================================*/
/*=================================================================

                        EDIT HISTORY FOR MODULE

This section contains comments describing changes made to the module.
Notice that changes are listed in reverse chronological order.

WHEN              WHO         WHAT, WHERE, WHY
------------     -------     -------------------------------------------------------------------------------

=================================================================*/


#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "qosa_sys.h"
#include "cx_system.h"
#include "cx_uart.h"
#include "cx_gpio.h"
#include "cx_quence_msg.h"
#include "cx_led_task.h"
#include "cx_datacall.h"
#include "user_mqtt.h"
#include "cx_main.h"        /* cx_g_silent_flag: 静默态禁止点灯 */

/*===========================================================================
 * Definition
  ===========================================================================*/

#define CX_LED_TASK_PRIO                100
#define CX_LED_TASK_STACK_SIZE          3*1024
#define CX_LED_TASK_EVENT_CNT           15

/* LED blink interval: 200ms per tick */
#define LED_BAT_DISPLAY_DURATION_S      30      /* Battery display duration (seconds) */
#define LED_SEND_DATA_BLINK_TICKS       2       /* Data send LED blink count (2 * 200ms = 400ms) */
/* 闪灯循环总节拍上限(200ms/拍): 任何标志异常都不得无限闪灯, 最长闪 60s.
   原先 while(led_run_flag) 内 CX_LED_SEARCH_NET_FLAG / CX_LED_LOWPOWER_FLAG
   两个分支从不自清标志, 一旦置位就永不退出, 红灯(GPIO 直驱, 无 PWM)按 200ms
   节拍无限闪 -> 静默态持续 0~50mA 周期耗电 */
#define CX_LED_MAX_BLINK_TICKS          (60u * 5u)

/*===========================================================================
 * Variables
  ===========================================================================*/

static qosa_task_t cx_led_task_handle = QOSA_NULL;
qosa_msgq_t cx_led_queue = QOSA_NULL;

static int led_run_flag = 0;

/*===========================================================================
 * Functions
  ===========================================================================*/

/**
 * @brief Set or clear a LED status flag
 * @param status  Flag bitmask (CX_LED_SEARCH_NET_FLAG etc.)
 * @param flag    1 = set, 0 = clear
 */
void cx_set_led_status(int status, int flag)
{
    if(flag == 0)
    {
        led_run_flag &= (~status);
    }else
    {
        led_run_flag |= status;
    }
}

/**
 * @brief Turn off both LED channels
 */
static void cx_led_all_off(void)
{
    cx_work_led_set(0, 0);
}

/**
 * @brief LED task processing function
 *
 * Handles LED status indication based on led_run_flag bitmask:
 * - CX_LED_BAT_PLAY_FLAG: Show battery level with color for 30s
 *   - Red:    < 20%
 *   - Yellow: 20% ~ 60%  (alternating red+green)
 *   - Green:  60% ~ 80%
 *   - Off:    >= 80%     (all off, full charge)
 * - CX_LED_SEARCH_NET_FLAG: Green blink while searching network
 * - CX_LED_SEND_DATA_NET_FLAG: Green short blink when sending data
 *
 * @param arg: Task argument pointer (unused)
 */
void cx_led_key_task_func(void *arg)
{
    cx_event_t event_msg = {0};

    while (1)
    {
        qosa_msgq_wait(cx_led_queue, (qosa_uint8_t *)&event_msg, sizeof(cx_event_t), QOSA_WAIT_FOREVER);

        mprintf("cx_led_key_task_func.message:%x,.param1:%x\n", event_msg.id, event_msg.param1);
        switch (event_msg.id) {
        case MSG_IOT_TASK_LED_FLAG:
            {
                unsigned led_run_cnt = 0;
                unsigned led_bat_cnt = 0;
                unsigned led_send_data_cnt = 0;

                /* 静默态一律不点灯: 静默期间点灯就是纯耗电, 且不刷新电量(GetModuleData
                   会唤醒 modem 做小区测量). 直接清标志 + 全灭后返回 */
                if(cx_g_silent_flag)
                {
                    led_run_flag = 0;
                    cx_led_all_off();
                    break;
                }

                /* 刷新电量读数, 确保 LED 分档使用最新 ADC 值 */
                if(led_run_flag & CX_LED_BAT_PLAY_FLAG)
                {
                    GetModuleData();
                }

                /* Drain any duplicate messages */
                while(led_run_flag)
                {
                    /* 闪灯途中进入静默: 立即停闪并退出, 不能等标志自然清除 */
                    if(cx_g_silent_flag)
                    {
                        led_run_flag = 0;
                        cx_led_all_off();
                        break;
                    }
                    /* 兜底: 标志异常时不得无限闪灯 */
                    if(led_run_cnt >= CX_LED_MAX_BLINK_TICKS)
                    {
                        led_run_flag = 0;
                        cx_led_all_off();
                        break;
                    }
                    qosa_msgq_wait(cx_led_queue, (qosa_uint8_t *)&event_msg, sizeof(cx_event_t), QOSA_NO_WAIT);
                    qosa_task_sleep_ms(200);
                    led_run_cnt++;

                    /* ---- Battery level display ---- */
                    if(led_run_flag & CX_LED_BAT_PLAY_FLAG)
                    {
                        if(led_bat_cnt++ >= (LED_BAT_DISPLAY_DURATION_S * 5))
                        {
                            /* 30s elapsed (5 ticks/s * 30s = 150), stop display */
                            led_run_flag &= (~CX_LED_BAT_PLAY_FLAG);
                            cx_led_all_off();
                            continue;
                        }
                        /*
                         * Battery level color:
                         *   Red:    < 20%
                         *   Yellow: 20% ~ 60%  (red + green alternating)
                         *   Green:  60% ~ 80%
                         *   Off:    >= 80%
                         */
                        int bat_pct = module_data.mvol;
                        //mprintf("[LED_BAT] pct=%d tick=%d\r\n", bat_pct, led_bat_cnt);
                        if(bat_pct < 20)
                        {
                            /* Red 400ms*/
                             cx_work_led_set(0, 1);
                        }
                        else if(bat_pct < 60)
                        {
                            /* Yellow(red + green): alternate red+green every 200ms */
                            cx_work_led_set(1, 1);
                        }
                        else if(bat_pct < 80)
                        {
                            /* Green */
                            cx_work_led_set(1, 0);
                        }
                        else
                        {
                            /* >= 80%: all off */
                            cx_led_all_off();
                            led_run_flag &= (~CX_LED_BAT_PLAY_FLAG);
                        }
                        /*优先级最高*/
                        continue;
                    }

                    /* ---- Network searching: green blink ---- */
                    if(led_run_flag & CX_LED_SEARCH_NET_FLAG)
                    {
                        if(led_run_cnt & 0x1)
                        {
                            cx_work_led_set(1, 0);  /* Green ON */
                        }
                        else
                        {
                            cx_work_led_set(0, 0);  /* Green OFF */
                        }
                    }

                    /* ---- Data sending: short green blink ---- */
                    if(led_run_flag & CX_LED_SEND_DATA_NET_FLAG)
                    {
                        if(led_send_data_cnt++ < LED_SEND_DATA_BLINK_TICKS)
                        {
                            cx_work_led_set(1, 0);  /* Green ON briefly */
                        }
                        else
                        {
                            led_run_flag &= (~CX_LED_SEND_DATA_NET_FLAG);
                            cx_work_led_set(0, 0);  /* Off after blink */
                        }
                    }

                    /* ---- Data sending: short red blink ---- */
                    if(led_run_flag & CX_LED_LOWPOWER_FLAG)
                    {
                        if(led_run_cnt & 0x1)
                        {
                            cx_work_led_set(0, 1);  /* RED ON */
                        }
                        else
                        {
                            cx_work_led_set(0, 0);  /* Green OFF */
                        }
                    }
                }

                /* All flags cleared, turn off LED */
                cx_led_all_off();
            }
            break;

        default:
            mprintf("cx_led_key_task_func default\r\n");
            break;
        }
    }
}


/*!
 * @brief Initialize LED task
 *
 * This function creates the LED message queue and task,
 * and starts processing LED status events.
 */
void cx_led_task_init(void)
{
    int ret;

    ret = qosa_msgq_create(&cx_led_queue, sizeof(cx_event_t), CX_LED_TASK_EVENT_CNT);
    if (ret != QOSA_OK)
    {
        cx_uart_log("cx_led_queue create fail\r\n");
        return;
    }

    ret = qosa_task_create(&cx_led_task_handle,
                      CX_LED_TASK_STACK_SIZE,
                      CX_LED_TASK_PRIO,
                      "cx_led_task",
                      cx_led_key_task_func,
                      QOSA_NULL);

    if (ret != QOSA_OK)
    {
        mprintf("cx_led_task create fail\r\n");
    }
    mprintf("cx_led_task_init done\r\n");
}
