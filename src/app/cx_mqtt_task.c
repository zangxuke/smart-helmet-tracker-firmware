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

/*#include "ql_api_osi.h"
#include "ql_api_nw.h"
#include "ql_api_dev.h"
#include "ql_api_datacall.h"
#include "quec_pin_index.h"


#include "ql_api_ntrip_rtk.h"
#include "ql_uart.h"
#include "ql_gpio.h"

#include "sockets.h"
#include "lwip/ip_addr.h"
#include "lwip/ip6_addr.h"

#include "lwip/netdb.h"
#include "lwip/netif.h"
#include "lwip/inet.h"
#include "lwip/tcp.h"*/
#include "qosa_sys.h"
#include "qosa_sim.h"
#include "qosa_dev1.h"

#include "cx_system.h"
#include "cx_uart.h"
#include "cx_datacall.h"
#include "cx_mqtt_task.h"
#include "cx_quence_msg.h"
/* cx_g_silent_flag / cx_lte_window_active(): 静默态只在联网窗口内建链,
   且静默态的射频开关权归窗口, MQTT 层不得私自下发 cfun */
#include "cx_main.h"

#include "user_mqtt.h"

#define CX_MQTT_TASK_PRIO           12
#define CX_MQTT_TASK_STACK_SIZE     6*1024  // Optimized from 10KB to 6KB
#define CX_MQTT_TASK_EVENT_CNT      8

qosa_task_t cx_mqtt_task_handle = QOSA_NULL;
qosa_msgq_t cx_mqtt_queue = QOSA_NULL;
qosa_sem_t  cx_mqtt_sem = QOSA_NULL;

/* 射频复位(CFun0->CFun1)专用信号量与回调, 不与 MQTT 连接信号量 cx_mqtt_sem 混用 */
static qosa_sem_t cx_mqtt_rf_sem = QOSA_NULL;
static void cx_mqtt_rf_cfun_cb(void *ctx, void *argv)
{
    qosa_dev_general_cnf_t *cnf = (qosa_dev_general_cnf_t *)argv;

    mprintf("[MQTT] rf cfun cnf err:%d\r\n", cnf ? (int)cnf->err_code : -1);
    qosa_sem_release(cx_mqtt_rf_sem);
}


static void cx_mqtt_process_pthread(void *arg)
{
    cx_event_t event_msg = {0};
    cx_uart_log("cx_mqtt_process_pthread");

    while(1)
    {
        mprintf("mqtt_process wait message\r\n");
        {
            qosa_uint32_t mqtt_msg_queue_count;
            qosa_msgq_get_cnt(cx_mqtt_queue,&mqtt_msg_queue_count);
            mprintf("mqtt_msg_queue_count:%d\n", mqtt_msg_queue_count);
        }

        // ret = qosa_msgq_wait(cx_mqtt_queue, (qosa_uint8_t *)&event_msg, sizeof(cx_event_t), QOSA_WAIT_FOREVER);
        qosa_msgq_wait(cx_mqtt_queue, (qosa_uint8_t *)&event_msg, sizeof(cx_event_t), QOSA_WAIT_FOREVER);
     

        // 打印消息队列中的事件数量：
        qosa_uint32_t mqtt_msg_queue_count; 
        qosa_msgq_get_cnt(cx_mqtt_queue,&mqtt_msg_queue_count);
        mprintf("mqtt_msg_queue_count:%d\n", mqtt_msg_queue_count);

        switch(event_msg.id) {
        case MSG_IOT_TASK_START_MQTT:
            /* 断链重连定时器会周期性投递该消息: 未连接成功则从 GPRS_INIT 重新建链,
               已连接则忽略, 避免重复建链 */

            /* ★ 静默态且联网窗口没开: 这次建链请求必须丢弃。
               射频此刻是 cfun0 关着的, 建链必然走到 qosa_datacall_wait_attached()
               空等 120s 并驱动 modem 反复搜网 —— 这就是静默态 0~50mA 密集区的来源。
               判据用 cx_lte_window_active() 而不是 cx_lte_rf_is_on():
               前者是本模块自维护的窗口计数, 不会被 cfun 下发结果"骗";
               窗口开着(静默周期上报/充电上报)时本判断不成立, 建链照常执行。 */
            if ((cx_g_silent_flag != 0) && !cx_lte_window_active()) {
                mprintf("[MQTT] silent & window closed, drop start req\r\n");
                break;
            }

            /* 插拔卡/断网重连后 CSQ=99(无信号)或 SIM 未插入时, 先复位射频使模组重新注网。
               对齐旧平台 check_net_status 的 CFun0 -> 延时 -> CFun1 -> 延时 流程。
               ★ 静默态一律跳过本自检: 静默时射频由 cx_lte_window_open/close 统一管理,
               而"刚才 cfun1 还没注网"时 csq 必然是 99, 这里会把刚打开的射频再 cfun0、
               空等 6s 再 cfun1 再等 4s —— 白耗 10s 且推迟注网。
               更关键的是: 本自检用 qosa_dev_set_cfun 直接下发, 不经过 cx_lte_radio_on(),
               软件标志 s_lte_rf_off 仍为 1, 于是 cx_lte_rf_tick() 判定"已关"直接 return,
               射频从此没有任何路径被关回去 —— 就是"第一个静默周期正常关掉、之后每周期
               都出现密集区"的根因。静默态的射频只能由窗口控制, MQTT 层不得插手。 */
            if (cx_g_silent_flag == 0)
            {
                int csq;
                qosa_sim_status_e sim_st = QOSA_SIM_STATUS_UNKNOWN;

                GetModuleData();                    /* 刷新 module_data.csq, 无服务时为 99 */
                csq = (int)module_data.csq;
                qosa_sim_read_status(CX_SIM_IDX, &sim_st);
                mprintf("[MQTT] rf check sim:%d csq:%d\r\n", (int)sim_st, csq);

                if((sim_st == QOSA_SIM_STATUS_NOT_INSERTED) || (csq == 99))
                {
                    mprintf("[MQTT] rf reset: cfun0\r\n");
                    qosa_dev_set_cfun(CX_SIM_IDX, QOSA_DEV_FUNC_0, cx_mqtt_rf_cfun_cb, QOSA_NULL);
                    qosa_sem_wait(cx_mqtt_rf_sem, 10000);   /* 等待 CFun0 完成, 超时 10s */
                    qosa_task_sleep_sec(6);

                    mprintf("[MQTT] rf reset: cfun1\r\n");
                    qosa_dev_set_cfun(CX_SIM_IDX, QOSA_DEV_FUNC_1, cx_mqtt_rf_cfun_cb, QOSA_NULL);
                    qosa_sem_wait(cx_mqtt_rf_sem, 10000);   /* 等待 CFun1 完成, 超时 10s */
                    qosa_task_sleep_sec(4);
                }
            }

            if(user_mqtt_clint_sta != USER_MQTT_CLINT_OK) {
                user_mqtt_clint_sta = USER_MQTT_GPRS_INIT;
                Mqtt_InitConnect_Start();
            }else {
                mprintf("MQTT already connected, skip\r\n");
            }
            break;
        case MSG_IOT_TASK_START_BT_SCAN:
            // 
            break;
        default:
            break;
        }
        qosa_task_sleep_ms(1);
    }

    qosa_task_delete(cx_mqtt_task_handle);
}

int cx_mqtt_task_init(void)
{
    int err = QOSA_OK;

    err = qosa_sem_create(&cx_mqtt_sem, 0);
    if (err != QOSA_OK)
    {
        mprintf("qosa_sem_create failed!!!!");
        return err;
    }

    err = qosa_sem_create(&cx_mqtt_rf_sem, 0);
    if (err != QOSA_OK)
    {
        mprintf("qosa_sem_create rf failed!!!!");
        return err;
    }

    err = qosa_msgq_create(&cx_mqtt_queue, sizeof(cx_event_t), 10);  // Optimized from 20 to 10
    if (err != QOSA_OK) 
    {
        mprintf("qosa_msgq_create failed!!!!");
        return err;
    }

    err = qosa_task_create(&cx_mqtt_task_handle, 
                        CX_MQTT_TASK_STACK_SIZE,
                        CX_MQTT_TASK_PRIO, 
                        "cx_mqtt_pthread", 
                        cx_mqtt_process_pthread, 
                        QOSA_NULL);

    if(err != QOSA_OK)
    {
        cx_uart_log("cx_mqtt_pthread");
        return err;
    }
    
    return err;
}

