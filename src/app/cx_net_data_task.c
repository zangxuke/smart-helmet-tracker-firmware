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
#include "qosa_power.h"
#include "qosa_log.h"

#include "qosa_sys.h"

#include "cx_system.h"
#include "cx_uart.h"
#include "cx_main.h"        /* gnssdata_timer_start/stop 的声明在这里, 漏了会触发隐式声明(-Werror) */
#include "cx_net_data_task.h"
#include "cx_quence_msg.h"
#include "cx_led_task.h"
#include "cx_auto_config.h"
#include "cx_gps.h"
#include "user_mqtt.h"

#define CX_NET_DATA_TASK_PRIO           12
#define CX_NET_DATA_TASK_STACK_SIZE     8*1024  // Optimized from 20KB to 8KB
#define CX_NET_DATA_TASK_EVENT_CNT      8

qosa_task_t cx_net_data_task_handle = QOSA_NULL;
qosa_msgq_t cx_net_data_queue = QOSA_NULL;


static void cx_net_data_process_pthread(void *arg)
{
    cx_event_t event_msg = {0};
    cx_uart_log("cx_net_data_process_pthread");
    qosa_int32_t index1,index2;

    while(1) {
        qosa_msgq_wait(cx_net_data_queue, (qosa_uint8_t *)&event_msg, sizeof(cx_event_t), QOSA_WAIT_FOREVER);

        SendMsg2mainForLedSet(CX_LED_SEND_DATA_NET_FLAG,1);
        switch(event_msg.id) {
            case MSG_IOT_TASK_REDATA_MQTT: {
                cx_uart_log("MSG_IOT_TASK_REDATA_MQTT start\n");
                index1 = event_msg.param1;
                index2 = event_msg.param2;
                MqttPubUserReSensorData(index1, index2);
                break;
            }
            case MSG_IOT_TASK_REGISTER_MQTT:
                cx_uart_log("MSG_IOT_TASK_REGISTER_MQTT start\n");
                MqttPubUserRegisterData();
                break;
            case MSG_IOT_TASK_SENDDATA_MQTT:
                mprintf("MSG_IOT_TASK_SENDDATA_MQTT start, ble_power:%d\r\n", systemset.ble_power);
                /* 一次上报完成后再挂下一个周期(充电时 charger_bat_i 更短则用它) */
                cx_main_timer_restart();
                if(systemset.ble_power) {
                    mprintf("ble_power is on\r\n");
                    static unsigned int ble_cnt = 0;
                    int ble_i_step = systemset.ti / systemset.Interval;
                    ble_i_step = ble_i_step < 1 ? 1 : ble_i_step;
                    cx_ble_sleep_set(1);
                    bt_uart_rx_callback();
                    if((ble_cnt++ % ble_i_step) == 0) {
                        if(systemset.ble_play == 1) {
                            MqttPubUserBTMacData();
                        }else {
                            MqttPubUserBTData();
                        }
                    }
                    cx_ble_sleep_set(0);
                }

                MqttPubUserSensorData();
                /* 静默态的收窗动作由 MqttPubUserSensorData() 在"发布成功"后触发
                   (cx_lte_report_done(): 剩余窗口压到 5s 后准点 cfun0),
                   不能放在这里: 未连上时该函数会直接返回, 此处收窗会把本轮上报丢掉 */
                break;
            case MSG_IOT_TASK_SENDALARM_MQTT:
                cx_uart_log("MSG_IOT_TASK_SENDALARM_MQTT start\n");
                MqttPubUserAlarmData(event_msg.param1);
                qosa_task_sleep_sec(1);
                break;
            default:
            break;
        }
        qosa_task_sleep_ms(1);
    }

    qosa_task_delete(cx_net_data_task_handle);
}

int cx_net_data_task_init(void) {
    int err = QOSA_OK;
    
    err = qosa_msgq_create(&cx_net_data_queue, sizeof(cx_event_t), 10);  // Optimized from 20 to 10
    if (err != QOSA_OK) 
    {
        mprintf("qosa_msgq_create failed!!!!");
        return err;
    }
    
    err = qosa_task_create(&cx_net_data_task_handle, 
                        CX_NET_DATA_TASK_STACK_SIZE,
                        CX_NET_DATA_TASK_PRIO, 
                        "cx_net_data_pthread", 
                        cx_net_data_process_pthread, 
                        QOSA_NULL);

    if(err != QOSA_OK)
    {
        cx_uart_log("cx_net_data_pthread");
        return err;
    }
    
    return err;
}

