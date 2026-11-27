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
#include "cx_fota_task.h"
#include "cx_quence_msg.h"
#include "cx_fota_ftp.h"
#include "cx_uwb_ota.h"

#define CX_FOTA_TASK_PRIO           12
#define CX_FOTA_TASK_STACK_SIZE     10*1024  // Optimized from 28KB to 10KB
#define CX_FOTA_TASK_EVENT_CNT      8  //

//ql_task_t cx_fota_task_handle;
//ql_queue_t cx_fota_queue=NULL;
qosa_task_t cx_fota_task_handle = QOSA_NULL;
qosa_msgq_t cx_fota_queue = QOSA_NULL;


static void cx_fota_process_pthread(void *arg) {
    cx_event_t event_msg = {0};
    cx_uart_log("cx_fota_process_pthread");

    while(1) {
        qosa_msgq_wait(cx_fota_queue, (qosa_uint8_t *)&event_msg, sizeof(cx_event_t), QOSA_WAIT_FOREVER);
        switch(event_msg.id) {
        case MSG_IOT_TASK_FTP_OTA: 
            cx_fota_ftp_app();
            break;
        case MSG_IOT_TASK_UWBOTA_MQTT:
            cx_ota_main();
            break;
        default:
            break;
        }
        qosa_task_sleep_ms(1);
    }

    qosa_task_delete(cx_fota_task_handle);
}

int cx_fota_task_init(void) {
    int err = QOSA_OK;
    qosa_task_sleep_ms(100);
    
    err = qosa_msgq_create(&cx_fota_queue, sizeof(cx_event_t), 8);  // Optimized from 20 to 8 (FOTA rarely used)
    if (err != QOSA_OK) {
        mprintf("qosa_msgq_create failed!!!!");
        return err;
    }
    
    err = qosa_task_create(&cx_fota_task_handle, 
                        CX_FOTA_TASK_STACK_SIZE,
                        CX_FOTA_TASK_PRIO, 
                        "cx_fota_pthread", 
                        cx_fota_process_pthread, 
                        QOSA_NULL);

    if(err != QOSA_OK) {
        cx_uart_log("cx_fota_task_init");
        return err;
    }
    
    mprintf("[FOTA] Task initialized successfully\n");  // 添加成功日志
    return err;
}

