#include "qosa_def.h"
#include "cx_system.h"
#include "cx_uart.h"
#include "cx_main.h"
#include "cx_quence_msg.h"
#include "cx_audio_task.h"

#ifndef DEBUG_ENABLE
    #define DEBUG_ENABLE 1
#endif

#if DEBUG_ENABLE > 0
    #define APP_DEBUG(fmt, ...) mprintf("[CX_AUDIO_TASK][%s, %d] "fmt"\r\n", __FUNCTION__, __LINE__, ##__VA_ARGS__)
#else
    #define APP_DEBUG(FORMAT,...) 
#endif

qosa_task_t   g_cx_audio_task = QOSA_NULL;
qosa_msgq_t   g_cx_audio_queue = QOSA_NULL;
static void cx_audio_process(void *arg) {
    cx_event_t msg;

    qosa_task_sleep_ms(1000);
    APP_DEBUG("CX Audio Task started.");

    while(true) {
        qosa_msgq_wait(g_cx_audio_queue, (qosa_uint8_t *)&msg, sizeof(cx_event_t), QOSA_WAIT_FOREVER);
        switch (msg.id) {
        case MSG_IOT_TASK_RECORD_AUDIO_DATA:
            APP_DEBUG("Start NAND recording");
            cx_audio_start_nand_record();
            break;
        case MSG_IOT_TASK_STOP_RECORD:
            APP_DEBUG("Stop NAND recording");
            cx_audio_stop_nand_record();
            break;
        }
        qosa_task_sleep_ms(1);
    }
}

int cx_audio_task_init(void) { 
    APP_DEBUG("CX Audio Task initialized.");

    int err = QOSA_OK;
    err = qosa_msgq_create(&g_cx_audio_queue, sizeof(cx_event_t), 8);  // Optimized from 20 to 8
    if (err != QOSA_OK) {
        APP_DEBUG("Failed to create audio message queue. Error code: 0x%x", err);
        return err;
    }

    if(g_cx_audio_task == QOSA_NULL) {
        err = qosa_task_create(
            &g_cx_audio_task, 
            CONFIG_CX_AUDIO_TASK_STACK_SIZE, 
            CX_AUDIO_TASK_PRIO, 
            "cx_audio_task", 
            cx_audio_process, 
            QOSA_NULL, 1
        );
        if (err != QOSA_OK) {
            APP_DEBUG("Failed to create audio task. Error code: 0x%x", err);
            return err;
        }
    }
    return QOSA_OK;
}