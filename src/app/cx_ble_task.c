/*
 * 目前已经在qos_applications/apps/cx_tracker_app/CMakeLists.txt中移除了这个文件：
 * ```
 * list(REMOVE_ITEM CORE_SRC ${CMAKE_CURRENT_SOURCE_DIR}/core/cx_ble_task.c)
 * ```
 * 也就是说这个文件不会被编译进最终的固件中。以下是这个文件的内容，仅供参考。
 */

#include "ql_type.h"
#include "cx_ble_task.h"
#include "cx_system.h"
#include "cx_uart.h"
#include "cx_quence_msg.h"
#include "cx_main.h"

#ifndef DEBUG_ENABLE
    #define DEBUG_ENABLE 1
#endif

#if DEBUG_ENABLE > 0
    #define APP_DEBUG(fmt, ...) mprintf("[BLE_TASK][%s, %d] "fmt"\r\n", __FUNCTION__, __LINE__, ##__VA_ARGS__)
#else
    #define APP_DEBUG(FORMAT,...) 
#endif

qosa_task_t ble_task;
qosa_msgq_t ble_queue;

/**
 * @brief BLE任务处理函数
 * 
 * 该函数负责处理BLE相关的消息事件，包括蓝牙扫描、数据发送等功能。
 * 根据系统配置决定是进入BLE播放模式还是等待消息队列事件。
 * 
 * @param arg 任务参数指针（未使用）
 * @return 无返回值
 */
void cx_ble_process_pthread(void *arg) {
    cx_event_t msg;
    int ret;
    int cnt = 0;
    
    QOSA_UNUSED(arg);
    
    while (true) {
        if (systemset.ble_play == 1) {
            cx_ble_sleep_set(1);
            bt_uart_rx_callback(); // 启动BLE播放模式
            qosa_task_sleep_ms(1000);
        } else {
            ret = qosa_msgq_wait(ble_queue, (qosa_uint8_t *)&msg, sizeof(cx_event_t), QOSA_WAIT_FOREVER);
            if (ret != QOSA_OK) {
                continue;
            }
            
            APP_DEBUG("message:0x%x, param1:%d", msg.id, msg.param1);
            
            switch (msg.id) {
                case MSG_IOT_TASK_START_BT_SCAN:
                    btdata_timer_stop();
                    APP_DEBUG("MSG_IOT_TASK_START_BT_SCAN start");
                    btdata_timer_start(get_timer_value(systemset.ti));

                    //SendMsg2MqttForBTData();

                    // 启动BLE扫描
                    while (cnt++ < 2) {
                        if(bt_msg_number > 0)
                        {
                            break;
                        }
                        qosa_task_sleep_sec(1);
                        APP_DEBUG("MSG_IOT_TASK_START_BT_SCAN %d", cnt);

                    }
                    break;
                    
                default:
                    APP_DEBUG("default message");
                    break;
            }
        }
    }
}

/**
 * @brief 初始化BLE任务
 * 
 * 该函数创建BLE消息队列和任务，启动BLE事件处理循环。
 * 消息队列用于接收来自其他任务的BLE相关事件。
 * 
 * @return 成功返回0，失败返回错误码
 */
int cx_ble_task_init(void) {
    int err = QOSA_OK;
    
    // 创建消息队列
    err = qosa_msgq_create(&ble_queue, sizeof(cx_event_t), 64);
    if (err != QOSA_OK) {
        APP_DEBUG("qosa_msgq_create failed");
        return err;
    }
    
    // 创建BLE任务
    err = qosa_task_create(&ble_task, 5 * 1024, 100, "user_ble_task", cx_ble_process_pthread, NULL);
    if (err != QOSA_OK) {
        APP_DEBUG("user_ble_task create failed");
        qosa_msgq_delete(ble_queue);
        ble_queue = QOSA_NULL;
        return err;
    }
    
    APP_DEBUG("user_ble_task created successfully");
    return QOSA_OK;
}
