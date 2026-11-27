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
#include <time.h>

#include "qosa_sys.h"
#include "qosa_rtc.h"
#include "qosa_lpm.h"

#include "cx_system.h"
#include "cx_uart.h"
#include "cx_gpio.h"
#include "cx_key_task.h"
#include "cx_quence_msg.h"
#include "cx_led_task.h"
#include "cx_audio.h"
#include "cx_nand_audio.h"
#include "user_mqtt.h"
#include "cx_auto_config.h"

/*===========================================================================
 * Definition
  ===========================================================================*/

#define CX_KEY_TASK_PRIO                100
#define CX_KEY_TASK_STACK_SIZE          3*1024
#define CX_KEY_TASK_EVENT_CNT           15

#define CX_REPLAY_KEY_TASK_PRIO         100
#define CX_REPLAY_KEY_TASK_STACK_SIZE   3*1024
#define CX_REPLAY_KEY_TASK_EVENT_CNT    15

#define CX_EVENT_KEY_TASK_PRIO          100
#define CX_EVENT_KEY_TASK_STACK_SIZE    3*1024
#define CX_EVENT_KEY_TASK_EVENT_CNT     15


#define CX_AUD_KEY_TASK_PRIO            100
#define CX_AUD_KEY_TASK_STACK_SIZE      3*1024
#define CX_AUD_KEY_TASK_EVENT_CNT       15


#define KEY_REPLAY_REFACTORY_TIME          15    /* SOS key long press time for factory reset (seconds) */
#define KEY_REPLAY_RESET_TIME              3     /* SOS key press time for reset alarm (seconds) */
#define KEY_REPLAY_Q_TIME                  1     /* SOS key debounce time (seconds) */

#define KEY_SOS_TIMEOUT_TIME              3     /* SOS key press time for reset alarm (seconds) */

/*===========================================================================
 * Variate
 ===========================================================================*/

static qosa_task_t cx_key_task_handle = QOSA_NULL;
static qosa_task_t cx_replay_key_task_handle = QOSA_NULL;
static qosa_task_t cx_event_key_task_handle = QOSA_NULL;
static qosa_task_t cx_audio_key_task_handle = QOSA_NULL;
qosa_msgq_t cx_key_queue = QOSA_NULL;
qosa_msgq_t cx_replay_key_queue = QOSA_NULL;
qosa_msgq_t cx_event_key_queue = QOSA_NULL;
qosa_msgq_t cx_audio_key_queue = QOSA_NULL;

/* forward declarations */
void cx_replay_key_task_func(void *arg);
void cx_key_event_check_task_func(void *arg);
unsigned key_sos_down_up_cnt = 0;

// 定义在文件开头的全局变量，默认值为 1（开启）
qosa_uint8_t g_is_audio_on = 1;
unsigned int key_time[10];
unsigned int key_time_down[10];
int key_index = 0;


#define SOS_KEY_VALUE_1  1
#define SOS_KEY_VALUE_2  2

unsigned int key_flag_check_value = 0;
unsigned int replay_flag_key1_time_value = 0;
/*===========================================================================
 * Functions
  ===========================================================================*/
  
  #define KEY_DOUBLE_CLICK_INTERVAL   2   /* double click: interval <= 2s */
#define KEY_TRIPLE_CLICK_INTERVAL   2   /* triple click: interval <= 3s */

/* 按键去抖用的单调时钟(秒)。
   ★ 原来用的是 time(NULL)(墙上时间)。没注网 / 没同步 RTC 时它可能停在一个固定值,
   于是 `_time - _old_time > 3` 恒为假 —— 第一次按键能播, 之后怎么按都进不去播报
   分支; 而长按 SOS 走的是另一条不受去抖限制的分支, 所以现象就是"告警能上报、
   喇叭不响"。改用系统运行时间, 与网络时间无关, 休眠期间也在累加。 */
static unsigned int cx_key_now_sec(void)
{
    return (unsigned int)(qosa_get_running_time() / 1000);
}

int check_key_event()
{
    if(key_index <= 0)
        return 0;

    /* 3 presses within 3s -> triple click */
    if(key_index >= 3)
    {
        if((key_time[key_index-1] - key_time[key_index-3]) <= KEY_TRIPLE_CLICK_INTERVAL)
        {
            return 3;
        }
    }

    /* 2 presses within 2s -> double click */
    if(key_index >= 2)
    {
        if((key_time[key_index-1] - key_time[key_index-2]) <= KEY_DOUBLE_CLICK_INTERVAL)
        {
            return 2;
        }
    }
    return 1;
}

int key_in_event(unsigned int time, int key_down_time)
{
    int i;
    if(key_index < 10)
    {
        key_time[key_index] = time;
        key_time_down[key_index] = key_down_time;
        key_index++;
    }else
    {
        for(i = 0; i < 9; i++)
        {
            key_time[i] = key_time[i+1];
            key_time_down[i] = key_time_down[i+1];
        }
        key_time[9] = time;
        key_time_down[9] = key_down_time;
    }
    return 0;
}


/*!
 * @brief Key task processing function
 * 
 * This function handles SOS and AMR button events:
 * - SOS long press (>=3s): Reset MQTT IP configuration and play TTS
 * 
 * @param arg: Task argument pointer (unused)
 */
void cx_key_task_func(void *arg)
{
    cx_event_t event_msg = {0};

    while (1) {
        qosa_msgq_wait(cx_key_queue, (qosa_uint8_t *)&event_msg, sizeof(cx_event_t), QOSA_WAIT_FOREVER);

        mprintf("cx_key_task_func.message:%x,.param1:%x\n", event_msg.id, event_msg.param1);
        switch (event_msg.id) {
        case MSG_IOT_TASK_KEY_SOS_DOWN:
        {
            /* SOS 键语义: 短按=电量+网络状态播报,
               长按 3~15s=SOS 告警+播报(受 device_type 门控, =1 时失效),
               长按 >15s=恢复出厂播报 */
            qosa_lpm_wakeup_pin_level_e value = QOSA_LPM_LEVEL_LOW;
            unsigned int key_cnt = 0;
            while(1)
            {
                qosa_lpm_wakeup_pin_get_level(EC800Z_SOS, &value);
                if(value == QOSA_LPM_LEVEL_HIGH)
                {
                    break;
                }
                qosa_task_sleep_ms(10);
                key_cnt+=10;
                if(key_cnt > (KEY_REPLAY_REFACTORY_TIME * 1000))
                {
                    break;
                }
            }
            mprintf("MSG_IOT_TASK_KEY_SOS_DOWN %d\r\n", key_cnt);
            if(key_cnt > (KEY_REPLAY_REFACTORY_TIME * 1000))
            {
                SendMsg2AudioForTTSKey(AUDIO_TTS_RESET, 0);
            }else if(key_cnt > (KEY_SOS_TIMEOUT_TIME * 1000))
            {
                /* device_type=1(basic): SOS 长按告警功能失效 */
                if(systemset.device_type == 0)
                {
                    SendMsg2MqttForIotAlarm(ALARM_SOS);
                    SendMsg2AudioForTTSKey(AUDIO_TTS_SOS, 0);
                }
            }else if(key_cnt > 20)
            {
                static unsigned int _sos_old_time = 0;
                unsigned int _time = cx_key_now_sec();
                if((_sos_old_time == 0) || ((_time - _sos_old_time) > 3))
                {
                    _sos_old_time = _time;
                    SendMsg2AudioForTTSKey(AUDIO_TTS_REPLAY, 0);
                    SendMsg2mainForLedSet(CX_LED_BAT_PLAY_FLAG,1);
                }
            }
            break;
        }

        default:
            mprintf("cx_key_task default message:%d\r\n", event_msg.id);
            break;
        }
    }
}

void cx_replay_key_task_func(void *arg)
{
    cx_event_t event_msg = {0};
    while (1)
    {
        qosa_msgq_wait(cx_replay_key_queue, (qosa_uint8_t *)&event_msg, sizeof(cx_event_t), QOSA_WAIT_FOREVER);

        mprintf("cx_audio_key_task_func.message:%x,.param1:%x\n", event_msg.id, event_msg.param1);
        switch (event_msg.id) {
            case MSG_IOT_TASK_KEY_REPLAY_DOWN:
            {
                /* C89: case 标签后不能直接跟声明, 用代码块包住 */
                qosa_lpm_wakeup_pin_level_e value = QOSA_LPM_LEVEL_LOW;
                unsigned int key_cnt = 0;
                while(1)
                {
                    qosa_lpm_wakeup_pin_get_level(GPIO_REPLAY, &value);
                    if(value == QOSA_LPM_LEVEL_HIGH)
                    {
                        break;
                    }
                    qosa_task_sleep_ms(10);
                    key_cnt+=10;
                    if(key_cnt > (KEY_REPLAY_REFACTORY_TIME * 1000))
                    {
                        break;
                    }
                }
                mprintf("MSG_IOT_TASK_KEY_REPLAY_DOWN %d\r\n",key_cnt);
                if(key_cnt > (KEY_REPLAY_REFACTORY_TIME * 1000))
                {
                    SendMsg2AudioForTTSKey(AUDIO_TTS_RESET, 0);
                }else if(key_cnt > (KEY_REPLAY_RESET_TIME * 1000))
                {
                    mprintf("event_key 3\r\n");
                    SendMsg2AudioForTTSKey(AUDIO_TTS_TEST, 0);
                    key_flag_check_value = 0;
                    replay_flag_key1_time_value = 0;
                }else if(key_cnt > 20)
                {
                    int event_key;
                    static unsigned int _old_time = 0;
                    unsigned int _time = cx_key_now_sec();
                    key_in_event(_time, key_cnt);
                    event_key =check_key_event();
                    mprintf("event_key %d\r\n",event_key);
                    #if 1
                    if((_old_time == 0) || ((_time - _old_time) > 3))
                    {
                        _old_time = _time;
                        mprintf("cx_key_event_check_task_func 1\r\n");
                        SendMsg2AudioForTTSKey(AUDIO_TTS_REPLAY, 0);
                        SendMsg2mainForLedSet(CX_LED_BAT_PLAY_FLAG,1);
                    }
                    #else
                    if(event_key == 2)
                    {
                        key_flag_check_value = 0;
                        sos_flag_key1_time_value = 0;
                    }else if(event_key == 3)
                    {
                        mprintf("event_key 3\r\n");
                        SendMsg2AudioForTTSKey(AUDIO_TTS_TEST);
                        key_flag_check_value = 0;
                        sos_flag_key1_time_value = 0;
                    }
                    #endif
                }
            }
            break;

            default:
                mprintf("user_gnss_task default\r\n");
                break;
        }
    }
}
void cx_key_event_check_task_func(void *arg)
{
    cx_event_t event_msg = {0};
    while (1)
    {
        /* 必须等自己的 cx_event_key_queue: 之前误用 cx_audio_key_queue,
           会与 cx_audio_key_task_func 抢消息, 导致 AMR_DOWN(停录) 被
           本任务 default 分支吞掉, 表现为关闭录音按键"迟钝"、需按多次 */
        qosa_msgq_wait(cx_event_key_queue, (qosa_uint8_t *)&event_msg, sizeof(cx_event_t), QOSA_WAIT_FOREVER);

        mprintf("cx_key_event_check_task_func.message:%x,.param1:%x\n", event_msg.id, event_msg.param1);
        switch (event_msg.id) {
            case MSG_IOT_TASK_KEY_CHECK:
            {
                unsigned int _time;
                while(key_flag_check_value)
                {
                    _time = cx_key_now_sec();
                    if((_time - replay_flag_key1_time_value) > KEY_TRIPLE_CLICK_INTERVAL)
                    {
                        mprintf("cx_key_event_check_task_func 1\r\n");
                        SendMsg2AudioForTTSKey(AUDIO_TTS_REPLAY, 0);
                        break;
                    }
                    if(replay_flag_key1_time_value == 0)
                        break;
                    qosa_task_sleep_ms(100);
                }
            }
            break;
            default:
                mprintf("user_gnss_task default\r\n");
                break;
        }
    }
}
void cx_audio_key_task_func(void *arg)
{
    cx_event_t event_msg = {0};

    while (1)
    {
        qosa_msgq_wait(cx_audio_key_queue, (qosa_uint8_t *)&event_msg, sizeof(cx_event_t), QOSA_WAIT_FOREVER);

        mprintf("cx_audio_key_task_func.message:%x,.param1:%x\n", event_msg.id, event_msg.param1);
        switch (event_msg.id) {
        case MSG_IOT_TASK_KEY_AMR_DOWN:
            {
                /* C89: case 标签后不能直接跟声明, 用代码块包住 */
                qosa_lpm_wakeup_pin_level_e value = QOSA_LPM_LEVEL_LOW;
                unsigned int key_cnt = 0;
                while(1)
                {
                    qosa_lpm_wakeup_pin_get_level(EC800M_AUD_ONOFF, &value);
                    if(value == QOSA_LPM_LEVEL_HIGH)
                    {
                        break;
                    }
                    qosa_task_sleep_ms(10);
                    key_cnt++;
                    if(key_cnt > 1500)
                        break;
                }
                if (cx_nand_aud_is_recording())
                {
                    /* 录音中按下: 播"关闭录音" + 停止 + 上传。
                       stop 必须直接调用 (按键任务是独立任务): 录音期间
                       cx_audio_task 阻塞在 start_record 轮询循环里, 无法再
                       处理投递到其队列的停止消息, 故不能走 SendMsg2AudioForStopRecord */
                    if(key_cnt > 20)
                    {
                        /* 上传由 cx_nand_aud_stop_record() 内部自动投递
                           MSG_IOT_TASK_SEND_OLD_AUD, 此处不可重复触发, 否则同一段录音上传两遍 */
                        SendMsg2AudioForTTSKey(AUDIO_TTS_AUD_SWITCH_OFF, 0);
                        cx_audio_stop_nand_record();
                    }
                }else
                {
                    /* 未录音长按≥3s: 播"打开录音", 启动录音由 TTS 后动作
                       (cx_audio_process_post_action 发 MSG_IOT_TASK_RECORD_AUDIO_DATA) 完成 */
                    if(key_cnt > 300)
                    {
                        SendMsg2AudioForTTSKey(AUDIO_TTS_AUD_SWITCH, 0);
                    }
                }
            }
            break;
            default:
                mprintf("cx_audio_key_task_func default\r\n");
                break;
        }
    }
}


/*!
 * @brief Initialize key task
 * 
 * This function creates the key message queue and task,
 * and starts processing key events.
 * 
 * @return void
 */
void cx_key_task_init(void)
{
    int ret;

    ret = qosa_msgq_create(&cx_key_queue, sizeof(cx_event_t), CX_KEY_TASK_EVENT_CNT);
    if (ret != QOSA_OK)
    {
        cx_uart_log("cx_key_queue create fail\r\n");
        return;
    }
    ret = qosa_msgq_create(&cx_replay_key_queue, sizeof(cx_event_t), CX_REPLAY_KEY_TASK_EVENT_CNT);
    if (ret != QOSA_OK)
    {
        cx_uart_log("cx_replay_key_queue create fail\r\n");
        return;
    }
    ret = qosa_msgq_create(&cx_event_key_queue, sizeof(cx_event_t), CX_EVENT_KEY_TASK_EVENT_CNT);
    if (ret != QOSA_OK)
    {
        cx_uart_log("cx_event_key_queue create fail\r\n");
        return;
    }
    ret = qosa_msgq_create(&cx_audio_key_queue, sizeof(cx_event_t), CX_KEY_TASK_EVENT_CNT);
    if (ret != QOSA_OK)
    {
        cx_uart_log("cx_audio_key_queue create fail\r\n");
        return;
    }

    ret = qosa_task_create(&cx_key_task_handle, 
                          CX_KEY_TASK_STACK_SIZE, 
                          CX_KEY_TASK_PRIO, 
                          "cx_key_task_func", 
                          cx_key_task_func, 
                          QOSA_NULL);
    if (ret != QOSA_OK)
    {
        mprintf("cx_key_task_func create fail\r\n");
    }

    ret = qosa_task_create(&cx_replay_key_task_handle,
                          CX_REPLAY_KEY_TASK_STACK_SIZE,
                          CX_REPLAY_KEY_TASK_PRIO,
                          "cx_key_task_func",
                          cx_replay_key_task_func,
                          QOSA_NULL);
    if (ret != QOSA_OK)
    {
        mprintf("cx_key_task_func create fail\r\n");
    }
    ret = qosa_task_create(&cx_event_key_task_handle, 
                              CX_EVENT_KEY_TASK_STACK_SIZE, 
                              CX_EVENT_KEY_TASK_PRIO, 
                              "cx_key_task_func", 
                              cx_key_event_check_task_func, 
                              QOSA_NULL);
    if (ret != QOSA_OK)
    {
        mprintf("cx_key_task_func create fail\r\n");
    }

    ret = qosa_task_create(&cx_audio_key_task_handle,
                      CX_AUD_KEY_TASK_STACK_SIZE,
                      CX_AUD_KEY_TASK_PRIO,
                      "cx_audio_key_task_func",
                      cx_audio_key_task_func,
                      QOSA_NULL);

    if (ret != QOSA_OK)
    {
        mprintf("cx_audio_key_task_func create fail\r\n");
    }
    mprintf("cx_key_task_init done\r\n");
}
