/*================================================================
  Copyright (c) 2021, Quectel Wireless Solutions Co., Ltd. All rights reserved.
  Quectel Wireless Solutions Proprietary and Confidential.
=================================================================*/
    
/*=================================================================

                        EDIT HISTORY FOR MODULE

This section contains comments describing changes made to the module.
Notice that changes are listed in reverse chronological order.

WHEN              WHO          WHAT, WHERE, WHY
------------     -------     -------------------------------------------------------------------------------

=================================================================*/


/*===========================================================================
 * include files
 ===========================================================================*/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "qosa_sys.h"

#include "cx_system.h"
#include "cx_uart.h"
#include "cx_quence_msg.h"
#include "cx_fota_task.h"
#include "cx_main.h" 
#include "cx_mqtt_task.h"
#include "cx_net_data_task.h"
#include "cx_nmea_task.h"
#include "cx_ntrip_task.h"
#include "cx_tts.h"
#include "cx_key_task.h"
#include "cx_led_task.h"
#include "cx_aud_upload_task.h" // 提供 CX_AUD_UPLOAD_TASK 开关与 cx_aud_upload_queue 声明

#include "cx_audio_task.h"      // 音频任务头文件（目前暂时有问题）

// #include "cx_ble_task.h"
// Forward declarations for external queues
// extern qosa_msgq_t cx_key_queue;

/*===========================================================================
 *Definition
  ===========================================================================*/



/*===========================================================================
 * Variate
 ===========================================================================*/



/*===========================================================================
 * Functions
  ===========================================================================*/

/*!
 * @brief 发送消息到 MQTT 任务启动 MQTT 连接
 * \n
 *
 * @param void
 * \n
 * @see
 */
/*
void SendMsg2MainAtCmdSleep(void)
{
    cx_msg msg;
    msg.message = MSG_IOT_TASK_AT_SLEEP_CMD;
    //msg.param1 = p1;
    if (main_queue) 
    {
        ql_rtos_queue_release(main_queue, sizeof(cx_msg), &msg, 0);
    }
}
*/

void SendMsg2MainForMqttStart(void) {
    if(systemset.snuser) {                               //只要模块写入 SN 号之后，才可以连接网络
        mprintf("SendMsg2MainForMqttStart\r\n");
        cx_event_t cx_msg = {0};
        cx_msg.id = MSG_IOT_TASK_START_MQTT;
        if (cx_mqtt_queue) {
            qosa_msgq_release(cx_mqtt_queue, sizeof(cx_event_t), (qosa_uint8_t *)&cx_msg, QOSA_NO_WAIT);
        }
    }
}

/*!
 * @brief 发送消息到 MQTT 任务请求 IoT 数据重传
 * \n
 *
 * @param index1: 参数 1
 * @param index2: 参数 2
 * \n
 * @see
 */
void SendMsg2MqttForReIotData(qosa_int32_t index1,qosa_int32_t index2) {
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_REDATA_MQTT;
    msg.param1 = index1;
    msg.param2 = index2;
    if (cx_net_data_queue) {
        qosa_msgq_release(cx_net_data_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }

}

/*!
 * @brief 发送消息到网络数据任务发送 GNSS 数据到 MQTT
 * \n
 *
 * @param void
 * \n
 * @see
 */
void SendMsg2MqttForIotGnssData(void) {
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_SENDDATA_MQTT;
    if (cx_net_data_queue) {
        qosa_msgq_release(cx_net_data_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

/*!
 * @brief 发送消息到网络数据任务发送注册数据
 * \n
 *
 * @param void
 * \n
 * @see
 */
void SendMsg2MqttForRegisterData(void) {
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_REGISTER_MQTT;
    if (cx_net_data_queue) {
        qosa_msgq_release(cx_net_data_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

/*!
 * @brief 发送消息到网络数据任务发送报警信息
 * \n
 *
 * @param index: 报警索引
 * \n
 * @see
 */
void SendMsg2MqttForIotAlarm(qosa_int32_t index) {
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_SENDALARM_MQTT;
    msg.param1 = index;
    if (cx_net_data_queue) {
        qosa_msgq_release(cx_net_data_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

/*!
 * @brief 发送 GGA 数据到 NTRIP 任务
 * \n
 *
 * @param p: 数据指针
 * @param len: 数据长度
 * \n
 * @see
 */
void SendMsgGga2NtripData(char *p,int len) {
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_NMEA_GGA;
    msg.param1 = (uint32_t )p;
    msg.param2 = (uint32_t )len;
    if (cx_nmea_queue) {
        /* p 为堆指针, 正常由 nmea_task 消费后 qosa_free; 队列满发送失败时此处回收, 避免泄漏 */
        if (qosa_msgq_release(cx_nmea_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT) != QOSA_OK) {
            qosa_free(p);
        }
    } else {
        qosa_free(p);
    }
}

/*!
 * @brief 发送 NMEA 命令重置 GPS
 * \n
 *
 * @param void
 * \n
 * @see
 */
void SendMsgNMEAcmdFreset(void) {
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_NMEA_FRESET;
    if (cx_nmea_queue) {
        qosa_msgq_release(cx_nmea_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

/*!
 * @brief 发送消息到 FOTA 任务进行 FTP OTA 升级
 * \n
 *
 * @param void
 * \n
 * @see
 */
void SendMsgFtp2Fota(void) {
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_FTP_OTA;
    if (cx_fota_queue) {
        qosa_msgq_release(cx_fota_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

/*!
 * @brief 发送消息到主任务格式化 TF 卡
 * \n
 *
 * @param void
 * \n
 * @see
 */
void SendMsgTFFormat(void)
{
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_TF_FORMAT;
    if (cx_main_queue) 
    {
        qosa_msgq_release(cx_main_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

/*!
 * @brief 发送消息到 MQTT 任务发送心跳数据
 * \n
 *
 * @param void
 * \n
 * @see
 */
void SendMsg2MqttForIotHeart(void)
{
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_HeartDATA_MQTT;
    if (cx_mqtt_queue) 
    {
        qosa_msgq_release(cx_mqtt_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

/*!
 * @brief 发送消息到 MQTT 任务发送 IoT 数据
 * \n
 *
 * @param void
 * \n
 * @see
 */
void SendMsg2MqttForIotData(void)
{
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_SENDDATA_MQTT;
    if (cx_net_data_queue) 
    {
        qosa_msgq_release(cx_net_data_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

/*!
 * @brief 发送消息到 MQTT 任务发送蓝牙数据
 * \n
 *
 * @param void
 * \n
 * @see
 */
void SendMsg2MqttForBTData(void)
{
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_SENDBT_MQTT;
    if (cx_mqtt_queue) 
    {
        qosa_msgq_release(cx_mqtt_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

/*!
 * @brief 发送消息到 MQTT 任务发送 OTA 数据
 * \n
 *
 * @param void
 * \n
 * @see
 */
void SendMsg2MqttForOTAData(void)
{
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_OTA_MQTT;
    if (cx_main_queue) {
        qosa_msgq_release(cx_main_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

void SendMsg2MqttForUWBOTAData(void)
{
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_UWBOTA_MQTT;
    if (cx_fota_queue) {
        qosa_msgq_release(cx_fota_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

/*!
 * @brief 发送消息到音频任务播放 TTS 按键音
 * \n
 *
 * @param index: 按键索引
 * \n
 * @see
 */
void SendMsg2AudioForTTSKey(qosa_int32_t index1,qosa_int32_t index2)
{
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_TTS_AUDIO;
    msg.param1 = index1;
    msg.param2 = index2;  // 明确初始化 param2，避免随机值

    if(cx_tts_message_queue) {
        qosa_msgq_release(cx_tts_message_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

void SendMsg2AudioForBLETTSKey(qosa_int32_t index,int num) {
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_TTS_AUDIO;
    msg.param1 = index;
    msg.param2 = num;
    if (cx_tts_message_queue) {
        qosa_msgq_release(cx_tts_message_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

/*!
 * @brief 发送消息到 MQTT 任务发送串口透传数据
 * \n
 *
 * @param len: 数据长度
 * \n
 * @see
 */
void SendMsg2MqttForUartPassData(qosa_int32_t len)
{
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_UART_PASS_MQTT;
    msg.param1 = len;
    if (cx_mqtt_queue) 
    {
        qosa_msgq_release(cx_mqtt_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}



/*!
 * @brief 发送消息到主任务保存参数
 * \n
 *
 * @param flag: 保存标志
 * \n
 * @see
 */
void SendMsgMqttForMainSave(qosa_uint32_t flag)
{
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_MAIN_SAVE_PARAMETER;
    msg.param1 = flag;
    if (cx_main_queue) 
    {
        qosa_msgq_release(cx_main_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}





/*!
 * @brief 发送消息到 MQTT 任务启动蓝牙扫描
 * \n
 *
 * @param void
 * \n
 * @see
 */
#ifdef CX_BLE_TASK_H
void SendMsg2MqttForStartBTScan(void)
{
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_START_BT_SCAN;
    if (cx_mqtt_queue) 
    {
        // qosa_msgq_release(cx_mqtt_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
        qosa_msgq_release(ble_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}
#endif


/*!
 * @brief 发送消息到 MQTT 任务发送离线数据
 * \n
 *
 * @param void
 * \n
 * @see
 */
void SendMsg2MqttForOffLineData(void)
{
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_OFF_LINE_DATA;
    if (cx_mqtt_queue) 
    {
        qosa_msgq_release(cx_mqtt_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

/*!
 * @brief 发送消息到音频任务处理 SOS 按键按下
 * \n
 *
 * @param index: 按键索引
 * \n
 * @see
 */
void SendMsg2AudioForSOSKeyDown(qosa_int32_t index)
{
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_KEY_SOS_DOWN;
    msg.param1 = index;
    if (cx_key_queue) 
    {
        qosa_msgq_release(cx_key_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

/*!
 * @brief 发送消息到音频任务处理 SOS 按键释放
 * \n
 *
 * @param index: 按键索引
 * \n
 * @see
 */
void SendMsg2AudioForSOSKeyUp(qosa_int32_t index)
{
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_KEY_SOS_UP;
    msg.param1 = index;
    if (cx_key_queue) 
    {
        qosa_msgq_release(cx_key_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

/*!
 * @brief 发送消息到音频任务处理 AMR 按键按下
 * \n
 *
 * @param index: 按键索引
 * \n
 * @see
 */
void SendMsg2AudioForAMRKeyDown(qosa_int32_t index)
{
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_KEY_AMR_DOWN;
    msg.param1 = index;
    if (cx_key_queue) 
    {
        qosa_msgq_release(cx_key_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

/*!
 * @brief 发送消息到音频任务处理 AMR 按键释放
 * \n
 *
 * @param index: 按键索引
 * \n
 * @see
 */
void SendMsg2AudioForAMRKeyUp(qosa_int32_t index)
{
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_KEY_AMR_UP;
    msg.param1 = index;
    if (cx_key_queue) 
    {
        qosa_msgq_release(cx_key_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

void SendMsg2KeyForKey2Up() {
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_KEY_2_UP;
    msg.param1 = 0;
    msg.param2 = 0;
    if (cx_key_queue) {
        qosa_msgq_release(cx_key_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

void SendMsg2KeyForKey2Down() {
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_KEY_2_DOWN;
    msg.param1 = 0;
    msg.param2 = 0;
    if (cx_key_queue) {
        qosa_msgq_release(cx_key_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

void SendMsg2KeyForKey3Up() {
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_KEY_3_UP;
    msg.param1 = 0;
    msg.param2 = 0;
    if (cx_key_queue) {
        qosa_msgq_release(cx_key_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

void SendMsg2KeyForKey3Down() {
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_KEY_3_DOWN;
    msg.param1 = 0;
    msg.param2 = 0;
    if (cx_key_queue) {
        qosa_msgq_release(cx_key_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

void SendMsg2KeyForReplayUp() {
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_KEY_REPLAY_UP;
    msg.param1 = 0;
    msg.param2 = 0;
    if (cx_key_queue) {
        qosa_msgq_release(cx_key_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

void SendMsg2KeyForReplayDown() {
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_KEY_REPLAY_DOWN;
    msg.param1 = 0;
    msg.param2 = 0;
    /* 必须投 cx_replay_key_queue: 消费方 cx_replay_key_task_func 等的是该队列,
       投 cx_key_queue 会被 SOS 任务 default 分支吞掉 (与原始工程一致) */
    if (cx_replay_key_queue) {
        qosa_msgq_release(cx_replay_key_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

void SendMsg2KeyForAudOnOffUp() {
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_AUD_ONOFF_UP;
    msg.param1 = 0;
    msg.param2 = 0;
    if (cx_key_queue) {
        qosa_msgq_release(cx_key_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

void SendMsg2KeyForAudOnOffDown() {
    cx_event_t msg = {0};
    /* 消费方 cx_audio_key_task_func 的 case 是 MSG_IOT_TASK_KEY_AMR_DOWN,
       消息 id 与队列必须与原始工程一致, 否则录音开关按键无响应 */
    msg.id = MSG_IOT_TASK_KEY_AMR_DOWN;
    msg.param1 = 0;
    msg.param2 = 0;
    if (cx_audio_key_queue) {
        qosa_msgq_release(cx_audio_key_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

void SendMsg2AudioForStartRecord(void) {
#ifdef CX_AUDIO_TASK_H
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_RECORD_AUDIO_DATA;
    if (g_cx_audio_queue) {
        qosa_msgq_release(g_cx_audio_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
#else
    return;
#endif
}

void SendMsg2AudioForStopRecord(void) {
#ifdef CX_AUDIO_TASK_H
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_STOP_RECORD;
    if (g_cx_audio_queue) {
        qosa_msgq_release(g_cx_audio_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
#else
    return;
#endif
}

void SendMsg2MqttForAudData(void) {
#ifdef CX_AUD_UPLOAD_TASK
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_SEND_OLD_AUD;
    if (cx_aud_upload_queue) 
    {
        qosa_msgq_release(cx_aud_upload_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
#else
    return;
#endif
}

void SendMsg2MqttForDeletAudData(void) {
#ifdef CX_AUD_UPLOAD_TASK
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_DELETE_OLD_AUD;
    if (cx_aud_upload_queue) 
    {
        qosa_msgq_release(cx_aud_upload_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
#else
    return;    
#endif
}

void SendMsg2MqttForAudAbort(void) {
#ifdef CX_AUD_UPLOAD_TASK
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_AUD_ABORT_CLEAR;
    if (cx_aud_upload_queue)
    {
        qosa_msgq_release(cx_aud_upload_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
#else
    return;
#endif
}

void SendMsg2MqttForAudDataSave(int buffer,int len,int flag) {
#ifdef CX_AUD_UPLOAD_TASK
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_NAND_SAVE;
    msg.param1 = buffer;
    msg.param2 = len;
    msg.param3 = flag;
    if (cx_aud_upload_queue) 
    {
        qosa_msgq_release(cx_aud_upload_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
#else
    return;
#endif
}

void SendMsg2MqttForAudFileInit(void) {
#ifdef CX_AUD_UPLOAD_TASK
    cx_event_t msg = {0};
    msg.id = MSG_IOT_TASK_NAND_FILE_INIT;
    if (cx_aud_upload_queue) 
    {
        qosa_msgq_release(cx_aud_upload_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
#else
    return;
#endif
}

void SendMsg2MqttForRtkModeData(void) {
    cx_event_t msg;
    msg.id = MSG_IOT_TASK_RTK_MODE;
    if (cx_mqtt_queue) {
        qosa_msgq_release(cx_mqtt_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

void SendMsg2mainForSensorData(void) {
    cx_event_t msg;
    msg.id = MSG_IOT_TASK_MAIN_SENSEOR;
    if (cx_main_queue) {
        qosa_msgq_release(cx_main_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}

void SendMsg2mainForLedSet(int status, int flag) {
    cx_event_t msg;
    msg.id = MSG_IOT_TASK_LED_FLAG;
    cx_set_led_status(status,flag);
    if (cx_led_queue) {
        qosa_msgq_release(cx_led_queue, sizeof(cx_event_t), (qosa_uint8_t *)&msg, QOSA_NO_WAIT);
    }
}