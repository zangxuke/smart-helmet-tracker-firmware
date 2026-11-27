/*
GB2312
*/

#include <stdio.h>
#include <string.h>

#include "qosa_sys.h"
#include "qosa_def.h"
#include "qosa_power.h"
#include "qcm_audio.h"

#include "cx_uart.h"
#include "cx_audio.h"
#include "cx_tts.h"
#include "cx_system.h"
#include "w25n01gv.h"
#include "cx_flash.h"
#include "user_mqtt.h"
#include "cx_nand_audio.h"
#include "cx_auto_config.h"
#include "cx_tts_text_gb2312.h"
#include "qosa_virtual_file.h"
#include "cx_key_task.h"
#include "cx_quence_msg.h"
#include "cx_protocol_json.h"
#include "bma255.h"
#include "cx_gps.h"
#include "cx_datacall.h"

/*===========================================================================
 * 编解码驱动注册 weak 桩
 * 关闭 CONFIG_QCM_AUDIO_MP3_FUNC / CONFIG_QCM_AUDIO_AMR_FUNC 后, libqcm_amr.a /
 * libqcm_mp3_dec.a 不再参与链接, 但预编译的 libqcm_audio.a(qcm_audio_stream_
 * manager.c.obj) 仍保留对二者注册函数的强引用, 故此处提供 weak 空实现兜底。
 * 若日后重新打开对应解码库, 库内强符号自动覆盖本桩, 无需删改。
 ===========================================================================*/
__attribute__((weak)) int qcm_amr_driver_register(void)
{
    return 0;
}

__attribute__((weak)) int qcm_mp3_dec_register(void)
{
    return 0;
}

#define QL_RECORD_SIZE       48000
#define QL_AUDIO_SAMPLE_RATE 16000

#define QAUD_TEST_FILE_WAV        "/user/1.wav"
#define QAUD_TEST_FILE_MP3        "/user/1.mp3"
#define QAUD_TEST_FILE_AMR        "/user/1.amr"
#define QAUD_TEST_RECORD_FILE_WAV "/user/record.wav"

#ifndef DEBUG_ENABLE
    #define DEBUG_ENABLE 1
#endif

#if DEBUG_ENABLE > 0
    #define APP_DEBUG(fmt, ...) mprintf("[CX_AUDIO][%s, %d] "fmt"\r\n", __FUNCTION__, __LINE__, ##__VA_ARGS__)
#else
    #define APP_DEBUG(FORMAT,...) 
#endif

/*===========================================================================
 *  Variate
 ===========================================================================*/
// qosa_task_t   g_cx_audio_task = QOSA_NULL;

#if AUDIO_STREAM
// static qosa_sem_t    g_cx_audio_play_finish_sem;
// static qosa_sem_t    g_cx_audio_record_finish_sem;
// static qosa_uint8_t *g_record_buf = QOSA_NULL;
// static qosa_uint32_t g_record_buf_size = 0;

qosa_sem_t    g_cx_audio_record_finish_sem;
qosa_uint8_t *g_record_buf = QOSA_NULL;
qosa_uint32_t g_record_buf_size = 0;
#endif

// gb2312 


char audio_tts_user_define_string[CX_AUDIO_TTS_TEXT_MAX_LEN];

qosa_uint32_t audio_tts_play_index = AUDIO_CMD_TTS_START;
qosa_uint32_t aud_tts_play_mqtt_status_idx = AUDIO_CMD_TTS_START;

static const char *cx_audio_get_current_tts_text(qosa_uint32_t play_index)
{
    if (play_index == AUDIO_TTS_USER_DEFINE)
    {
        if (audio_tts_user_define_string[0] != '\0')
        {
            return audio_tts_user_define_string;
        }
        return QOSA_NULL;
    }

    if (play_index == AUDIO_TTS_NET_STATUS_PLAY)
    {
        if(aud_tts_play_mqtt_status_idx < sizeof(audio_mqtt_status) / sizeof(audio_mqtt_status[0]))
            return audio_mqtt_status[aud_tts_play_mqtt_status_idx];
        else 
            return QOSA_NULL;
    }
    if (play_index < sizeof(audio_static) / sizeof(audio_static[0]))
    {
        return audio_static[play_index];
    }
    else 
        return QOSA_NULL;
}



/**
 * @brief 处理音频播放后的后续动作
 * 
 * 根据传入的播放索引值执行相应的后处理操作，包括蜂鸣器模式控制、
 * 数据保存、电源管理等操作。
 * 
 * @param play_index 播放索引值，指示触发后处理动作的音频类型
 *                   - AUDIO_TTS_START: 启动蜂鸣器模式
 *                   - AUDIO_TTS_CLOSE: 保存数据并正常关机
 *                   - AUDIO_TTS_RESET: 保存数据并快速重启
 *                   - AUDIO_TTS_SOS: 启动 SOS 蜂鸣器模式
 *                   - AUDIO_TTS_FALL/UNCAP/TEST: 触发事件蜂鸣器模式
 *                   - AUDIO_TTS_DEVICE_BAT: 启动低电量蜂鸣器模式
 *                   - AUDIO_TTS_MQTT_IP_RESET: 重置 MQTT IP 配置并触发事件
 * @return 无返回值
 */
static void cx_audio_process_post_action(qosa_uint32_t play_index)
{
    // 处理音频启动后的蜂鸣器模式启动
    if (play_index == AUDIO_TTS_START)
    {
    }
    // 处理关闭音频后的数据保存和正常关机流程
    else if (play_index == AUDIO_TTS_CLOSE)
    {
        mprintf("SendMsg2MainForPower = %d\n", play_index);
        qosa_power_down(QOSA_POWD_NORMAL);
    }
    // 处理重置音频后的数据保存和快速重启流程
    else if (play_index == AUDIO_TTS_RESET)
    {
        qosa_power_reset(QOSA_RESET_QUICK);
    }// 处理重置音频后的数据保存和快速重启流程
    else if (play_index == AUDIO_TTS_AUD_SWITCH)
    {
        SendMsg2AudioForStartRecord();
    }// 处理重置音频后的数据保存和快速重启流程
    else if (play_index == AUDIO_TTS_AUD_SWITCH_OFF)
    {

    }
    // 处理 SOS 音频后的蜂鸣器模式启动
    else if (play_index == AUDIO_TTS_SOS)
    {
        
    }
    // 处理跌倒、未盖好或测试音频后的事件蜂鸣器模式
    else if ((play_index == AUDIO_TTS_FALL) || (play_index == AUDIO_TTS_UNCAP))
    {
    }
    // 处理设备低电量音频后的蜂鸣器模式
    else if (play_index == AUDIO_TTS_DEVICE_BAT)
    {
    }
    // 处理 TEST 音频后的设备自检状态播报 (移植 g2, 符号映射到本工程)
    else if (play_index == AUDIO_TTS_TEST)
    {
        char bmp_tts[64];
        char gnss_status[64];
        char lte_status[128];

        if((bma250_chip_id == CHIP_ID_BMA250) ||
           (bma250_chip_id == CHIP_ID_BMA250E) ||
           (bma250_chip_id == CHIP_ID_BMA255) ||
           (bma250_chip_id == CHIP_ID_STK8BA58)||
           (bma250_chip_id == CHIP_ID_STK8321))
        {
            sprintf(bmp_tts,"陀螺仪正常,");
        }else
        {
            sprintf(bmp_tts,",");
        }
        /* 本工程无 BLE 扫描功能, g2 的蓝牙自检段省略 */
        if(gpsx_normal.useorno == GNSS_OK)
        {
            sprintf(gnss_status,"锁定%d颗卫星,",gpsx_normal.num_sv);
        }else
        {
            sprintf(gnss_status,"无卫星信号,");
        }
        sprintf(lte_status,"%s,信号%dDB",audio_mqtt_status[user_mqtt_clint_sta],module_data.csq);
        sprintf(audio_tts_user_define_string,"%s,%s,%s,版本:%s",bmp_tts,gnss_status,lte_status,SW_VERSION);
        SendMsg2AudioForTTSKey(AUDIO_TTS_USER_DEFINE, 0);
    }
    // 处理 REPLAY 音频后的电量+网络状态播报 (移植 g2, 电量取 module_data.mvol)
    else if (play_index == AUDIO_TTS_REPLAY)
    {
        char bat_status[64];
        char lte_status[128];

        GetModuleData();
        sprintf(bat_status,"电量百分之%d",module_data.mvol);

        sprintf(lte_status,"%s",audio_mqtt_status[user_mqtt_clint_sta]);
        if(module_data.mvol < 20)
        {
            sprintf(audio_tts_user_define_string,"%s,%s,电量低，请及时充电",bat_status,lte_status);
        }else
        {
            sprintf(audio_tts_user_define_string,"%s,%s",bat_status,lte_status);
        }

        SendMsg2AudioForTTSKey(AUDIO_TTS_USER_DEFINE, 0);
    }
    // 处理 MQTT IP 重置音频后的配置清除和重启流程
    else if (play_index == AUDIO_TTS_MQTT_IP_RESET)
    {
        mprintf("AUDIO_TTS_MQTT_IP_RESET = %d\n", AUDIO_TTS_MQTT_IP_RESET);
        // 检查并重置 MQTT 静态地址配置
        if (systemset.mqtt_static_addr != 0)
        {
            systemset.mqtt_static_addr = 0;
            memset(systemset.apn, 0, sizeof(systemset.apn));
            cx_save_flash_params(&systemset);
            // 如果 MQTT 客户端已就绪，则重新初始化并启动
            if (user_mqtt_clint_sta == USER_MQTT_CLINT_OK)
            {
                cx_mqtt_deint();
                SendMsg2MainForMqttStart();
            }
        }
    }
}

static qosa_int32_t cx_audio_do_tts_play(qosa_uint32_t play_index)
{

    const char *tts_text = cx_audio_get_current_tts_text(play_index);
    qosa_int32_t play_ret = QOSA_OK;

    // 【核心拦截逻辑】
    // 如果语音被关闭了，我们需要拦截不发声
    if (g_is_audio_on == 0) {
        // 例外处理：如果是播报“语音已关闭”或者“语音已开启”，则允许放行！
        cx_audio_process_post_action(play_index);
            return 0; // 直接返回，不播放
        }

    // play tts text
    if ((tts_text != QOSA_NULL) && (tts_text[0] != '\0'))
    {

        
        play_ret = cx_tts_play_text(tts_text);

    }
    // other process
    cx_audio_process_post_action(play_index);
    return play_ret;
}

void cx_audio_tts_start_play(void)
{
    (void)cx_audio_do_tts_play(audio_tts_play_index);
}


/* 旧的 RAM 录音和同步播放函数已废弃, NAND 录音使用 cx_nand_audio.c */
#if 0
#if AUDIO_STREAM
static void cx_audio_sync_play_cb(void *arg) {
    qosa_aud_cb_param_t *event = arg;
    APP_DEBUG("cx_audio_sync_play_cb %d free size %d handle %x", event->event_id, event->size, event->handle);
}
qosa_int32_t cx_audio_stream_sync_play() {
    qosa_int32_t          ret = 0;
    qosa_aud_stream_cfg_t stream_cfg = {0};
    qosa_aud_handle_t     aud_play_handle = QOSA_NULL;

    stream_cfg.is_record = QOSA_FALSE;           // Playback
    stream_cfg.samprate = QL_AUDIO_SAMPLE_RATE;  // Sample rate setting
    stream_cfg.channels = 1;                     // Number of channels - mono
    stream_cfg.sync_mode = QOSA_TRUE;            // Synchronous mode - write interface is blocking, returns only after playback completion
    stream_cfg.format = QOSA_AUD_FMT_AMRNB;      // Audio data format
    stream_cfg.callback = (qosa_aud_callback_t
    )cx_audio_sync_play_cb;  // In synchronous mode, callback function can be omitted or provided, but no data processing is needed, just observe status
    // Turn on the audio stream playback channel
    ret = qcm_aud_stream_open(&stream_cfg, &aud_play_handle);
    if (ret != 0)
    {
        return ret;
    }
    // Write audio data
    ret = qcm_aud_stream_write(aud_play_handle, (qosa_uint8_t *)g_record_buf, sizeof(g_record_buf_size));
    if (ret != 0)
    {
        return ret;
    }

    // Turn off the audio stream playback channel
    qcm_aud_stream_close(aud_play_handle, 1);
    return ret;
}

/**
 * @brief 音频录制回调函数，处理录制过程中的数据读取和缓冲区溢出事件
 * 
 * @param arg 回调参数指针，指向 qosa_aud_cb_param_t 结构体，包含事件ID、句柄和数据大小等信息
 */
static void cx_audio_record_cb(void *arg) {
    qosa_aud_cb_param_t *event = arg;
    qosa_int32_t         ret = 0;
    static uint8_t       read_buf[2048];

    switch (event->event_id) {
    case QOSA_AUD_EVT_FIFO_HIGH_LEVEL:
        ret = qcm_aud_stream_read(event->handle, read_buf, event->size);
        if (ret < 0) {
            APP_DEBUG("stream read fail");
            return;
        }
        /* 将录音数据写入 NAND */
        if (cx_nand_aud_is_recording()) {
            cx_nand_aud_write_data(read_buf, (uint16_t)ret);
        }
        break;
    case QOSA_AUD_EVT_RECORD_FIFO_OVERRUN:
        APP_DEBUG("FIFO overrun, stopping record");
        cx_nand_aud_stop_record();
        break;
    default:
        break;
    }
}
#endif

#if AUDIO_FILE
static void cx_audio_record_file_cb(qosa_aud_cb_param_t *param) {
    switch (param->event_id) {
    // File recording ended
    case QOSA_AUD_EVT_RECORD_FIFO_OVERRUN:
        // QLOGD("record end");
        APP_DEBUG("record end");
        break;
    // File recording error
    case QOSA_AUD_EVT_RECORD_ERR:
        // QLOGD("record error");
        APP_DEBUG("record error");
        break;
    default:
        break;
    }
}
#endif

/**
 * @brief 执行音频录制和回放操作
 * 
 * 该函数完成以下操作流程：
 * 1. 配置并打开音频录制流，录制音频数据到缓冲区
 * 2. 等待录制完成信号量
 * 3. 关闭录制流
 * 4. 配置并打开音频播放流（同步模式）
 * 5. 将录制的音频数据写入播放流进行回放
 * 6. 关闭播放流并释放缓冲区内存
 * 
 * @return int 返回操作结果
 *         - 0: 成功完成录制和播放
 *         - 非0值: qcm_aud_stream_open 或 qcm_aud_stream_write 调用失败时的错误码
 *         - -1: 等待录制完成信号量超时或失败
 */
#if AUDIO_STREAM
qosa_int32_t cx_audio_stream_record() {
    qosa_int32_t          ret = 0;
    qosa_aud_stream_cfg_t stream_cfg = {0};
    qosa_aud_handle_t     aud_record_handle = NULL;
    // qosa_aud_handle_t     aud_play_handle = NULL;

    /* 配置音频录制参数并分配录音缓冲区 */
    stream_cfg.is_record = QOSA_TRUE;
    stream_cfg.samprate = QL_AUDIO_SAMPLE_RATE;
    stream_cfg.channels = 1;
    stream_cfg.sync_mode = QOSA_FALSE;
    stream_cfg.format = QOSA_AUD_FMT_AMRNB;
    stream_cfg.callback = (qosa_aud_callback_t)cx_audio_record_cb;
    g_record_buf = qosa_malloc(QL_RECORD_SIZE);
    g_record_buf_size = 0;

    APP_DEBUG("Start audio recording to buffer, size: %d", QL_RECORD_SIZE);
    /* 打开音频录制流 */
    ret = qcm_aud_stream_open(&stream_cfg, &aud_record_handle);
    if (ret != 0) {
        return ret;
    }

    /* 创建信号量并等待录制完成 */
    qosa_sem_create(&g_cx_audio_record_finish_sem, 0);
    if (QOSA_OK != qosa_sem_wait(g_cx_audio_record_finish_sem, QOSA_WAIT_FOREVER)) {
        qosa_sem_delete(g_cx_audio_record_finish_sem);
        return -1;
    }
    qosa_sem_delete(g_cx_audio_record_finish_sem);

    /* 关闭音频录制流 */
    qcm_aud_stream_close(aud_record_handle, 1);

    qosa_task_sleep_sec(1);

    // /* 配置音频播放参数（使用同步模式） */
    // stream_cfg.is_record = QOSA_FALSE;
    // stream_cfg.samprate = QL_AUDIO_SAMPLE_RATE;
    // stream_cfg.channels = 1;
    // stream_cfg.sync_mode = QOSA_TRUE;
    // stream_cfg.format = QOSA_AUD_FMT_AMRNB;
    // stream_cfg.callback = (qosa_aud_callback_t
    // )cx_audio_sync_play_cb;

    // /* 打开音频播放流 */
    // ret = qcm_aud_stream_open(&stream_cfg, &aud_play_handle);
    // if (ret != 0) {
    //     return ret;
    // }

    // /* 将录制的音频数据写入播放流进行回放 */
    // APP_DEBUG("Start playing recorded audio, size: %d", g_record_buf_size);
    // ret = qcm_aud_stream_write(aud_play_handle, (qosa_uint8_t *)g_record_buf, QL_RECORD_SIZE);
    // if (ret != 0) {
    //     return ret;
    // }
    // qosa_task_sleep_sec(1);

    // /* 关闭音频播放流 */
    // qcm_aud_stream_close(aud_play_handle, 1);
    // APP_DEBUG("Audio playback completed");

    /* 释放录音缓冲区内存 */
    if (g_record_buf != QOSA_NULL) {
        qosa_free(g_record_buf);
        g_record_buf = QOSA_NULL;
    }
    return ret;
}
#endif
#endif  /* #if 0 关闭旧的 RAM 录音函数 */

#if AUDIO_FILE
qosa_int32_t cx_audio_file_record_test() {
    qosa_aud_rec_file_cfg_t config = {0};
    qosa_aud_handle_t       handle = NULL;
    qosa_aud_file_cfg_t     play_config = {0};
    qosa_aud_handle_t       play_handle = NULL;
    qosa_int32_t            ret = 0;

    // Configure audio recording parameters
    config.format = QOSA_AUD_FMT_AMRNB;
    // qosa_strcpy((char *)config.file_name, QAUD_TEST_FILE_AMR);
    // qosa_vfs_unlink(QAUD_TEST_FILE_AMR);
    qosa_strcpy((char *)config.file_name, "./1.amr");
    qosa_vfs_unlink("./1.amr");
    config.samprate = QL_AUDIO_SAMPLE_RATE;
    config.callback = cx_audio_record_file_cb;
    APP_DEBUG("Start recording audio to file: %s", config.file_name);
    ret = qcm_aud_record_file(&config, &handle);
    if (ret != 0)
    {
        APP_DEBUG("qcm_aud_record_file faile");
        return ret;
    }
    // Record for 5 seconds then stop
    qosa_task_sleep_sec(5);
    qcm_aud_record_file_stop(handle);
    qosa_task_sleep_sec(1);

    // Configure and play the recorded audio file
    qosa_strcpy((char *)play_config.file_name, "./1.amr");
    APP_DEBUG("Start playing audio file: %s", play_config.file_name);
    cx_list_dir("./");
    ret = qcm_aud_play_file(&play_config, &play_handle);
    if (ret != 0)
    {
        APP_DEBUG("qcm_aud_play_file faile");
        return ret;
    }
    return ret;
}
#endif

/*===========================================================================
 * NAND 录音启停接口
 ===========================================================================*/

/* 开始 NAND 录音 (阻塞直到停止) */
qosa_int32_t cx_audio_start_nand_record(void)
{
    return cx_nand_aud_start_record();
}

/* 停止 NAND 录音 */
qosa_int32_t cx_audio_stop_nand_record(void)
{
    return cx_nand_aud_stop_record();
}
