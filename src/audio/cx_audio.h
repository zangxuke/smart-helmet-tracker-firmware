#ifndef __CX_AUDIO_H__
#define __CX_AUDIO_H__

#include "qosa_def.h"

#define CX_AUDIO_TTS_TEXT_MAX_LEN  512

#define AUDIO_TTS_START             0
#define AUDIO_TTS_CLOSE             1
#define AUDIO_TTS_SOS               2
#define AUDIO_TTS_FALL              3
#define AUDIO_TTS_UNCAP             4   // uncap alarm, will play audio
#define AUDIO_TTS_HAT_IS_OK         5   // not process
#define AUDIO_TTS_NO_SIM            6
#define AUDIO_TTS_NO_NET            7
#define AUDIO_TTS_MQTT_IP_RESET     8
#define AUDIO_TTS_DEVICE_BAT        9
#define AUDIO_TTS_BLE_PLAY          10
#define AUDIO_TTS_TEST              11
#define AUDIO_TTS_AUD_SWITCH        12  // 音频录音开关切换提示音
#define AUDIO_TTS_AUD_SWITCH_OFF    13  // 录音关闭提示音
#define AUDIO_TTS_RESET             15
#define AUDIO_TTS_AMR_STREAM        16
#define AUDIO_TTS_NET_STATUS_PLAY   17  // 网络状态播报
#define AUDIO_TTS_USER_DEFINE       0xFE
#define AUDIO_TTS_REPLAY            0xFF

#define AUDIO_CMD_TTS_START         2
#define AUDIO_CMD_TTS_FINISH        4

#define AUDIO_STREAM 1
#define AUDIO_FILE 0

extern qosa_uint32_t audio_tts_play_index;
extern qosa_uint32_t aud_tts_play_mqtt_status_idx;

extern char audio_tts_user_define_string[CX_AUDIO_TTS_TEXT_MAX_LEN];

extern void cx_audio_tts_start_play(void);
#if AUDIO_STREAM
extern qosa_int32_t cx_audio_stream_sync_play(void);
extern qosa_int32_t cx_audio_stream_record(void);
#endif
#if AUDIO_FILE
extern qosa_int32_t cx_audio_file_record_test(void);
#endif

/* NAND 录音启停接口 */
extern qosa_int32_t cx_audio_start_nand_record(void);
extern qosa_int32_t cx_audio_stop_nand_record(void);

#endif
