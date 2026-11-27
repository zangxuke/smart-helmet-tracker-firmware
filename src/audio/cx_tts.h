#ifndef __CX_TTS_H__
#define __CX_TTS_H__

#include "qosa_def.h"

#define CX_TTS_ES8311_I2C_ADDR  0x18
#define CX_TTS_TEST_TEXT        "TTS测试成功"
#define CX_TTS_TEST_TASK_STACK_SIZE  5 * 1024
#define CX_TTS_TEST_TASK_PRIO        QOSA_PRIORITY_NORMAL
#define CX_TTS_RESOURCE_PATH_MAX_LEN 256

// extern qosa_task_t g_unir_tts_demo_task;
extern qosa_msgq_t cx_tts_message_queue;

qosa_int32_t cx_tts_init(void);
qosa_bool_t cx_tts_is_ready(void);
void cx_tts_invalidate(void);
/* 3V3 轨掉过电(codec/功放复位)后强制重建音频链路, 带有限重试 */
qosa_int32_t cx_tts_reinit(void);
/* 1: 3V3 当前正被"播报"临时占用(播完还要空闲 3s 才回断), 定位/断电流程需避让 */
int cx_tts_power_holding(void);

qosa_int32_t cx_tts_play_text(const char *text);

void cx_tts_deinit(void);

int cx_tts_task_init(void);

#endif