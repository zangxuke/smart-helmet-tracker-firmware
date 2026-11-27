#ifndef CX_AUDIO_TASK_H
#define CX_AUDIO_TASK_H

#include "qosa_sys.h"
#include "cx_audio.h"
#include "qcm_audio.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 2026-10-29: 录音任务内跑 AMR 编码 (libtwamr cod_amr 调用链局部数组大,
   实测 opencore 版在 4096 栈下一录音即重启, 疑栈溢出), 栈扩到 8KB */
#define CONFIG_CX_AUDIO_TASK_STACK_SIZE 8192
#define CX_AUDIO_TASK_PRIO                 QOSA_PRIORITY_HIGH /* AMR 编码实时性要求:
                                                    录音期间排空+编码若被 GNSS/MQTT 等
                                                    NORMAL 任务抢占, 乒乓积压→回调写不进
                                                    →FIFO 滞留→误判冻结 (2026-10-30) */
#define QCM_ES8311_I2C_ADDR                      0x18

extern qosa_msgq_t g_cx_audio_queue;

// void cx_audio_process(void *arg);
int cx_audio_task_init(void);

#ifdef __cplusplus
}
#endif

#endif /* CX_AUDIO_TASK_H */