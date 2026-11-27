#ifndef CX_AUD_UPLOAD_TASK_H
#define CX_AUD_UPLOAD_TASK_H

/* 启用音频上传任务, 使 cx_quence_msg.c 中的发送函数生效 */
#ifndef CX_AUD_UPLOAD_TASK
#define CX_AUD_UPLOAD_TASK
#endif

#include "qosa_sys.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CONFIG_CX_AUD_UPLOAD_TASK_STACK_SIZE  4096
#define CX_AUD_UPLOAD_TASK_PRIO              QOSA_PRIORITY_NORMAL

extern qosa_msgq_t cx_aud_upload_queue;

int cx_aud_upload_task_init(void);

#ifdef __cplusplus
}
#endif

#endif /* CX_AUD_UPLOAD_TASK_H */
