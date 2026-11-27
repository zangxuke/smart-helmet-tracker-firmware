#include "qosa_def.h"
#include "cx_system.h"
#include "cx_uart.h"
#include "cx_quence_msg.h"
#include "cx_aud_upload_task.h"
#include "cx_nand_audio.h"

/* Flash 余量紧张, 关闭本模块调试日志; 调试时改为 1 */
#if 0
    #define APP_DEBUG(fmt, ...) mprintf("[AUPL]" fmt "\r\n", ##__VA_ARGS__)
#else
    #define APP_DEBUG(FORMAT,...)
#endif

qosa_msgq_t cx_aud_upload_queue = QOSA_NULL;
static qosa_task_t g_cx_aud_upload_task = QOSA_NULL;

static void cx_aud_upload_process(void *arg)
{
    cx_event_t msg;

    qosa_task_sleep_ms(2000);
    APP_DEBUG("Audio Upload Task started.");

    /* 初始化 NAND 录音存储 */
    cx_nand_aud_init();

    while (true) {
        qosa_msgq_wait(cx_aud_upload_queue, (qosa_uint8_t *)&msg, sizeof(cx_event_t), QOSA_WAIT_FOREVER);

        switch (msg.id) {
        case MSG_IOT_TASK_NAND_FILE_INIT:
            APP_DEBUG("NAND file init");
            cx_nand_aud_init();
            break;

        case MSG_IOT_TASK_SEND_OLD_AUD:
            APP_DEBUG("Upload audio from NAND");
            /* 诊断打印: 确认消息已到达上传任务 (排查后移除) */
            mprintf("[AUPL] trig\r\n");
            {
                int ur = cx_nand_aud_upload();
                mprintf("[AUPL] ret=%d\r\n", ur);
            }
            break;

        case MSG_IOT_TASK_DELETE_OLD_AUD:
            APP_DEBUG("Delete old audio (not implemented)");
            break;

        case MSG_IOT_TASK_AUD_ABORT_CLEAR:
            /* 串口 $$audabort 已置中止标志; 若上传正在本任务中运行,
               消息会在上传循环退出后才被处理, 顺序天然正确 */
            cx_nand_aud_clear_all();
            break;

        case MSG_IOT_TASK_NAND_SAVE:
            APP_DEBUG("NAND save, buf=%u, len=%u", msg.param1, msg.param2);
            break;

        default:
            APP_DEBUG("Unknown msg: 0x%x", msg.id);
            break;
        }
        qosa_task_sleep_ms(1);
    }
}

int cx_aud_upload_task_init(void)
{
    int err = QOSA_OK;

    APP_DEBUG("Audio Upload Task init");

    err = qosa_msgq_create(&cx_aud_upload_queue, sizeof(cx_event_t), 8);
    if (err != QOSA_OK) {
        APP_DEBUG("Failed to create aud_upload queue. Error: 0x%x", err);
        return err;
    }

    if (g_cx_aud_upload_task == QOSA_NULL) {
        err = qosa_task_create(
            &g_cx_aud_upload_task,
            CONFIG_CX_AUD_UPLOAD_TASK_STACK_SIZE,
            CX_AUD_UPLOAD_TASK_PRIO,
            "cx_aud_upload_task",
            cx_aud_upload_process,
            QOSA_NULL, 1
        );
        if (err != QOSA_OK) {
            APP_DEBUG("Failed to create aud_upload task. Error: 0x%x", err);
            return err;
        }
    }
    return QOSA_OK;
}
