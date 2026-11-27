#ifndef __CX_UWB_CONTROL_H_
#define __CX_UWB_CONTROL_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "qosa_def.h"

/*===========================================================================
 * UWB (V7) 模块业务驱动: 串口命令表 + 回包解析 + 模块上下电/初始化
 * 从 cx_tracker_app_new_g2 迁移, 由 ql_* 接口改写为 qosa_* 接口
  ===========================================================================*/

typedef enum
{
    UWB_GET_VER = 0,
    UWB_EN_UART,
    UWB_CONNECT_MSG,
    UWB_DISCONNECT_MSG,
    UWB_CBD_ID_FORCE,
    UWB_CBD_HC_FORCE,
    UWB_OUT_EN_MSG,
    UWB_PARSE_MSG,
    UWB_BAT_MSG
} uwb_command_e;

/* UWB 状态量 */
extern int  cx_g_uwb_connect_flag;      /* 1: 收到有效定位(#POS x>0) */
extern int  cx_g_uwb_pos_time;          /* 最近一次有效定位的时间戳 */
extern int  cx_g_uwb_ver_time;          /* 最近一次收到 VER 回包的时间戳 */
extern char cx_g_uwb_version[128];      /* 模块版本串: sn=.. hw=.. cbid=.. fw=.. */

/* 1: 正在做 UWB OTA(DFU), 控制任务暂停读写 EXT 串口, 避免与升级抢串口 */
extern volatile int cx_g_uwb_ota_busy;

extern int  uwb_get_connect_state(void);
extern int  set_uwb_command(uwb_command_e c);
extern int  cx_uwb_control_process(void);
extern int  cx_uwb_uart_read(char *data, int read_len);

extern void cx_uwb_uart_init(void);
extern void cx_uwb_reset_init(void);
extern void cx_uwb_set_power(int on);
/* 3V3 轨(VDD_3V3_EN)当前是否已上电 */
extern int  cx_uwb_power_is_on(void);
extern void cx_uwb_request_reinit(void);
/* 3V3 轨刚由外部恢复(退出静默)时使用: 模块已随轨重新上电, 只需等启动并重建串口,
   不再做一次上下电 —— 同一轨上的音频 codec 不能被二次复位 */
extern void cx_uwb_request_reinit_after_power_on(void);
extern void cx_uwb_task_init(void);

#ifdef __cplusplus
}
#endif

#endif /* __CX_UWB_CONTROL_H_ */
