#ifndef CX_MAIN_H
#define CX_MAIN_H

#include "qosa_sys.h"

#ifdef __cplusplus
extern "C" {
#endif


#define CX_NAND_FLASH_ENABLE        0
/*========================================================================
 *  Variable Definition
 *========================================================================*/

extern qosa_task_t cx_main_task_handle;
extern qosa_msgq_t cx_main_queue;

/*========================================================================
 *  function Definition
 *========================================================================*/
extern void gnssdata_timer_stop();
extern void gnssdata_timer_start(qosa_uint32_t sys_second);
/* 按当前参数重挂主上报定时器(Interval / 充电时更短的 charger_bat_i)。
   参数下发后必须调用它, 否则新周期不会生效 */
extern void cx_main_timer_restart(void);
extern void btdata_timer_start(qosa_uint32_t ms);
extern void btdata_timer_stop();
extern void sensordata_timer_stop();
extern void sensordata_timer_start(qosa_uint32_t sys_second);

extern qosa_uint32_t get_timer_value(qosa_uint32_t value);

extern qosa_uint32_t cx_g_silent_flag;
extern int updategrade_flag;

/* 静默↔睡眠联动: allow=1 允许 LPM 睡眠, allow=0 保持清醒 */
extern void cx_lpm_set_allow_sleep(int allow);

/* 静默态 LTE 射频开关(cfun0/cfun1):
   静默时关射频省掉寻呼周期脉冲; 需要联网时开联网窗口, 到期自动关回;
   退出静默必须调 cx_lte_radio_on() 恢复, 否则无法注网/重连 */
/* 静默态射频联网窗口(秒): 进入静默留给静默报警 / 静默周期上报留给定位+上报。
   进入窗口取 5s: 静默报警在工作态 MQTT 已连的情况下 1s 内就能发出去, 5s 够用;
   目标是把"进静默 -> cfun0 关射频"这段 0~50mA/平均 10mA 的区间压到 5s。
   注意: 倒计时仍由 30s 的 sensor tick 驱动, 但 window_open 会另挂一个
   秒级单次定时器(cx_lte_win_timeout_cb)兜底, 保证到点准关, 不等 tick。 */
#define CX_LTE_ENTER_WINDOW_S   5
/* 静默态周期上报窗口(秒): 只作"发布失败"时的兜底上限。
   静默上报一轮要装下: cfun1 + 注网 + MQTT 建链(约13s) + 定位 + 发布,
   而定位前还要先把 3V3 轨(GNSS LDO 使能)拉起来做冷启动 —— 实测 25~40s。
   故窗口给 90s: 0.4s 上电 + 45s 定位 + 12s 等建链 + 发布 ≈ 58s, 仍有余量。
   注意正常路径由 cx_lte_report_done() 在"发布成功"后把剩余窗口压到 5s,
   所以放宽窗口不会增加稳态占空比, 只有失败时才多等一会儿。 */
#define CX_LTE_REPORT_WINDOW_S  90
/* 静默态按需定位的最长等待(秒)。
   静默时 GNSS 是彻底断电的(3V3 轨断), 每轮都是真冷启动, 出解普遍要 20~40s;
   给 3/10/20s 等于每轮都空跑 —— 这就是"设备无定位/上报没有经纬度"的直接原因。
   45s 与上面的 90s 窗口配套: 45s 定位 + 12s 等建链 + 5s 收窗 < 90s。 */
#define CX_SILENT_FIX_TIMEOUT_S 45
/* 静默态 sensor 轮询周期(秒): 全局唯一定义, 射频窗口倒计时按它换算步长。
   5s = 运动后最迟 5s 内退出静默(与工作态 silent_interval 一致)。
   曾为省电拉到 30s, 但代价是运动唤醒最长滞后 30s, 且静默判定累加步长
   (silent_interval=5) 与真实周期 30s 不符, 使 silent_timeout 实际被放大 6 倍
   (配 60s 要 360s 才进静默)。改回 5s 同时修正了这个记账偏差。 */
#define CX_SENSOR_SILENT_PERIOD_S   5
extern void cx_lte_radio_off(void);
extern void cx_lte_radio_on(void);
extern void cx_lte_window_open(qosa_uint32_t sec);
extern void cx_lte_window_close(void);
extern void cx_lte_pending_report_set(void);
extern int  cx_lte_rf_is_on(void);
/* 静默态联网窗口是否开着(本模块自维护计数, 不受 cfun 下发结果影响) */
extern int  cx_lte_window_active(void);
/* 静默上报完成: 定位包真发出去后调用, 把剩余窗口压到 5s 后准点收窗关射频 */
extern void cx_lte_report_done(void);

#ifdef __cplusplus
} /*"C" */
#endif

#endif /* CX_MAIN_H */

