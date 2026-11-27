/*================================================================
  Copyright (c) 2021, Quectel Wireless Solutions Co., Ltd. All rights reserved.
  Quectel Wireless Solutions Proprietary and Confidential.
=================================================================*/

/*=================================================================
          EDIT HISTORY FOR MODULE
This section contains comments describing changes made to the module.
Notice that changes are listed in reverse chronological order.
WHEN      WHO    WHAT, WHERE, WHY
------------   -------   -------------------------------------------------------------------------------
=================================================================*/
/*===========================================================================
 * include files
 ===========================================================================*/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
//#include "app_cmsis_os2.h"    // 删除CMSIS头文件
#include "qosa_sys.h"
#include "qosa_log.h"
#include "qosa_usb.h"
#include "qosa_power.h"
#include "qosa_virtual_file.h"
#include "qosa_gpio.h"
#include "qosa_sim.h"
//#include "ql_usb.h"
#ifdef QOSA_LPM_SUPPORT
#include "qosa_lpm.h"
#include "qosa_event_notify.h"
#endif
#include "qosa_dev1.h"      /* 静默态射频开关: qosa_dev_set_cfun (cfun0/cfun1) */
#include "cx_system.h"
#include "cx_uart.h"
#include "cx_net_data_task.h"
#include "cx_flash.h"
#include "cx_cw2015.h"
#include "cx_datacall.h"
#include "cx_quence_msg.h"
#include "cx_fota_task.h"
#include "cx_main.h"
#include "cx_gpio.h"
#include "cx_uwb_control.h"
#include "cx_protocol_json.h"
#include "cx_mqtt_task.h"
#include "cx_ntrip_task.h"
#include "cx_nmea_task.h"
#include "cx_gps.h"
#include "cx_auto_config.h"
#include "cx_pwrkey.h"
#include "cx_tts.h"
#include "cx_key_task.h"
#include "cx_led_task.h"
#include "cx_silent.h"
#include "cx_audio_task.h"
#include "cx_aud_upload_task.h"
#include "cx_spinand.h"
#include "w25n01gv.h"
#include "qosa_uart.h"
#include "user_mqtt.h"
#include "sensor.h"
// #include "tts_demo.h"
/*===========================================================================
 *Definition
 ===========================================================================*/
#define CX_UART_TASK_STACK_SIZE             4096
//修改任务优先级
#define CX_UART_TASK_PRIO                   QOSA_PRIORITY_NORMAL
#define CX_UART_TASK_EVENT_CNT              5
#define CX_TTS_BOOT_TEST_ENABLE             1
/* MQTT断链重连巡检周期(移植 new_g2 cx_lte_task.c):
   复用传感器定时器分频驱动, 不额外创建 qosa 定时器 */
#define CX_MQTT_RECONNECT_PERIOD_S      60
#define CX_MQTT_RECONNECT_WORK_DEF_S    120
#define CX_MQTT_RECONNECT_SILENT_DEF_S  600
#define CX_MQTT_SIM_RETRY_S             600   /* SIM 非 READY 时的强制注网重试周期 */
/* 静默态射频联网窗口长度见 cx_main.h: CX_LTE_ENTER_WINDOW_S / CX_LTE_REPORT_WINDOW_S */
static void mqtt_reconnect_check(void *ctx);
#ifdef QOSA_LPM_SUPPORT
#define CX_LPM_DELAY_TIME_MS                2000
#endif
/*===========================================================================
 * Variate
 ===========================================================================*/
qosa_task_t cx_main_task_handle = QOSA_NULL;
qosa_msgq_t cx_main_queue = QOSA_NULL;
//osTimerId_t bt_timer = NULL;
//osTimerId_t cx_sensor_timer = NULL;
//osTimerId_t cx_main_timer = NULL;   // 定时器句柄
qosa_timer_t bt_timer = QOSA_NULL;
qosa_timer_t cx_sensor_timer = QOSA_NULL;
qosa_timer_t cx_main_timer = QOSA_NULL;   // qosa定时器句柄
qosa_timer_t cx_mqttreconnect_timer = QOSA_NULL;   // qosa定时器句柄


qosa_uint32_t cx_g_silent_flag = 0;   // 1 silent, 0 work
int updategrade_flag = 0;   // 0 no update, 1 update
static int send_data_cnt = 0;         // 静默模式上报周期累计计数 (silent_bat_i)
static int send_7_19_flag = 0;        // 每天7点/19点固定上报单次标志 (send_77_sw)

#ifdef QOSA_LPM_SUPPORT
static qosa_lpm_config_t g_cx_lpm_config = {0};
static qosa_handle       cx_lpm_handle = QOSA_NULL;
#endif
/*===========================================================================
 * Functions
 ===========================================================================*/
/**
 * @brief UART GPIO 线程任务函数
 *
 * 该函数作为 UART GPIO 处理的核心任务线程，负责初始化和运行事件循环
 * 主要功能包括:
 * - 任务初始化延时，确保系统稳定启动
 * - 等待并处理来自消息队列的事件
 * - 根据事件 ID 进行相应的事件分发处理
 *
 * @param param 线程参数指针 (未使用)
 *
 * @return 无返回值 (void 类型线程函数)
 */
/* 静默↔睡眠联动: allow=1 允许进入 LPM 睡眠(vote_enable), allow=0 保持清醒(vote_disable) */
void cx_lpm_set_allow_sleep(int allow)
{
#ifdef QOSA_LPM_SUPPORT
    if (systemset.sleep_dis) {
        allow = 0;      /* 平台下发"禁止休眠"时强制保持清醒(此前该参数未生效) */
    }
    if (cx_lpm_handle == QOSA_NULL) {
        return;
    }
    if (allow) {
        qosa_lpm_app_vote_enable(cx_lpm_handle);
    } else {
        qosa_lpm_app_vote_disable(cx_lpm_handle);
    }
    /* ★ 平台在 LPM 投票变化时会重配唤醒域 pad, 把按键 pad 的中断使能清掉 ——
       现场"重启后一段时间按键还能播报, 之后按了没反应(paho 仍有数据)"就是这个:
       开机播报/静默进出/每次放音的 vote 切换都会清一次, 而重挂只写在"静默进出"
       两处, 其它路径没人补。这里在唯一的投票入口统一补挂, 覆盖所有路径。
       代价几毫秒, 且 mount 内部先 deinit 再 init, 可重复调用。 */
    cx_key_wakeup_pin_mount();
#else
    (void)allow;
#endif
}

static void cx_uart_gpio_thread(void *param) {
    mprintf("CX_MAIN_TASK_INIT_ENTER\r\n");
    cx_event_t event_msg = {0};
    int err = QOSA_OK;
    cx_uart_log("cx_uart_gpio_thread");

#ifdef QOSA_LPM_SUPPORT
    // 初始化低功耗模块
    qosa_lpm_app_vote_new_handle("cx_main", &cx_lpm_handle);

    qosa_memset(&g_cx_lpm_config, 0, sizeof(qosa_lpm_config_t));
    g_cx_lpm_config.lpm_mode = QOSA_LPM_MODE_ENABLE;
    g_cx_lpm_config.delay_time = CX_LPM_DELAY_TIME_MS;
    g_cx_lpm_config.dtr_en = QOSA_LPM_DTR_DISABLE;
    g_cx_lpm_config.uart_en = QOSA_LPM_UART_DISABLE;
    /* 对齐 800K/800M 的 ql_autosleep_enable_ex(1,5,5):
       开 RRC 快速释放, 无数据交互 5s 后释放 RRC 进入休眠; 异常时 5 分钟后重试。
       no_data_time 单位秒(1~50); retry_time 单位秒(合法范围 60~36000),
       800K 的 punish_time=5 分钟换算为 300 秒 —— 原先填 5 低于最小值 60,
       导致 qosa_lpm_config_set 整体校验失败, RRC 快释放根本没生效 */
    g_cx_lpm_config.rfr_enable = QOSA_TRUE;
    g_cx_lpm_config.no_data_time = 5;
    g_cx_lpm_config.retry_time = 300;

    err = qosa_lpm_config_set(&g_cx_lpm_config);
    if (err != QOSA_LPM_ERR_OK) {
        mprintf("LPM config set failed, err=%d", err);
    }else{
        mprintf("LPM mode enabled successfully");
    }
    /* 回读确认配置真正生效(retry_time 等非法值会导致 set 整体失败,
       仅看 set 的 err 不够直观), 便于判断是否已进入 RRC 快释放 */
    {
        qosa_lpm_config_t lpm_chk;
        qosa_lpm_config_get(&lpm_chk);
        mprintf("LPM cfg: mode=%d delay=%d rfr=%d nodata=%d retry=%d",
                lpm_chk.lpm_mode, lpm_chk.delay_time, lpm_chk.rfr_enable,
                lpm_chk.no_data_time, lpm_chk.retry_time);
    }

    /* 开机即允许休眠(对齐 new_g2 的 ql_autosleep_enable(QL_ALLOW_SLEEP));
       原实现在非静默态 vote_disable, 模组空闲时停在 ~27mA, 永远进不了 sleep。
       静默/退出静默仍由 cx_set_board_workrun() 切换投票 */
    cx_lpm_set_allow_sleep(1);
#endif
    /* 开机自愈: cx_app_init() 里先挂载按键唤醒 pad(第 590 行), 之后才在
       本任务执行 LPM 初始化(qosa_lpm_config_set)/开机收尾(第二次 cx_gpio_init
       及 AON 上电), 这些会覆盖掉刚注册的唤醒 pad 配置, 表现为"挂载返回成功
       但按键边沿进不了中断"——仅电池冷启(无 USB)时复现, 带 USB 起动因时序
       不同不触发. 串口 $$keyreinit 手动重挂可恢复, 故此处在开机初始化全部
       收尾后延迟重挂一次, 等效于 $$keyreinit, 保证 SOS/回放/录音键中断有效 */
    qosa_task_sleep_ms(2000);
    cx_key_wakeup_pin_mount();
    // 主事件循环，持续等待并处理消息队列的事件
    while(1) {

        // 阻塞等待消息队列的事件消息
        qosa_msgq_wait(cx_main_queue, (qosa_uint8_t *)&event_msg, sizeof(cx_event_t), QOSA_WAIT_FOREVER);

        // 根据事件 ID 进行事件分发处理
        switch(event_msg.id) {
            case MSG_IOT_TASK_MAIN_SENSEOR:
                /* 软件路径(对齐 new_g2): 每 silent_interval 秒读一次加速度,
                   三轴持续 silent_offset 内不越界累计超过 silent_timeout 秒 → 进入静默 */
                cx_check_device_silent(systemset.silent_interval);
                //cx_get_silent_value();  /* 硬件路径: 依赖 INT1 映射 no-motion, 当前 INT_MAP_2=0x00 未映射, 不可用 */
                break;
            default:
            break;
        }
        qosa_task_sleep_ms(1);
    }
#ifdef QOSA_LPM_SUPPORT
    // 清理低功耗模式资源
    qosa_lpm_app_vote_del_handle(&cx_lpm_handle);

    g_cx_lpm_config.lpm_mode = QOSA_LPM_MODE_DISABLE;
    qosa_lpm_config_set(&g_cx_lpm_config);
    mprintf("LPM mode disabled");
#endif
    // 清理阶段：删除 UART GPIO 数据任务
    err = qosa_task_delete(cx_main_task_handle);
    if(err != QOSA_OK) {
        mprintf("task deleted failed");
    }
}
// 检查当前本地时间是否处于7点或19点窗口 (send_77_sw 固定上报用)
static int check_7_19_time(void) {
    // time(NULL) 为 UTC, 平台 localtime 无时区, 手动 +8h 转北京时间后用 gmtime 取小时
    time_t _time = time(NULL) + 8 * 3600;
    struct tm tm_now = {0};
    gmtime_r(&_time, &tm_now);
    // mprintf("[7_19] now=%04d-%02d-%02d %02d:%02d:%02d wday=%d hour=%d\r\n",
    //         tm_now.tm_year + 1900, tm_now.tm_mon + 1, tm_now.tm_mday,
    //         tm_now.tm_hour, tm_now.tm_min, tm_now.tm_sec,
    //         tm_now.tm_wday, tm_now.tm_hour);
    if ((tm_now.tm_hour == 7) || (tm_now.tm_hour == 19)) {
        // mprintf("[7_19] in window\r\n");
        return 1;
    }
    return 0;
}
/* ===================== 静默态 LTE 射频开关 (cfun0 / cfun1) =====================
 * 目的: 静默时直接关掉 LTE 射频, 消除寻呼(默认 DRX ~0.64s)反复唤醒带来的
 *       50mA 周期脉冲; 需要联网时(静默报警 / 静默周期上报)开一个联网窗口,
 *       窗口到期自动关回去; 退出静默立即恢复 cfun1 并重建 MQTT, 业务不受影响。
 * 说明: qosa_dev_set_cfun 是异步接口, 这里不做阻塞等待, 只用标志防重复下发。 */
static volatile int s_lte_rf_off = 0;    /* 1 = 已下发 cfun0(射频关) */
static volatile int s_lte_win_s  = 0;    /* >0 = 联网窗口剩余秒数 */
/* 联网窗口的秒级单次定时器: 窗口开多久就定时多久, 到点准关射频。
   原有倒计时只挂在 30s 的 sensor tick 上, 5s 的窗口要等下一个 tick 才生效(实际 30s)。
   创建失败时为 QOSA_NULL, 退化回 tick 倒减, 不影响功能。 */
static qosa_timer_t s_lte_win_timer = QOSA_NULL;

/* 窗口到点的兜底关闭: 只处理静默态, 退出静默后由 cx_lte_window_close 停掉本定时器 */
static void cx_lte_win_timeout_cb(void *ctx)
{
    (void)ctx;
    s_lte_win_s = 0;
    if (!cx_g_silent_flag) {
        return;
    }
    cx_lte_radio_off();              /* 已关则直接返回, 重复调用无副作用 */
}

static void cx_lte_cfun_cb(void *ctx, void *argv)
{
    qosa_dev_general_cnf_t *cnf = (qosa_dev_general_cnf_t *)argv;
    mprintf("[LTE] cfun cnf err:%d\r\n", cnf ? (int)cnf->err_code : -1);
}

/* 当前射频是否处于开启态(供 MQTT 巡检判断要不要发重连) */
int cx_lte_rf_is_on(void)
{
    return (s_lte_rf_off == 0) ? 1 : 0;
}

/* 关射频: 静默稳态使用, 重复调用无副作用。
   cfun0 会强制断链, 必须先把 MQTT 会话状态复位成 GPRS_INIT(非阻塞),
   否则 user_mqtt_clint_sta 会停留在"假在线", 窗口打开后不会重建连接。 */
void cx_lte_radio_off(void)
{
    if (s_lte_rf_off) {
        return;
    }
    s_lte_rf_off = 1;
    cx_mqtt_reset_session();
    {
        qosa_dev1_error_e ret = qosa_dev_set_cfun(CX_SIM_IDX, QOSA_DEV_FUNC_0, cx_lte_cfun_cb, QOSA_NULL);
        mprintf("[LTE] cfun0: RF off (silent) ret:%d\r\n", (int)ret);
    }
}

/* 开射频: 退出静默 / 联网窗口使用 */
void cx_lte_radio_on(void)
{
    if (!s_lte_rf_off) {
        return;
    }
    s_lte_rf_off = 0;
    {
        qosa_dev1_error_e ret = qosa_dev_set_cfun(CX_SIM_IDX, QOSA_DEV_FUNC_1, cx_lte_cfun_cb, QOSA_NULL);
        mprintf("[LTE] cfun1: RF on ret:%d\r\n", (int)ret);
    }
}

/* 静默态联网窗口: 保证本次静默报警/周期上报有网可用。
   射频原本关着时立即 cfun1 并触发 MQTT 重建(Mqtt_InitConnect_Start 内部会一直重试
   到连上, 所以不需要每个 tick 再催), 窗口到期由秒级定时器/tick 关回 cfun0。 */
void cx_lte_window_open(qosa_uint32_t sec)
{
    s_lte_win_s = (int)sec;
    /* 准点到期: 停掉上一次的窗口, 按新时长重挂单次定时器 */
    if (s_lte_win_timer != QOSA_NULL) {
        qosa_timer_stop(s_lte_win_timer);
        if (sec > 0) {
            qosa_timer_start(s_lte_win_timer, sec * 1000, QOSA_FALSE);
        }
    }
    if (s_lte_rf_off) {
        mprintf("[LTE] window open %ds: cfun1 + reconnect\r\n", (int)sec);
        cx_lte_radio_on();
        SendMsg2MainForMqttStart();
    }
}

/* 关窗口(退出静默时调用): 清计数并撤销未到期的定时器, 恢复常开 */
void cx_lte_window_close(void)
{
    s_lte_win_s = 0;
    if (s_lte_win_timer != QOSA_NULL) {
        qosa_timer_stop(s_lte_win_timer);
    }
}

/* 静默周期上报完成: 定位包已经真发出去了, 不必再空等满 CX_LTE_REPORT_WINDOW_S。
   做法与 2mA 那版一致 —— 把剩余窗口压到 5s 并重挂单次定时器, 5s 后准点 cfun0。
   由 MqttPubUserSensorData() 在 publish 成功后调用:
   放在发布函数里而不是调用方, 避免"未连上直接返回"被误判成发完而丢掉本轮上报。 */
void cx_lte_report_done(void)
{
    if (!cx_g_silent_flag) {
        return;                        /* 工作态射频常开, 与窗口无关 */
    }
    if (s_lte_win_s <= 0) {
        return;                        /* 本轮没开窗口(射频本来就关着) */
    }
    if (s_lte_win_timer != QOSA_NULL) {
        qosa_timer_stop(s_lte_win_timer);
        s_lte_win_s = 5;
        qosa_timer_start(s_lte_win_timer, 5 * 1000, QOSA_FALSE);
        mprintf("[LTE] report done: close window in 5s\r\n");
    } else {
        s_lte_win_s = 5;               /* 定时器不可用: 交给 tick 倒减兜底 */
    }
}

/* 静默态联网窗口是否还开着。
   这是本模块自己维护的计数, 不受 cfun 下发结果影响, 比 cx_lte_rf_is_on()
   可靠 —— 后者只反映"我们发过什么命令", 一旦有路径绕过 cx_lte_radio_on()
   直接下发 cfun1, 它就会失真。
   用途: 静默态判断"此刻该不该让 MQTT 建链", 只认窗口, 不认射频标志。 */
int cx_lte_window_active(void)
{
    return (s_lte_win_s > 0) ? 1 : 0;
}

/* 退出静默时挂一个"待补报"标志: 此刻 cfun1 刚下发、MQTT 还在重连,
   立即上报会被 send 函数按未连接丢弃; 等连上后在 tick 里补发一次。 */
static int s_pending_report = 0;

void cx_lte_pending_report_set(void)
{
    s_pending_report = 1;
}

/* 由传感器定时器驱动(工作态5s / 静默态30s): 窗口倒计时, 到期关射频 */
static void cx_lte_rf_tick(int step_s)
{
    /* 静默结束的补报: MQTT 一旦连上就补发一次(工作态每 tick 检查) */
    if (s_pending_report && (user_mqtt_clint_sta == USER_MQTT_CLINT_OK)) {
        s_pending_report = 0;
        mprintf("[LTE] silent end: mqtt ok, send pending report\r\n");
        SendMsg2MqttForIotData();
    }

    if (!cx_g_silent_flag) {
        s_lte_win_s = 0;              /* 工作态: 窗口无意义, 射频保持常开 */
        return;
    }
    if (s_lte_win_s > 0) {
        s_lte_win_s -= step_s;
        if (s_lte_win_s > 0) {
            return;
        }
        s_lte_win_s = 0;
    }
    cx_lte_radio_off();               /* 已关则直接返回 */
}

/* 主定时器的实际上报周期(秒)。
   ★ 11.23 版"Mqtt 下发上报间隔 1/2/3/5/10s 但设备还是 ~8s 一次"有两个原因:
   1) 原实现把充电和放电写成互斥的两条分支 —— `charging==1` 时整段跳过 Interval,
      只走 charger_bat_i。而调测时必然插着 USB(既供电又出日志), 于是平台下发的
      上报间隔完全不起作用, 实际周期由 Flash 里的 charger_bat_i 决定(5~10s),
      再加上 3s 定位, 正好是现场看到的 ~8s;
   2) 定位是同步串在发布之前的, 3s(或 5s 轮询)会把周期量化成固定值。
   现在周期只由 Interval 决定; 充电时只允许用"更短"的 charger_bat_i(平台确实
   希望充电时更密), 不再另开一条上报路径。 */
static qosa_uint32_t cx_main_report_period(void)
{
    qosa_uint32_t iv = systemset.Interval ? systemset.Interval : 60;
    int charging = (g_cx_usb_connect == 1) ? 1 : 0;

    if ((!charging) && (systemset.chip_id == 0)) {
        charging = cx_5v_in_charging();
    }
    if (charging && (systemset.charger_bat_i >= 5) &&
        (systemset.charger_bat_i < iv)) {
        return systemset.charger_bat_i;
    }
    return iv;
}

/* 按当前参数重挂主定时器(参数下发/每次上报完成后调用, 不能在定时器回调里调) */
void cx_main_timer_restart(void)
{
    static qosa_uint32_t s_last_period = 0;
    qosa_uint32_t p = cx_main_report_period();

    gnssdata_timer_stop();
    gnssdata_timer_start(p);
    if (p != s_last_period) {
        s_last_period = p;
        mprintf("[PWR] report period %us (interval=%u charger=%u)\r\n",
                (unsigned)p, (unsigned)systemset.Interval,
                (unsigned)systemset.charger_bat_i);
    }
}

static void main_timer_callback(void *ctx) {
    /* 充电判定: USB VBUS 中断只在状态变化时回调, 且新硬件充电口(5V_IN)不一定走 VBUS,
       因此补充读 pin81 5V_IN 实时电平, 仅用于日志与周期选择 */
    int charging = (g_cx_usb_connect == 1) ? 1 : 0;
    if ((!charging) && (systemset.chip_id == 0)) {
        charging = cx_5v_in_charging();
    }
    {
        static int last_charging = -1;
        if (charging != last_charging) {
            last_charging = charging;
            mprintf("[PWR] charging=%d usb=%d\r\n", charging, g_cx_usb_connect);
        }
    }

    /* 唯一的周期上报入口: 静默态走 silent_bat_i 开窗+按需定位,
       工作态按 Interval 直接上报(工作态 GNSS 连续定位, 当前解随时可用)。
       不再有"充电时另一条上报路径" —— 那会让下发的上报间隔失效。 */
    if (cx_g_silent_flag) {
        // silent_bat_i/send_77_sw: 静默模式下的电量/定位上报控制
        // (silent_send_bat_interval >= 30) 或 (send_bat_fix7_7_onoff 开启) 时才上报
        if ((systemset.silent_send_bat_interval >= 30) ||
            (systemset.send_bat_fix7_7_onoff)) {
            send_data_cnt++;
            if ((qosa_uint32_t)(send_data_cnt * systemset.Interval) >=
                    systemset.silent_send_bat_interval) {
                // 达到静默上报间隔, 请求 GNSS 任务按需定位后再上报并清零计数
                send_data_cnt = 0;
                /* 静默态射频平时是关的: 先开联网窗口(cfun1+重连)再定位上报,
                   窗口到期由 cx_lte_rf_tick / cx_lte_report_done 关回 cfun0 */
                cx_lte_window_open(CX_LTE_REPORT_WINDOW_S);
                cx_gnss_request_on_demand_fix();
            } else if (check_7_19_time() == 1) {
                // 未到间隔但处于每天7点/19点窗口, 窗口内只补报一次
                if (send_7_19_flag == 0) {
                    send_7_19_flag = 1;
                    send_data_cnt = 0;
                    // mprintf("[7_19] send once\r\n");
                    cx_lte_window_open(CX_LTE_REPORT_WINDOW_S);
                    cx_gnss_request_on_demand_fix();
                }
            } else {
                send_7_19_flag = 0;
            }
        }
    } else {
        send_data_cnt = 0;
        send_7_19_flag = 0;
        /* 与旧应用一致: UWB 定位有效时暂停周期定位上报(BT 扫描随该上报路径一并暂停) */
        if (cx_g_uwb_connect_flag == 0) {
            cx_gnss_report_location();   /* 工作态: 当前解直接发, 不等定位 */
        }
    }
}
static void sensor_timer_callback(void *ctx) {
    static qosa_uint32_t mqtt_chk_s = 0;
    qosa_uint32_t period_s = systemset.silent_interval ? systemset.silent_interval : 5;

    SendMsg2mainForSensorData();

    /* 静默态射频管理: 联网窗口倒计时, 到期 cfun0 关射频(工作态直接跳过)。
       步长必须用定时器实际周期: 静默态被 cx_set_board_workrun 拉长成 30s,
       工作态是 silent_interval, 用错会导致窗口迟迟关不掉 */
    cx_lte_rf_tick((int)(cx_g_silent_flag ? CX_SENSOR_SILENT_PERIOD_S : period_s));

    /* MQTT断链重连巡检: 复用本定时器(周期 silent_interval 秒)分频到 60s.
       独立 qosa 定时器在本工程实测未执行到创建日志, 故改挂已确认在跑的传感器定时器 */
    mqtt_chk_s += period_s;
    if(mqtt_chk_s >= CX_MQTT_RECONNECT_PERIOD_S) {
        mqtt_chk_s = 0;
        mqtt_reconnect_check(QOSA_NULL);
    }
}

static void mqttreconnect_timer_callback(void *ctx) {
    static qosa_uint32_t mqtt_chk_s = 0;
    qosa_uint32_t period_s = 60;

    /* MQTT断链重连巡检: 复用本定时器(周期 silent_interval 秒)分频到 60s.
       独立 qosa 定时器在本工程实测未执行到创建日志, 故改挂已确认在跑的传感器定时器 */
    mqtt_chk_s += period_s;
    if(mqtt_chk_s >= systemset.work_reconnect_timeout) {
        mqtt_chk_s = 0;
        mqtt_reconnect_check(QOSA_NULL);
    }
}

static void cx_log_boot_cause(void) {
    qosa_boot_cause_e boot_cause = QOSA_BOOT_CAUSE_UNKNOWN;
    qosa_power_error_e ret = qosa_power_get_boot_cause(&boot_cause);
    if (ret == QOSA_POWER_SUCCESS) {
        mprintf("boot cause = %d", boot_cause);
    }else {
        mprintf("boot cause get failed ret = %d", ret);
    }
}
// ====================== GNSS定时器函数【修复UniRTOS qosa_timer原型】 ======================
int gnssdata_timer_create(void) {
    static int timer_count = 0;
    int ret = qosa_timer_create(&cx_main_timer, main_timer_callback, &timer_count);
    if(ret != QOSA_OK) {
        mprintf("Failed to create main timer\n");
        return QOSA_FALSE;
    }
    return QOSA_TRUE;
}
void gnssdata_timer_start(qosa_uint32_t sys_second) {
    mprintf("main timer start\n");
    // 第三个参数 QOSA_TRUE = 循环周期定时器，和原来CMSIS osTimerPeriodic行为一致
    qosa_timer_start(cx_main_timer, sys_second * 1000, QOSA_TRUE);
    return;
}
void gnssdata_timer_stop() {
    qosa_timer_stop(cx_main_timer);
    return;
}
// ====================== 传感器定时器函数【修复UniRTOS qosa_timer原型】 ======================
int sensordata_timer_create(void) {
    static int timer_count = 0;
    int ret = qosa_timer_create(&cx_sensor_timer, sensor_timer_callback, &timer_count);
    if(ret != QOSA_OK) {
        mprintf("Failed to create sensor timer\n");
        return QOSA_FALSE;
    }
    return QOSA_TRUE;
}
void sensordata_timer_start(qosa_uint32_t sys_second) {
    mprintf("sensor timer start\n");
    qosa_timer_start(cx_sensor_timer, sys_second * 1000, QOSA_TRUE);
    return;
}
void sensordata_timer_stop() {
    qosa_timer_stop(cx_sensor_timer);
    return;
}

int mqttreconnect_timer_create(void) {
    static int timer_count = 0;
    int ret = qosa_timer_create(&cx_mqttreconnect_timer, mqttreconnect_timer_callback, &timer_count);
    if(ret != QOSA_OK) {
        mprintf("Failed to create sensor timer\n");
        return QOSA_FALSE;
    }
    return QOSA_TRUE;
}
void mqttreconnect_timer_start(qosa_uint32_t sys_second) {
    mprintf("sensor timer start\n");
    qosa_timer_start(cx_mqttreconnect_timer, sys_second * 1000, QOSA_TRUE);
    return;
}
void mqttreconnect_timer_stop() {
    qosa_timer_stop(cx_mqttreconnect_timer);
    return;
}

#if FALSE
static void callback_bt_data_iot_timer(u32 argv) {
    if(updategrade_flag) return;

    if(cx_g_silent_flag == 0) {
        if(systemset.ble_power) {
            if(systemset.ble_play == 1) {
                cx_ble_sleep_set(1);
            }else {
                if(systemset.esp32_flag) {
                    SendMsg2MqttForStartBTScan();
                }
            }
        }else {
            cx_ble_sleep_set(0);
        }
    }
}
void btdata_timer_init(u32 ms) {
    // int ret = 0;
    // ret = ql_rtos_timer_create(&bt_timer);
    //bt_timer = osTimerNew(callback_bt_data_iot_timer, osTimerPeriodic, NULL, NULL);
    int ret = qosa_timer_create(&bt_timer, callback_bt_data_iot_timer, NULL);
    if(ret != QOSA_OK) {
        cx_uart_log("==========btdata timer create fail\r\n");
        return;
    }
    cx_uart_log("==========btdata timer create success\r\n");

    // ql_rtos_timer_start(bt_timer, ms,1, callback_bt_data_iot_timer, NULL);
    qosa_timer_start(bt_timer, ms, QOSA_TRUE);
}
#endif
void btdata_timer_start(qosa_uint32_t ms) {
    // ql_rtos_timer_start(bt_timer, ms,1, callback_bt_data_iot_timer, NULL);
    // osTimerStart(bt_timer, ms);
    return;
}
void btdata_timer_stop(void) {
    // ql_rtos_timer_stop(bt_timer);
    // osTimerStop(bt_timer);
    return;
}
// get timer value
qosa_uint32_t get_timer_value(qosa_uint32_t value) {
    if (value <= 0)
        return 60 * 30 * 1000;
    else if(value > 60 * 60 * 24)
        return  60 * 60 * 12 * 1000;
    else
        return value * 1000;
}

/* ====================== MQTT断链重连(移植 new_g2 cx_lte_task.c) ======================
 * 每 60s 检查一次: 工作态/静默态分别按 work_reconnect_timeout / silent_reconnect_timeout
 * 周期发起重连; 静默状态切换时立即重连一次 */

/* 网络状态判断(对齐 new_g2 cx_check_net_status): 1=允许重连 0=信号不足暂不重连 */
static qosa_int32_t cx_check_net_status(int silent_flag)
{
    qosa_sim_status_e sim_st = QOSA_SIM_STATUS_UNKNOWN;
    int csq;

    GetModuleData();                    /* 刷新 module_data.csq, 无服务小区时为 99 */
    csq = (int)module_data.csq;
    qosa_sim_read_status(0, &sim_st);
    mprintf("[MQTT] net check sim:%d csq:%d silent:%d\r\n", (int)sim_st, csq, silent_flag);

    if(csq == 99)
        return 1;                       /* 信号无效: 重新注网/建链 */

    if(sim_st != QOSA_SIM_STATUS_NOT_INSERTED)
    {
        if(silent_flag)
        {
            if(csq >= (int)systemset.min_csq_silent_reconnect)
                return 1;
        }
        else
        {
            if(csq >= (int)systemset.min_csq_work_reconnect)
                return 1;
        }
        return 0;
    }

    return 1;                           /* 无卡: 重新注网 */
}

static void mqtt_reconnect_check(void *ctx)
{
    static qosa_uint32_t time_cnt = 0;
    qosa_sim_status_e sim_st = QOSA_SIM_STATUS_UNKNOWN;
    qosa_uint32_t timeout;
    int reconnect_flag = 0;


    time_cnt += CX_MQTT_RECONNECT_PERIOD_S;

    /* 静默态射频已被 cfun0 关掉: 不做任何 modem 查询/重连(查询会阻塞, 重连必然失败),
       也不打印心跳, 静默期间保持完全安静; 等 cx_lte_window_open() 开射频并主动
       投递重连消息即可 */
    if(cx_g_silent_flag && (cx_lte_rf_is_on() == 0))
    {
        return;
    }

    /* 巡检心跳: 每 60s 一行, 用于确认定时器在跑以及当前会话/SIM 状态 */
    qosa_sim_read_status(0, &sim_st);
    mprintf("[MQTT] tick sta:%d sim:%d uwb:%d silent:%d\r\n",
            (int)user_mqtt_clint_sta, (int)sim_st,
            cx_g_uwb_connect_flag, (int)cx_g_silent_flag);

    if(user_mqtt_clint_sta == USER_MQTT_CLINT_OK)
    {
        return;                         /* 已连接, 无需重连 */
    }


    if((updategrade_flag == 0) && (cx_check_net_status((int)cx_g_silent_flag) != 0))
    {
        if(cx_g_silent_flag == 0)
        {
            timeout = systemset.work_reconnect_timeout ?
                      systemset.work_reconnect_timeout : CX_MQTT_RECONNECT_WORK_DEF_S;
            if((time_cnt % timeout) == 0)
                reconnect_flag = 1;
        }
        else
        {
            timeout = systemset.silent_reconnect_timeout ?
                      systemset.silent_reconnect_timeout : CX_MQTT_RECONNECT_SILENT_DEF_S;
            if((time_cnt % timeout) == 0)
                reconnect_flag = 1;
        }
    }

    if(reconnect_flag)
    {
        mprintf("[MQTT] reconnect request, silent:%d time_cnt:%d\r\n",
                (int)cx_g_silent_flag, (int)time_cnt);
        SendMsg2MainForMqttStart();
    }
}

int cx_main_task_init(void) {
    // mprintf("============================================================================\n");
    // mprintf("CX_MAIN_TASK_INIT_ENTER\t\tVERSION: 0.0.1\r\n");
    // mprintf("============================================================================\n");
    mprintf("MAIN_INIT enter");
    int err = QOSA_OK;
    qosa_task_sleep_ms(100);
    err = qosa_msgq_create(&cx_main_queue, sizeof(cx_event_t), 10);  // Optimized from 20 to 10
    if (err != QOSA_OK) {
        mprintf("qosa_msgq_create failed!!!!");
        return err;
    }
    gnssdata_timer_create();     /* 恢复正常工作模式: 周期上报定时器 */
    /* Interval=0 会让 qosa_timer_start(0ms) 变成非法周期(实测定时器不跑),
       从此再无周期上报; 这里与其它调用点一样做兜底 */
    gnssdata_timer_start(systemset.Interval ? systemset.Interval : 60);
    sensordata_timer_create();   /* 恢复静默检测: 传感器轮询定时器 (周期 silent_interval 秒) */
    /* ★ silent_interval=0 时该定时器不会运行 -> cx_check_device_silent() 永不被调用,
       设备既不会进静默也不会退出静默("感觉根本不进静默"的一种成因), 必须兜底 */
    sensordata_timer_start(systemset.silent_interval ? systemset.silent_interval : 5);

    mqttreconnect_timer_create();
    mqttreconnect_timer_start(60);

    /* 静默态联网窗口的秒级准点关闭定时器(单次, 由 cx_lte_window_open 启动)。
       创建失败不必中断启动: 窗口仍能靠 30s 的 sensor tick 倒减关掉, 只是粒度变粗 */
    {
        static int win_timer_count = 0;
        if (qosa_timer_create(&s_lte_win_timer, cx_lte_win_timeout_cb, &win_timer_count) != QOSA_OK) {
            s_lte_win_timer = QOSA_NULL;
            mprintf("[LTE] window timer create failed, fallback to tick\r\n");
        }
    }
    
    /* MQTT断链重连巡检由 sensor_timer_callback 每 60s 分频调用, 不再单独建定时器 */

    /* cx_spinand.c 为参考驱动(从未编译, 文件头注释注明仅供参考), 音频NAND实际走 w25n01gv;
       正常工作模式不调用 spinand, 原调用保留为注释:
    err = cx_spinand_init();
    if(err != QOSA_OK) {
        mprintf("cx_spinand_init failed return: 0x%x\n", err);
        return err;
    }
    mprintf("[SPI_NAND_INITIAL][%s,%d] spinand init success\r\n",(char*)__FUNCTION__,__LINE__);

    // 读取并打印 SPI NAND Flash ID，验证 Flash 是否正常工作
    qosa_uint8_t flash_id[3] = {0};
    err = cx_spinand_read_id(flash_id, flash_id + 1, flash_id + 2);
    if(err != QOSA_OK) {
        mprintf("cx_spinand_read_id failed return: 0x%x\n", err);
        return err;
    }
    mprintf("[SPI_NAND_INITIAL][%s,%d] flash id: %02x %02x %02x\r\n",(char*)__FUNCTION__,__LINE__, flash_id[0], flash_id[1], flash_id[2]);
    */

    // 初始化 W25N01GV SPI NAND (音频文件存储实际依赖)
    w25n01gv_init();
    mprintf("[SPI_NAND_INITIAL][%s,%d] w25n01gv init success\r\n",(char*)__FUNCTION__,__LINE__);
    qosa_task_sleep_ms(500);
    // w25n01gv_test();  /* 测试代码, 正常工作模式不执行 */
    // 初始化传感器 (静默检测依赖 BMA255, 必须初始化; 原功耗最小系统测试开关 SENSOR_H_MINIMAL_LPM_TEST 已停用)
    err = sensor_init();
    if (err != QOSA_OK) {
        mprintf("sensor_init failed return: 0x%x\n", err);
        return err;
    }
    mprintf("[SENSOR_INITIAL][%s,%d] sensor init success\r\n",(char*)__FUNCTION__,__LINE__);
    /* 新硬件 (chip_id==0): 初始化 CW2015 电量计 (软件 I2C, SCL=pin28/SDA=pin29) */
    if (systemset.chip_id == 0) { /* 新硬件: 恢复 CW2015 电量计初始化 */
        if (cx_cw2015_init() != CX_CW2015_OK) {
            mprintf("[CW2015_INITIAL][%s,%d] cx_cw2015_init failed\r\n",(char*)__FUNCTION__,__LINE__);
        } else {
            mprintf("[CW2015_INITIAL][%s,%d] cw2015 init success\r\n",(char*)__FUNCTION__,__LINE__);
        }
    }
#if defined(CX_SPINAND_H) && FALSE
    {
        qosa_uint8_t flash_id[3] = {0};
        qosa_uint8_t diff = 0;
        err = cx_spinand_read_id(flash_id, flash_id + 1, flash_id + 2);
        if(err != QOSA_OK) {
            mprintf("cx_spinand_read_id failed return: 0x%x\n", err);
            return err;
        }
        err = cx_spinand_block_erase(32);
        if(err != QOSA_OK) {
            mprintf("cx_spinand_block_erase failed return: 0x%x\n", err);
            return err;
        }
        qosa_task_sleep_ms(50);
        err = cx_spinand_page_read(0, 0, 32, flash_id);
        if(err != QOSA_OK) {
            mprintf("cx_spinand_page_read failed return: 0x%x\n", err);
            return err;
        }
        qosa_task_sleep_ms(50);
        mprintf("[SPI_NAND_TEST] flash id: %02x %02x %02x\r\n",(char*)__FUNCTION__,__LINE__, flash_id[0], flash_id[1], flash_id[2]);
    }
#endif
    // 测试 W25N01GV SPI NAND Flash 的读写功能，验证 Flash 是否正常工作
    // test_w25n01gv_rw();
    // 这个预处理语句可以控制测试代码是否编译进最终的固件，最后release的版本可以关闭使其不被编译进最终的固件
#if CX_NAND_FLASH_ENABLE_MINIMAL_LPM_TEST /* 功耗最小系统测试: W25 读写测试块 */
#define TEST_BUFFER_LEN 2048
    {
        // qosa_uint8_t tx_buf[TEST_BUFFER_LEN] = {0};
        // qosa_uint8_t rx_buf[TEST_BUFFER_LEN] = {0};
        qosa_uint8_t *tx_buf = NULL;
        qosa_uint8_t *rx_buf = NULL;
        qosa_uint8_t diff = 0;
        tx_buf = (qosa_uint8_t *)qosa_malloc(TEST_BUFFER_LEN * sizeof(qosa_uint8_t));
        if (!tx_buf) {
            mprintf("[W25N01GV_TEST] failed to allocate tx_buf\r\n");
            // return;
        }else {
            rx_buf = (qosa_uint8_t *)qosa_malloc(TEST_BUFFER_LEN * sizeof(qosa_uint8_t));
            if (!rx_buf) {
                mprintf("[W25N01GV_TEST] failed to allocate rx_buf\r\n");
                qosa_free(tx_buf);
            }
        }
        for (size_t i = 0; i < TEST_BUFFER_LEN; i++) {
            tx_buf[i] = (qosa_uint8_t)((0x20 + i) & 0xFF);
        }
        mprintf("[W25N01GV_TEST] begin rw test\r\n");
        mprintf("[W25N01GV_TEST] flash id: 0x%06x\r\n", (qosa_uint32_t)W25_ReadID());
        W25_power_up();
        // if (!W25_EraseBlock(32)) {
        //   mprintf("[W25N01GV_TEST] erase failed\r\n");
        // }else if (!W25_WriteData(tx_buf, 0, 32, TEST_BUFFER_LEN)) {
        //   mprintf("[W25N01GV_TEST] write failed\r\n");
        // }else if (!W25_ReadData(rx_buf, 0, 32, TEST_BUFFER_LEN)) {
        //   mprintf("[W25N01GV_TEST] read failed\r\n");
        // }else {
        //   for (size_t i = 0; i < TEST_BUFFER_LEN; i++) {
        //       if (tx_buf[i] != rx_buf[i]) {
        //           diff = 1;
        //           mprintf("[W25N01GV_TEST] mismatch idx=%d tx=0x%02x rx=0x%02x\r\n", i, tx_buf[i], rx_buf[i]);
        //           // break;
        //       }
        //   }
        //   if (!diff) {
        //       mprintf("[W25N01GV_TEST] rw test PASS\r\n");
        //   }
        // }
        bool err = W25_EraseBlock(32);
        if(!err) mprintf("[W25N01GV_TEST] erase failed\r\n");
        qosa_task_sleep_ms(50);
        for(size_t j = 0; j < 5; ++j) {
            err = W25_WriteData(tx_buf, 0, 32 + j, TEST_BUFFER_LEN);
            if(!err) mprintf("[W25N01GV_TEST] write failed\r\n");
            else mprintf("[W25N01GV_TEST] write page %d success\r\n", 32 + j);
            qosa_task_sleep_ms(50);
        }

        for(size_t j = 0; j < 5; ++j) {
            err = W25_ReadData(rx_buf, 0, 32 + j, TEST_BUFFER_LEN);
            if(!err) mprintf("[W25N01GV_TEST] read failed\r\n");
            else mprintf("[W25N01GV_TEST] read page %d success\r\n", 32 + j);
            qosa_task_sleep_ms(50);
            for (size_t i = 0; i < TEST_BUFFER_LEN; i++) {
                if (tx_buf[i] != rx_buf[i]) {
                    diff = 1;
                    mprintf("[W25N01GV_TEST] mismatch idx=%d tx=0x%02x rx=0x%02x\r\n", i, tx_buf[i], rx_buf[i]);
                    break;
                }
            }
            mprintf("[W25N01GV_TEST] page:%d rw test %s\r\n", 32 + j, diff ? "FAIL" : "PASS");
        }
        if (!diff) {
            mprintf("[W25N01GV_TEST] rw test PASS\r\n");
        }
        err = W25_EraseBlock(32);
        if(!err) mprintf("[W25N01GV_TEST] erase failed\r\n");
        qosa_task_sleep_ms(50);
        W25_power_down();
        qosa_free(tx_buf);
        qosa_free(rx_buf);
    }
#endif
    // 测试音频任务是否正常工作，验证音频相关功能是否正常
    // 录音功能已禁用：开机不再自动启动录音，避免录音流占用音频HAL影响TTS/播放通路
#if defined(CX_AUDIO_TASK_H) && FALSE
    qosa_task_sleep_ms(500);
    mprintf("[AUDIO_TASK_TEST][%s,%d] start audio task test\r\n",(char*)__FUNCTION__,__LINE__);
    extern qosa_uint32_t g_record_buf_size;
    mprintf("[CX_AUDIO][%s, %d]Record buffer size: %d\r\n", __FUNCTION__, __LINE__, g_record_buf_size);
    SendMsg2AudioForStartRecord(); // 启动录音
    qosa_task_sleep_ms(500);
#endif
    // 初始化电源键服务(目前有问题，这个初始化函数会在这里返回失败，后面需要修复这部分代码)
#ifdef CX_PWRKEY_H
    err = cx_pwrkey_service_init();
    if (err != QOSA_OK) {
        mprintf("[PWRKEY][%s,%d]cx_pwrkey_service_init failed return: 0x%x\n", \
                (char*)__FUNCTION__, __LINE__, err);
        return err;
    }
#endif
    // 创建主任务
    err = qosa_task_create(&cx_main_task_handle,
        CX_UART_TASK_STACK_SIZE,
        CX_UART_TASK_PRIO,
        "main_task",
        cx_uart_gpio_thread,
        QOSA_NULL);
    if (err != QOSA_OK) {
        mprintf("demo task created failed\n");
        return err;
    }

    // mprintf("[SENSOR][%s,%d] sensor init\r\n",(char*)__FUNCTION__,__LINE__);
    // err = sensor_init();
    // if (err != QOSA_OK) {
    //   mprintf("sensor_init failed return: 0x%x\n", err);
    //   return err;
    // }
    // mprintf("[SENSOR,%s,%d] sensor init success\r\n",(char*)__FUNCTION__,__LINE__);
    return err;
}
/**
 * @brief 应用程序初始化函数
 * 该函数负责初始化系统的各个模块，包括USB、UART、GPIO、日志、FOTA、MQTT等，
 * 并启动主要的任务线程。初始化过程包含适当的延时以保证各模块正确启动
 */
void cx_app_init(void) {
    /* Bring up USB first so Windows can enumerate the virtual COM (ACM0). */
    mprintf("===== MY CX_TRACKER_APP IS RUNNING =====\r\n");
    qosa_usb_init();
    qosa_task_sleep_ms(1000);
    cx_read_flash_params(&systemset);
    /* 开机参数自检: 这些值全部存在 Flash 且"刷固件不会覆盖"(只有 PARAM_VERSION
       变化才回默认), 现场很多怪异现象(不进静默/上报间隔无效/静默不寻星)其实都是
       上一次调测留下的参数。打一行出来, 省得反复猜 */
    mprintf("[CFG] Interval=%u silent_sw=%u silent_iv=%u silent_to=%u silent_bat=%u "
            "charger_bat=%u dev_type=%u gnss_en=%u rtk=%u sleep_dis=%u uwb_en=%u ver=0x%04x\r\n",
            (unsigned)systemset.Interval, (unsigned)systemset.silent_switch,
            (unsigned)systemset.silent_interval, (unsigned)systemset.silent_timeout,
            (unsigned)systemset.silent_send_bat_interval, (unsigned)systemset.charger_bat_i,
            (unsigned)systemset.device_type, (unsigned)systemset.gnss_enable,
            (unsigned)systemset.rtk_mode, (unsigned)systemset.sleep_dis,
            (unsigned)systemset.uwb_en, (unsigned)systemset.version);
    /* 配置陷阱提醒: 静默上报间隔比联网窗口还短时, 每轮都把窗口重挂成满值,
       窗口永远不关 -> 射频常开、平均电流一直几十 mA, 现场感觉"根本没进静默"。
       功耗调测期间 silent_bat_i 常被改成 30s, 这个提醒能省掉反复排查 */
    if (systemset.silent_switch && (systemset.silent_send_bat_interval < CX_LTE_REPORT_WINDOW_S)) {
        mprintf("[CFG][W] silent_bat_i=%us < window %ds: RF will stay ON in silent "
                "(set it back to 3600 for power save)\r\n",
                (unsigned)systemset.silent_send_bat_interval, CX_LTE_REPORT_WINDOW_S);
    }

    cx_key_task_init();
    qosa_task_sleep_ms(100);

    cx_led_task_init();
    qosa_task_sleep_ms(100);

    cx_usb_detect_init();
    qosa_task_sleep_ms(100);

    cx_uart_init();   /* 应用 UART(BLE/UWB 协议口) */
    cx_gpio_init();
    qosa_task_sleep_ms(1000);
    cx_uwb_task_init();
    qosa_task_sleep_ms(100);

    cx_log_boot_cause();
    qosa_task_sleep_ms(100);
    cx_uart_bitrate_check();
    qosa_task_sleep_ms(100);
    cx_fota_task_init();
    qosa_task_sleep_ms(100);

    cx_mqtt_task_init();
    qosa_task_sleep_ms(100);

    cx_net_data_task_init();
    qosa_task_sleep_ms(100);

    cx_ntrip_task_init();
    qosa_task_sleep_ms(100);
    cx_audio_task_init();        // 音频任务初始化(录音 HAL)
    qosa_task_sleep_ms(100);
    cx_aud_upload_task_init();   // 录音上传任务
    qosa_task_sleep_ms(100);
    cx_tts_task_init();          // TTS 播报任务(播报依赖此任务消费 MSG_IOT_TASK_TTS_AUDIO)
    qosa_task_sleep_ms(100);
    cx_nmea_task_init();
    qosa_task_sleep_ms(100);
    cx_builtin_gnss_init();      // 内置 GNSS
    SendMsg2MainForMqttStart();  // 启动 MQTT 连接
    cx_main_task_init();
    qosa_task_sleep_ms(100);
    cx_gpio_init();
    qosa_task_sleep_ms(100);
    /* 正常工作模式: VDD_3V3_EN 由 cx_gpio_init() 保持 HIGH(3V3 轨给音频 PA/codec、
       内置 GNSS LDO、UWB 供电), 功耗测试的拉低失能代码已移除 */
    mprintf("BOOT:cx_app_init end\r\n");
}
