/*===========================================================================
 * include files
 ===========================================================================*/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "qosa_sys.h"
#include "qosa_log.h"
#include "qosa_uart.h"
#include "qosa_gpio.h"
#include "qosa_pinctrl.h"

#include "cx_system.h"
#include "cx_uart.h"
#include "cx_auto_config.h"
#include "cx_gpio.h"
#include "cx_datacall.h"

#include "cx_main.h"
#include "cx_quence_msg.h"   /* SendMsg2MainForMqttStart: 退出静默后立即重建 MQTT */
#include "cx_ap3426.h"
#include "w25n01gv.h"
#include "cx_nand_audio.h"
#include "cx_gps.h"
#include "cx_tts.h"
#include "cx_uwb_control.h"

/* 方案A: 静默态把 sensor 轮询周期从 silent_interval(5s) 拉长到 30s,
   减少周期性唤醒, 给 LTE modem 连续睡眠窗口(RRC 释放 + LPM sleep)。
   代价: 运动唤醒检测延迟最多 30s(退出静默仍可靠, 只是响应变慢)
   该宏已统一到 cx_main.h (CX_SENSOR_SILENT_PERIOD_S), 供射频窗口倒计时共用 */

int cx_g_3v3_user_flag = 0;
_system_setings systemset;

void cx_load_defualt_cfg(int flag)
{
    //mprintf("\r\nLoadDefualtCfg:%d,sn:%s\r\n", flag, systemset.SN);
    if(flag == 0)
    {
        memset(&systemset,0,sizeof(_system_setings));
        systemset.snuser=0;
        sprintf((char*)systemset.SN,"FFFFFFFFF");
    }
    systemset.version = PARAM_VERSION;
    systemset.chip_id = 0;      // 硬件型号: 0=新硬件(按5V_IN检测充放电切换曲线) 1=老硬件(仅放电曲线)
    systemset.gnss_enable = 1;  // gnss enable
    systemset.device_type = 0;  // 0: pro (SOS长按3~15s告警生效) 1: basic (SOS长按告警失效)
    systemset.Interval = 300;   // gnss data send intverval, 默认5分钟上报一次
    systemset.ble_power = 1;    // ble scan switch
    systemset.ti = 5;           // ble send intverval

    systemset.fall_h  = 30;     // fall alarm init threshold, uint 0.1m
    systemset.fall_fs = 20;     // fall alarm init threshold, uint 0.1g
    systemset.fall_ac = 50;     // fall alarm init crash acceleration

    systemset.saveflag = 0x0A;
    systemset.fotaflag  =0;
    systemset.updateinfo=0;
    systemset.silent_interval=5;
    systemset.silent_offset=5;
    systemset.silent_switch=1;
    systemset.silent_timeout=60;    // 静止60秒进入静默 (下发下限60s, 原300s)
    
    sprintf(systemset.wf_mqtt_ip, "%s", cx_auto_config.host_name);
    systemset.wf_mqtt_port = cx_auto_config.port;
    sprintf(systemset.wf_mqtt_user, "%s", cx_auto_config.user_name);
    sprintf(systemset.wf_mqtt_pwd, "%s", cx_auto_config.password);

    sprintf(systemset.ntrip_ip, "203.0.113.10");
    systemset.ntrip_port = 8888;
    sprintf(systemset.ntrip_name, "rtk32-01");
    sprintf(systemset.ntrip_pwd, "123456");
    sprintf(systemset.ntrip_mount, "RTK32-11");
    systemset.rtk_mode = GNSS_NORMAL;
    systemset.com1_bitrate = 115200;
    systemset.com2_bitrate = 115200;
    systemset.com3_bitrate = 115200;
    systemset.aud_mic_gain = 4;     // ES8311 MIC PGA +24dB (0x16=0x24)
    systemset.audio_speed = 0;      // TTS语速默认取 cx_tts_speed_map 0号索引(正常语速)
    /* silent_bat_i: 静默模式下"开窗 + 定位 + 上报"的间隔。
       ★ 必须回到 1 小时: 功耗调测时这里被改成 30s, 而静默上报窗口是 90s,
       30s 一轮 = 窗口永远开着 -> 射频常开、平均电流一直几十 mA, 现场感觉
       "根本没进静默"就是这个。生产值 3600s, 待机占空比 <3%。 */
    systemset.silent_send_bat_interval = 3600;
    systemset.charger_bat_i = 3600;              // charger_bat_i: 充电时上报间隔1小时
    systemset.send_bat_fix7_7_onoff = 1;        // send_77_sw: 静默固定上报默认开
    systemset.uwb_i = 60;                       // uwb_i: UWB 模块电量上报间隔默认 60s (与旧应用一致)
    systemset.uwb_en = 1;                       // uwb_en: UWB 功能默认开启

    /* MQTT断链重连参数(对齐 new_g2 cx_sys.c): 工作/静默态重连周期与最小信号门限 */
    systemset.min_csq_work_reconnect = 10;
    systemset.min_csq_silent_reconnect = 13;
    systemset.min_csq_resend = 15;
    systemset.work_reconnect_timeout = 120;     // 工作态每 120s 尝试重连
    systemset.silent_reconnect_timeout = 600;   // 静默态每 600s 尝试重连

}

/* 静默↔睡眠↔外设电源联动: 按 cx_g_silent_flag 应用板级工作状态
 * 静默: AP3426 standby + NAND 掉电 + GNSS 转按需 + 允许 LPM 睡眠
 * 非静默: 禁止睡眠 + 恢复 AP3426/NAND(重init) + GNSS 连续定位 */
void cx_set_board_workrun(void) {
    if (cx_g_silent_flag) {
        cx_ap3426_power(0);                       /* AP3426 I2C standby 软断电 */
        if (!cx_nand_aud_is_recording()) {        /* 无录音在途才断 NAND 电 */
            W25_power_down();                     /* NAND Flash 供电关闭 (GPIO37/Pin50 拉低) */
        } else {
            mprintf("[BOARD] recording active, keep NAND power on\r\n");
        }
        cx_gnss_set_on_demand(1);                 /* GNSS 转按需(内部 qcm_gnss_stop) */
        cx_tts_invalidate();                      /* 休眠将切 codec/功放, 使下次播报重新初始化 */
        /* 对齐 800M cx_set_power(0): 静默把能关的外设全关掉, 只留唤醒域 */
        cx_ble_sleep_set(0);                      /* BLE 睡眠(拉高 BLE_SLEEP), 退出静默按 ble_play 恢复 */
        cx_work_led_set(0, 0);                    /* 红/绿灯全灭(默认态), 静默期间不点灯 */
        /* 对齐 800M/800K: 进静默切断整条 3V3 轨(VDD_3V3_EN/GNSS_LDO_EN),
           该轨给 UWB / 内置 GNSS LDO / 音频 codec 供电 —— 这是待机从 20~50mA
           降到 ~1mA 的关键。有录音在途时保持供电(录音可能仍用该轨), 避免打断录音。
           注意: 播报/静默定位进行中也不能断, 等它们收尾时自己回断 */
        if (cx_nand_aud_is_recording()) {
            mprintf("[BOARD] recording active, keep 3V3 rail on\r\n");
        } else if (cx_tts_power_holding() || cx_gnss_power_busy()) {
            /* 正在播报 / 正在做静默按需定位: 这两件事都靠这条轨, 中途断电会
               把播报切断或让这一轮定位白跑, 等它们自己收尾时再回断 */
            mprintf("[BOARD] audio/gnss busy, keep 3V3 rail on\r\n");
        } else {
            cx_uwb_set_power(0);                  /* 拉低 VDD_3V3_EN, 断 3V3 轨 */
        }
        cx_lpm_set_allow_sleep(1);                /* 允许系统进入 LPM 睡眠 */
        /* 方案A: 静默态拉长 sensor 轮询周期, 减少 5s 周期唤醒挡住 modem 睡眠。
           先停再起确保 qosa 周期定时器按新周期重启; 唤醒 pad(按键)不受影响。 */
        sensordata_timer_stop();
        sensordata_timer_start(CX_SENSOR_SILENT_PERIOD_S);
        /* 静默报警(ALARM_SILENT)还要发出去: 先开一个联网窗口保持 cfun1,
           窗口到期由 cx_lte_rf_tick 自动 cfun0 关射频, 静默稳态不再被寻呼拉起 */
        cx_lte_window_open(CX_LTE_ENTER_WINDOW_S);
        mprintf("[BOARD] enter silent: power off peripherals, allow sleep\r\n");
    } else {
        /* 退出静默: 先恢复 3V3 轨(内置 GNSS LDO + 音频 codec + UWB 都靠它),
           再恢复各外设; UWB 掉过电, 必须重新初始化才能工作 */
        /* 静默期间射频被 cfun0 关掉了: 先开窗口恢复 cfun1 并重建 MQTT,
           再恢复外设, 保证后面的静默结束上报/业务数据能正常发出去 */
        cx_lte_window_close();
        cx_lte_radio_on();
        cx_lte_pending_report_set();               /* MQTT 连上后补发一次静默结束上报 */
        SendMsg2MainForMqttStart();
        cx_lpm_set_allow_sleep(0);                /* 先禁止睡眠 */
        cx_uwb_set_power(1);                      /* 拉高 VDD_3V3_EN, 恢复 3V3 轨 */
        qosa_task_sleep_ms(300);                  /* 等 3V3 轨(含 codec/功放)上电稳定 */
        if (systemset.uwb_en) {
            /* 3V3 刚由上一行恢复, 模块已重新上电: 只需重建串口, 不再上下电,
               否则同一轨上的音频 codec 会被二次复位, 退出静默后播报又会无声 */
            cx_uwb_request_reinit_after_power_on();
        }
        cx_ap3426_power(1);                       /* 恢复 AP3426 */
        cx_ble_sleep_set(systemset.ble_play ? 1 : 0);  /* 恢复 BLE: 与 ble_play 配置一致 */
        W25_power_up();                           /* NAND 上电 (GPIO37/Pin50 拉高) */
        w25n01gv_init();                          /* 掉电后需完整重init(复位时序+清写保护) */
        cx_gnss_set_on_demand(0);                 /* 退出静默: 清按需标志, 由 GNSS 任务决定连续/按需 */
        /* 方案A: 退出静默恢复 sensor 轮询周期为配置值, 保证运动唤醒响应 */
        sensordata_timer_stop();
        sensordata_timer_start(systemset.silent_interval ? systemset.silent_interval : 5);
        /* ES8311 codec 与功放 PA 都挂在 3V3 轨上, 静默期间已掉电复位,
           g_cx_tts_ready 若不重建, 后面的 MQTT 播报指令会"收到但没声音",
           只能整机重启恢复。这里主动重建一次音频链路(内部带重试, 失败也由
           cx_tts_play_text() 的懒加载兜底) */
        cx_tts_reinit();
        mprintf("[BOARD] exit silent: peripherals on, continuous GNSS, keep awake\r\n");
    }
    /* cx_lpm_set_allow_sleep() 改变 LPM vote 时会重新配置唤醒 pad, 把按键 pad
       的中断使能清掉; 静默进/出后 SOS/回放/录音键无反应即由此引起(串口在时不
       休眠也能复现). 每次静默状态切换后重新挂载一次按键 pad, 与 $$keyreinit
       等效, 保证按键边沿中断始终有效 */
    cx_key_wakeup_pin_mount();
}

void cx_ble_sleep_set(int en) {
    qosa_pin_cfg_t        pin_cfg;
    qosa_get_pin_default_cfg(BLE_SLEEP, &pin_cfg);
    // qosa_gpio_get_level(pin_cfg.gpio_num, &value);
    if(en) {
    // wakeup ble; LOW power will work on
        qosa_gpio_set_direction(pin_cfg.gpio_num, QOSA_GPIO_DIRECTION_OUTPUT);
        qosa_gpio_set_level(pin_cfg.gpio_num, QOSA_GPIO_LEVEL_LOW);
    }else {
    // ble will sleep, high level will sleep
        qosa_gpio_set_direction(pin_cfg.gpio_num, QOSA_GPIO_DIRECTION_OUTPUT);
        qosa_gpio_set_level(pin_cfg.gpio_num, QOSA_GPIO_LEVEL_HIGH);
    }
}
