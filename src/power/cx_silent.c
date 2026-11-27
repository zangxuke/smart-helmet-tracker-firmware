#include "ql_type.h"
#include "cx_uart.h"
// #include "ql_uart.h"
// #include "ql_error.h"
#include "qosa_errno.h"
#include "qosa_sys.h"
#include "cx_gps.h"
#include "cx_uart.h"
#include "cx_system.h"
#include "cx_main.h"
#include "qosa_gpio.h"
#include "cx_gpio.h"

#include "cx_quence_msg.h"

#include "stdint.h"           //ļ
#include "cx_protocol_json.h"
#include "bma255.h"
#include "cx_auto_config.h"

#define XYZ_OFFSET      2
s16 cx_gx, cx_gy, cx_gz;

// u32 cx_g_silent_flag = 0;   // 1 silent, 0 work
// u32 cx_g_wifi_flag = 0;

/**
 * @brief 检测设备静默状态
 * 
 * 通过加速度计数据判断设备是否处于静止状态。当三轴加速度变化值在设定阈值范围内
 * 持续超过指定时间时，判定为静默状态并触发报警。
 * 
 * @param step 时间步长（毫秒），用于累加静默持续时间
 */
void cx_check_device_silent(int step) {
    static s16 old_gx, old_gy, old_gz;
    
    static u32 silent_timeout = 0;
    int bma_flag = 0;

    /* 检查加速度计芯片类型并读取数据 */
    if ((bma250_chip_id == CHIP_ID_BMA250) ||
        (bma250_chip_id == CHIP_ID_BMA250E) ||
        (bma250_chip_id == CHIP_ID_BMA255) ||
        (bma250_chip_id == CHIP_ID_STK8BA58) ||
        (bma250_chip_id == CHIP_ID_STK8321)) {
        if (systemset.silent_switch) {
            bma250e_get_acceleration(&cx_gx, &cx_gy, &cx_gz);
        }
        bma_flag = 1;
    }
    else {
        mprintf("bma not open");
    }

    /* 静默检测功能已启用 */
    if (systemset.silent_switch == 1) {
        if (bma_flag) {
            /* 判断三轴加速度变化是否在阈值范围内 */
            if ((cx_gx < (old_gx + systemset.silent_offset)) && (cx_gx > (old_gx - systemset.silent_offset)) &&
                (cx_gy < (old_gy + systemset.silent_offset)) && (cx_gy > (old_gy - systemset.silent_offset)) &&
                (cx_gz < (old_gz + systemset.silent_offset)) && (cx_gz > (old_gz - systemset.silent_offset))) {
                silent_timeout += step;
            } else {
                silent_timeout = 0;
            }
            old_gx = cx_gx;
            old_gy = cx_gy;
            old_gz = cx_gz;
            // cx_get_power_status();
            
            /* 静默超时，触发静默报警 */
            if (silent_timeout > systemset.silent_timeout) {
                if (cx_g_silent_flag != 1) {
                    cx_g_silent_flag = 1;
                    SendMsg2MqttForIotAlarm(ALARM_SILENT);
                    cx_set_board_workrun();   /* 进入静默: 关外设电源 + 允许睡眠 */
                    mprintf("[SILENT] enter (to=%u/%u acc=%d,%d,%d)\r\n",
                            silent_timeout, (unsigned)systemset.silent_timeout,
                            cx_gx, cx_gy, cx_gz);
                }
            } else {
                /* 静默状态结束，恢复工作模式 */
                if (cx_g_silent_flag != 0) {
                    cx_g_silent_flag = 0;
                    cx_set_board_workrun();   /* 退出静默: 先恢复外设+禁睡, 再补报 */
                    SendMsg2MqttForIotAlarm(ALARM_SILENT_END);
                    mprintf("[SILENT] exit (to=%u acc=%d,%d,%d)\r\n",
                            silent_timeout, cx_gx, cx_gy, cx_gz);
                    if (systemset.gnss_enable != 0) {
                        SendMsg2MqttForIotData();
                    }
                    if (systemset.ble_power) {
                        SendMsg2MqttForBTData();
                    }
                } else {
                    /* 未静默时每 60s 打一行: 现场"感觉根本不进静默"时,
                       看 silent_timeout 是否在累加、acc 是否在跳, 一眼定位是
                       参数(silent_switch/silent_timeout)问题还是加速度计问题 */
                    static int s_dbg_cnt = 0;
                    if ((++s_dbg_cnt % 12) == 0) {
                        mprintf("[SILENT] watch to=%u/%u acc=%d,%d,%d sw=%u\r\n",
                                silent_timeout, (unsigned)systemset.silent_timeout,
                                cx_gx, cx_gy, cx_gz, (unsigned)systemset.silent_switch);
                    }
                }
            }
        } else {
            /* 加速度计不可用，清除静默状态 */
            if (cx_g_silent_flag != 0) {
                cx_g_silent_flag = 0;
                cx_set_board_workrun();   /* 退出静默: 恢复外设+禁睡 */
                SendMsg2MqttForIotAlarm(ALARM_SILENT_END);
            }
            silent_timeout = 0;
        }
    } else {
        mprintf("静默开关未打开");
        /* 静默检测功能已禁用，清除静默状态 */
        if (cx_g_silent_flag != 0) {
            cx_g_silent_flag = 0;
            cx_set_board_workrun();   /* 退出静默: 恢复外设+禁睡 */
            SendMsg2MqttForIotAlarm(ALARM_SILENT_END);
        }
        silent_timeout = 0;
    }
}



void cx_get_silent_value(void) {
    qosa_gpio_level_e value;
    qosa_pin_cfg_t        pin_cfg;
    qosa_get_pin_default_cfg(EC800_INT1, &pin_cfg);
    /* 静默检测功能已启用 */
    if (systemset.silent_switch == 1) {
       
            qosa_gpio_get_level(pin_cfg.gpio_num, &value);
            /* 静默超时(无运动)且未接充电时触发静默; 充电期间保持非静默 */
            if(QOSA_GPIO_LEVEL_LOW == value && !g_cx_usb_connect) {
                if (cx_g_silent_flag != 1) {
                    cx_g_silent_flag = 1;
                    mprintf("EC800_INT1 is low:no-motion\n");
                    SendMsg2MqttForIotAlarm(ALARM_SILENT);
                    cx_set_board_workrun();   /* 进入静默: 关外设电源 + 允许睡眠 */
                }
            }
            else {
                mprintf("motion or charging: exit silent\n");
                /* 静默状态结束，恢复工作模式 */
                if (cx_g_silent_flag != 0) {
                    cx_g_silent_flag = 0;
                    cx_set_board_workrun();   /* 退出静默: 先恢复外设+禁睡, 再补报 */
                    SendMsg2MqttForIotAlarm(ALARM_SILENT_END);
                    if (systemset.gnss_enable != 0) {
                        SendMsg2MqttForIotData();
                    }
                    if (systemset.ble_power) {
                        SendMsg2MqttForBTData();
                    }
                }
            }
        }
    else {
        mprintf("静默开关未打开");
        /* 静默检测功能已禁用，清除静默状态 */
        if (cx_g_silent_flag != 0) {
            cx_g_silent_flag = 0;
            cx_set_board_workrun();   /* 退出静默: 恢复外设+禁睡 */
            SendMsg2MqttForIotAlarm(ALARM_SILENT_END);
        }
    }


}