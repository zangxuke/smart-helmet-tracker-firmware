/*================================================================
  Copyright (c) 2021, Quectel Wireless Solutions Co., Ltd. All rights reserved.
  Quectel Wireless Solutions Proprietary and Confidential.
=================================================================*/

#include <string.h>

#include "qosa_sys.h"
#include "qosa_log.h"
#include "qosa_power.h"
#include "qosa_rtc.h"

#include "cx_auto_config.h"
#include "cx_uart.h"
#include "cx_quence_msg.h"
#include "cx_pwrkey.h"
#include "cx_system.h"
#include "cx_flash.h"       // cx_save_flash_params 函数
#include "user_mqtt.h"      // MQTT 相关函数和状态

#define CX_PWRKEY_LONGPRESS_MS             3000
#define CX_PWRKEY_SHUTDOWN_TASK_STACK_SIZE 2048
#define CX_PWRKEY_POLL_INTERVAL_MS         100

static volatile int pwr_key_press = 0;
static volatile int pwr_key_press_flag = 0;

static volatile int pwr_key_shutdown_done = 0;
static volatile int pwr_key_active_level = -1;
static volatile int pwr_key_idle_level = -1;
static volatile qosa_uint8_t pwr_key_last_level = 0xFF;
// static qosa_uint32_t pwr_key_poll_cnt = 0;  // 已注释：未使用

static void cx_pwrkey_init_level(void) {
    qosa_uint8_t level = 1;
    if (qosa_get_pwrkey_level(&level) == QOSA_POWER_SUCCESS) {
        pwr_key_last_level = level;
        pwr_key_idle_level = level;
        mprintf("pwrkey idle level: %d\n", level);
    }
}

/**
 * @brief PWRKEY 回调函数 - 由 QOSA 框架在按键状态变化时调用
 * 
 * @param pinlevel 按键电平状态 (0=按下，1=释放)
 */
static void cx_pwrkey_callback(qosa_uint8_t pinlevel) {
    // mprintf("[PWRKEY] Callback triggered, pinlevel: %d\n", pinlevel);
    static unsigned int pwrkey_ticks = 0;
    qosa_uint8_t level = pinlevel;

    if (0 == level) { // 假设低电平表示按键按下
        //pwrkey is pressed
        pwrkey_ticks = qosa_get_system_tick_cnt();
        pwr_key_press = 1;
        pwr_key_press_flag = 1;
        // WORK_LED_ON();
    }else {
        //mprintf("==pwrkey is release,QL_PWRKEY_HIGH_FLAG\r\n");
        if((qosa_get_system_tick_cnt() - pwrkey_ticks) > 3000) {
            //400ms, Quectel defined powerkey powndown 650ms

            SendMsg2MqttForIotAlarm(ALARM_POWER_OFF);
            SendMsg2AudioForTTSKey(AUDIO_TTS_CLOSE,0);
        }
        pwr_key_press_flag = 0;
        pwr_key_press = 0;
        // WORK_LED_OFF();
    }
}

int cx_pwrkey_service_init(void) {
    /* TODO: 禁用底层 BSP 的 PWRKEY 长按关机功能
     * 注意：pwrKeyDeinit 函数在闭源库中，当前版本无法链接
     * 临时方案：保留底层 PWRKEY 逻辑（400ms 长按关机）
     * 
     * 参考：bsp_custom.c:745-749 中当 PLAT_CONFIG_ITEM_PWRKEY_MODE == 2 时会调用 pwrKeyDeinit
     */
    int err;
    // pwrKeyDeinit(false);  // 暂时注释，等待 SDK 支持
    mprintf("\r\n[PWRKEY] Application layer polling started (BSP 400ms longpress still active)\n");

    // err = qosa_power_down(QOSA_POWD_INVALID);
    // if (err != QOSA_POWER_SUCCESS) {
    //     mprintf("[PWRKEY][%s,%d] Power down failed, return: %d\r\n", 
    //             (char*)__FUNCTION__, __LINE__, err);
    //     return err;
    // }

    err = qosa_pwrkey_callback_register(cx_pwrkey_callback);
    if (err != QOSA_OK) {
        mprintf("[PWRKEY][%s,%d] Register pwrkey callback failed, return: 0x%x\r\n", \
                (char*)__FUNCTION__, __LINE__, err);
        return err;
    }

    cx_pwrkey_init_level();

    mprintf("\r\n[PWRKEY] Application layer PWRKEY service started (3000ms longpress)\n");
    return QOSA_OK;
}
