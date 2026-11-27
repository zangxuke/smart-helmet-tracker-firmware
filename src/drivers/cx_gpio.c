/*****************************************************************/ /**
* @file gpio_demo.c
* @brief GPIO demonstration application
* @author larson.li@quectel.com
* @date 2025-05-14
*
* @copyright Copyright (c) 2023 Quectel Wireless Solution, Co., Ltd.
* All Rights Reserved. Quectel Wireless Solution Proprietary and Confidential.
*
* @par EDIT HISTORY FOR MODULE
* <table>
* <tr><th>Date <th>Version <th>Author <th>Description"
* <tr><td>2025-05-14 <td>1.0 <td>Larson.Li <td> Initial version
* </table>
**********************************************************************/
#include "qosa_sys.h"
#include "qosa_gpio.h"
#include "qosa_dev_eigen.h"
#include "qosa_def.h"
#include "qosa_log.h"
#include "qosa_lpm.h"
#include "cx_gpio.h"
#include <stdlib.h>
#include <string.h>
#include "qosa_eigen_log.h"

#include "cx_uart.h"
#include "cx_gpio.h"
#include "cx_board_audio_pins.h"
#include "cx_quence_msg.h"
#include "cx_main.h"        /* cx_g_silent_flag: 静默态禁止点灯 */
#include "cx_audio.h"
#include "qosa_pinctrl.h"
#include "qosa_pwm.h"

/*===========================================================================
 *  Macro Definition
 ===========================================================================*/

#ifndef DEBUG_ENABLE
    #define DEBUG_ENABLE 1
#endif

#if DEBUG_ENABLE > 0
    #define APP_DEBUG(fmt, ...) mprintf("[CX_GPIO][%s, %d] "fmt"\r\n", __FUNCTION__, __LINE__, ##__VA_ARGS__)
#else
    #define APP_DEBUG(FORMAT,...) 
#endif


/*===========================================================================
 *  Variate
 ===========================================================================*/

// static qosa_uint8_t cx_wakeup0_arg = 10; 

static cx_gpio_cfg_demo_t g_cx_gpio_cfg[] = {
    /* pin_num   gpio_dir     gpio_pull    gpio_lvl    */
    /* EC800Z_SOS(Pin19=WAKEUP5) 为唤醒域引脚, 改由 LPM wakeup pad API 配置,
       不走普通 GPIO 初始化, 详见 cx_sos_wakeup_cb / cx_gpio_set_in_func */
    {EC800_INT1, QOSA_GPIO_DIRECTION_INPUT, QOSA_GPIO_PULL_UP, QOSA_GPIO_LEVEL_LOW},
    /* 功放上电默认关闭(LOW): 原先按 ACTIVE_LEVEL(HIGH) 初始化等于开机就开 PA,
       静态电流常驻十几 mA。播报前由 cx_tts_play_text() 重新拉高, 不影响出声 */
    {EC800_SPK_EN, QOSA_GPIO_DIRECTION_OUTPUT, QOSA_GPIO_PULL_DOWN, QOSA_GPIO_LEVEL_LOW},
    /* EC800_GNSS_WAKEUP(Pin101) 已被内核 pin map 定义为内置 GNSS 主电源使能 (GNSS_VMAIN_EN,
       默认输出 HIGH), 应用层不得再抢占配置该脚, 否则切断内置 GNSS 供电 */
    /* EC800M_AUD_ONOFF(Pin6) 为 WAKEUP4 唤醒域引脚, 改由 LPM wakeup pad API 配置,
       不走普通 GPIO 初始化, 详见 cx_aud_onoff_wakeup_cb / cx_gpio_set_in_func */
    {BLE_SLEEP, QOSA_GPIO_DIRECTION_OUTPUT, QOSA_GPIO_PULL_UP, QOSA_GPIO_LEVEL_HIGH},
    {BMA250_INT, QOSA_GPIO_DIRECTION_INPUT, QOSA_GPIO_PULL_DOWN, QOSA_GPIO_LEVEL_LOW},
    {AP3426_INT, QOSA_GPIO_DIRECTION_INPUT, QOSA_GPIO_PULL_DOWN, QOSA_GPIO_LEVEL_LOW},
    /* GPIO_REPLAY(Pin5=WAKEUP3) 为唤醒域引脚, 改由 LPM wakeup pad API 配置,
       不走普通 GPIO 初始化, 详见 cx_replay_wakeup_cb / cx_gpio_set_in_func */
    {CAP_CONTROL, QOSA_GPIO_DIRECTION_OUTPUT, QOSA_GPIO_PULL_UP, QOSA_GPIO_LEVEL_LOW},
    {VDD_3V3_EN, QOSA_GPIO_DIRECTION_OUTPUT, QOSA_GPIO_PULL_UP, QOSA_GPIO_LEVEL_HIGH},

    /* 绿灯(Pin25)改用PWM2控制, 不在GPIO表中初始化, 见 cx_green_led_pwm_init() */
    {EG800Z_LED_RED_PIN, QOSA_GPIO_DIRECTION_OUTPUT, QOSA_GPIO_PULL_NONE, QOSA_GPIO_LEVEL_LOW}
};

/*===========================================================================
 *  Static API Functions
 ===========================================================================*/
// static void cx_gpio_get_info(void);
static void cx_gpio_set_in_func(void);
static void cx_green_led_pwm_init(void);


/**
 * @brief Initialize green LED PWM (Pin25 → PWM2, func=5)
 *
 * Configures pin 25 as PWM output and sets up PWM2 with 26MHz clock,
 * ~13kHz frequency, and adjustable duty cycle for green LED dimming.
 */
static void cx_green_led_pwm_init(void)
{
    qosa_pwm_info_t pwm_info;

    /* 将 Pin25 复用为 PWM2 功能 */
    qosa_pin_set_func(EG800Z_LED_GREEN_PIN, EG800Z_LED_GREEN_PWM_FUNC);

    /* 配置 PWM2: 26MHz 时钟, 预分频13, 周期2000 → 1kHz */
    pwm_info.clk_src = QOSA_FCLK_SEL_26M;
    pwm_info.total_one_cycle_duration = EG800Z_LED_GREEN_PWM_PERIOD;
    pwm_info.high_one_cycle_duration = EG800Z_LED_GREEN_PWM_DUTY;
    pwm_info.pwm_psc = EG800Z_LED_GREEN_PWM_PSC;
    qosa_pwm_config(EG800Z_LED_GREEN_PWM_NUM, &pwm_info);

    APP_DEBUG("green LED PWM init: pin=%d, pwm=%d, period=%d, duty=%d",
              EG800Z_LED_GREEN_PIN, EG800Z_LED_GREEN_PWM_NUM,
              EG800Z_LED_GREEN_PWM_PERIOD, EG800Z_LED_GREEN_PWM_DUTY);
}

/**
 * @brief Initialize GPIO pin configuration
 *
 * This function iterates through the global GPIO configuration array and initializes
 * each GPIO pin with the specified configuration, including setting pin function,
 * direction, pull-up/pull-down resistors, and initial level state.
 *
 * @param None
 *
 * @return None
 *
 * @note This function depends on the global configuration array g_cx_gpio_cfg
 */
void cx_gpio_init(void) {
    qosa_uint8_t   num;
    qosa_pin_cfg_t pin_cfg;
    
    // In case AGPIO is used
    qosa_aon_gpio_power_control(POWER_ON);
    mprintf("aon gpio power on\n");

    qosa_gpio_set_voltage(VOL_3_30V);
    
    // Iterate through all GPIO configuration items and initialize each pin
    for (num = 0; num < sizeof(g_cx_gpio_cfg) / sizeof(g_cx_gpio_cfg[0]); num++) {
        qosa_memset(&pin_cfg, 0, sizeof(qosa_pin_cfg_t));
        // Get default pin configuration
        qosa_get_pin_default_cfg(g_cx_gpio_cfg[num].pin_num, &pin_cfg);
        // Set pin function to GPIO mode
        qosa_pin_set_func(g_cx_gpio_cfg[num].pin_num, pin_cfg.gpio_func);
        // Initialize GPIO parameters including direction, pull-up/down, and level state
        qosa_gpio_init(pin_cfg.gpio_num, g_cx_gpio_cfg[num].gpio_dir, g_cx_gpio_cfg[num].gpio_pull, g_cx_gpio_cfg[num].gpio_lvl);
        // Print corresponding configuration information
        mprintf(
            "[GPIO] set info pin_num %d,gpio_func:%d,gpio_num:%d, gpio_dir:%d, gpio_pull:%d, gpio_lvl:%d\n",
            g_cx_gpio_cfg[num].pin_num,
            pin_cfg.gpio_func,
            pin_cfg.gpio_num,
            g_cx_gpio_cfg[num].gpio_dir,
            g_cx_gpio_cfg[num].gpio_pull,
            g_cx_gpio_cfg[num].gpio_lvl
        );
    }
    cx_green_led_pwm_init();
    cx_gpio_set_in_func();
}

/**
 * @brief GPIO callback function
 *
 * This function serves as a callback handler for GPIO interrupts or events.
 * It is called when the corresponding GPIO event is triggered.
 * The function internally prints log information and can perform simple
 * processing in the callback based on actual requirements.
 *
 * @param ctx Context parameter for the callback function, used to pass
 *            callback-related context information
 * @return No return value
 */
/* pad 中断业务分发 (唤醒诊断实验已结束, 恢复 SendMsg2xxx 正常分发):
 * 下降沿触发即投 DOWN 消息, 松开由按键任务自行轮询电平判定。
 * SendMsg2xxx 内部为 QOSA_NO_WAIT 投队列, ISR 上下文安全。
 * cx_pad_hit 计数保留作调试观测(无人读取, 仅自增)。 */
volatile qosa_uint32_t cx_pad_hit[3] = {0, 0, 0}; /* [0]=SOS pin19/PAD5 [1]=REPLAY pin5/PAD3 [2]=AUD pin6/PAD4 */
/* 唤醒 pad 注册结果诊断(供串口 $$keydbg 查询):
   [0..2]=deinit 返回值 [3..5]=init 返回值, 0x7FFFFFFF 表示尚未执行 */
qosa_int32_t cx_key_lpm_dbg[6] = {0x7FFFFFFF, 0x7FFFFFFF, 0x7FFFFFFF, 0x7FFFFFFF, 0x7FFFFFFF, 0x7FFFFFFF};

UNIRTOS_APP_RAMCODE_SECTION static void cx_sos_wakeup_cb(void *argv) {
    QOSA_UNUSED(argv);
    cx_pad_hit[0]++;
    SendMsg2AudioForSOSKeyDown(0);
}

UNIRTOS_APP_RAMCODE_SECTION static void cx_replay_wakeup_cb(void *argv) {
    QOSA_UNUSED(argv);
    cx_pad_hit[1]++;
    SendMsg2KeyForReplayDown();
}

UNIRTOS_APP_RAMCODE_SECTION static void cx_aud_onoff_wakeup_cb(void *argv) {
    QOSA_UNUSED(argv);
    cx_pad_hit[2]++;
    SendMsg2KeyForAudOnOffDown();
}

/**
 * @brief GPIO input function test for testing GPIO input mode configuration,
 *        pull-up/pull-down resistor switching, and interrupt registration functionality.
 *
 * This function primarily performs the following operations:
 * 1. Iterate through all predefined GPIO pin configuration items, set them to input mode
 *    and configure as pull-down resistors;
 * 2. Read and print current GPIO direction and pull-up/down status to verify configuration success;
 * 3. Wait 3 seconds, then reconfigure all GPIOs to pull-up mode and read/print status again;
 * 4. Register interrupt handlers for two specific GPIOs, configured for rising edge
 *    and falling edge triggering respectively.
 *
 */
/* 重挂期间的重入保护: 播报任务(TTS)和主任务(静默进出/每次上报)都会调用,
   deinit->init 中间态被打断会把 pad 配置搞坏, 因此加一个轻量互斥 */
static volatile int s_key_mount_busy = 0;

void cx_key_wakeup_pin_mount(void)
{
    if (s_key_mount_busy) {
        return;
    }
    s_key_mount_busy = 1;

    /* 插电池软件重启(QUICK reset)为热复位: AON/PMU 域的唤醒 pad 配置寄存器
     * 不会被复位, 残留上次会话的"已使能"状态; 而 NVIC/驱动 RAM 状态已清零.
     * 此时直接 init 会被驱动判定为"配置未变"而跳过完整挂载(NVIC 使能丢失),
     * 导致重启后按键边沿不再进 ISR, 表现为按 SOS/回放/录音键无反应.
     * 故先 deinit 强制清除 AON 残留配置, 再 init 走完整重新挂载路径 */
    cx_key_lpm_dbg[0] = qosa_lpm_wakeup_pin_deinit(EC800Z_SOS);
    cx_key_lpm_dbg[1] = qosa_lpm_wakeup_pin_deinit(GPIO_REPLAY);
    cx_key_lpm_dbg[2] = qosa_lpm_wakeup_pin_deinit(EC800M_AUD_ONOFF);

    /* EC800Z_SOS: 上拉 + 双边沿, 走 LPM 唤醒 pad 接口 (Pin19 = WAKEUP5) */
    qosa_lpm_error_e lpm_sos = qosa_lpm_wakeup_pin_init(EC800Z_SOS,
                                                        QOSA_LPM_WAKEUP_PIN_PULL_UP,
                                                        QOSA_LPM_TRIGGER_FALLING_EDGE,
                                                        cx_sos_wakeup_cb,
                                                        NULL);
    cx_key_lpm_dbg[3] = lpm_sos;
    if(lpm_sos != QOSA_LPM_ERR_OK) {
        APP_DEBUG("register sos wakeup pin failed, err:%d", lpm_sos);
    } else {
        APP_DEBUG("register sos wakeup pin success, pin:%d", EC800Z_SOS);
    }



    /* GPIO_REPLAY: 上拉 + 下降边沿, 走 LPM 唤醒 pad 接口 (Pin5 = WAKEUP3) */
    qosa_lpm_error_e lpm_replay = qosa_lpm_wakeup_pin_init(GPIO_REPLAY,
                                                           QOSA_LPM_WAKEUP_PIN_PULL_UP,
                                                           QOSA_LPM_TRIGGER_FALLING_EDGE,
                                                           cx_replay_wakeup_cb,
                                                           NULL);
    cx_key_lpm_dbg[4] = lpm_replay;
    if(lpm_replay != QOSA_LPM_ERR_OK) {
        APP_DEBUG("register replay wakeup pin failed, err:%d", lpm_replay);
    } else {
        APP_DEBUG("register replay wakeup pin success, pin:%d", GPIO_REPLAY);
    }

    /* EC800M_AUD_ONOFF: 上拉 + 下降边沿, 走 LPM 唤醒 pad 接口 (Pin6 = WAKEUP4) */
    qosa_lpm_error_e lpm_err = qosa_lpm_wakeup_pin_init(EC800M_AUD_ONOFF,
                                                        QOSA_LPM_WAKEUP_PIN_PULL_UP,
                                                        QOSA_LPM_TRIGGER_FALLING_EDGE,
                                                        cx_aud_onoff_wakeup_cb,
                                                        NULL);
    cx_key_lpm_dbg[5] = lpm_err;
    if(lpm_err != QOSA_LPM_ERR_OK) {
        APP_DEBUG("register aud onoff wakeup pin failed, err:%d", lpm_err);
    } else {
        APP_DEBUG("register aud onoff wakeup pin success, pin:%d", EC800M_AUD_ONOFF);
    }

    s_key_mount_busy = 0;
}

static void cx_gpio_set_in_func(void)
{
    /* cx_app_init 会两次调用 cx_gpio_init, 唤醒 pad 只允许注册一次:
     * 重复 init 会破坏 SDK 唤醒驱动状态, 导致休眠后按键无法唤醒 */
    static qosa_uint8_t s_wakeup_pin_inited = 0;
    if (s_wakeup_pin_inited) {
        return;
    }
    s_wakeup_pin_inited = 1;

    cx_key_wakeup_pin_mount();
}

void cx_work_led_set(int green,int red)
{
    /* 静默态强制全灭: 静默期间任何点灯路径(LED 任务/告警/电量显示)都不得点亮.
       红灯是 GPIO 直驱、无 PWM 调光, 一旦按节拍闪烁就是 0~50mA 的周期耗电 */
    if(cx_g_silent_flag)
    {
        green = 0;
        red = 0;
    }

    /* 绿灯: PWM2 调光, 降低亮度以配合红灯产生黄灯效果 */
    if(green)
    {
        qosa_pwm_enable(EG800Z_LED_GREEN_PWM_NUM, EG800Z_LED_GREEN_PWM_DUTY);
    }
    else
    {
        qosa_pwm_disable(EG800Z_LED_GREEN_PWM_NUM);
    }

    /* 红灯: GPIO 开关 */
    if(red)
    {
        qosa_gpio_set_level(EG800Z_LED_RED_GPIO, QOSA_GPIO_LEVEL_HIGH);
    }
    else
    {
        qosa_gpio_set_level(EG800Z_LED_RED_GPIO, QOSA_GPIO_LEVEL_LOW);
    }
}


