/*****************************************************************/ /**
* @file audio_demo.c
* @brief
* @author larson.li@quectel.com
* @date 2025-05-14
*
* @copyright Copyright (c) 2023 Quectel Wireless Solution, Co., Ltd.
* All Rights Reserved. Quectel Wireless Solution Proprietary and Confidential.
*
* @par EDIT HISTORY FOR MODULE
* <table>
* <tr><th>Date <th>Version <th>Author <th>Description"
* <tr><td>2023-06-13 <td>1.0 <td>Larson.Li <td> Init
* </table>
**********************************************************************/
#include "qosa_sys.h"
#include "qosa_gpio.h"
#include "qosa_def.h"
#include "qosa_log.h"
#include "cx_tts.h"
#include <stdlib.h>
#include <string.h>
#include "qcm_audio.h"
#include "qosa_iic.h"
#include "qosa_virtual_file.h"
#include "qosa_tts.h"
#include "qosa_audio.h"
#include "cx_system.h"
#include "cx_board_audio_pins.h"
#include "cx_quence_msg.h"
#include "cx_auto_config.h"
#include "cx_audio.h"
#include "cx_key_task.h"
#include "cx_gpio.h"          /* cx_key_wakeup_pin_mount(): 播报后重挂按键唤醒 pad */
#include "cx_nand_audio.h"
#include "qosa_pinctrl.h"
#include "cx_main.h"          /* cx_g_silent_flag: 静默态播报临时供电判定 */
#include "cx_uwb_control.h"   /* cx_uwb_set_power / cx_uwb_power_is_on: 3V3 轨控制 */
#include "cx_gps.h"           /* cx_gnss_power_busy(): 静默按需定位占轨时不断 3V3 */
#ifdef QOSA_LPM_SUPPORT
#include "qosa_lpm.h"
static qosa_handle s_tts_lpm_handle = QOSA_NULL;

/* 放音期间禁止休眠: 否则 codec/DMA 时钟被切, PLAY_FINISH 不来, TTS 任务卡死 */
static void cx_tts_lpm_vote(qosa_bool_t allow_sleep)
{
    if (s_tts_lpm_handle == QOSA_NULL) {
        qosa_lpm_app_vote_new_handle("cx_tts", &s_tts_lpm_handle);
    }
    if (s_tts_lpm_handle == QOSA_NULL) return;
    if (allow_sleep) {
        qosa_lpm_app_vote_enable(s_tts_lpm_handle);
    } else {
        qosa_lpm_app_vote_disable(s_tts_lpm_handle);
    }
    /* ★ 任何一次 LPM 投票变化, 平台都会重配唤醒域 pad, 把按键 pad 的中断使能清掉。
       播报过程中"禁睡->允许睡"这一次切换正好落在两次按键之间, 于是"第一次按能播,
       之后按了没反应"。这里每次投票后都重挂一次按键 pad(几毫秒), 彻底堵住这条路 */
    cx_key_wakeup_pin_mount();
}
#define CX_TTS_LPM_VOTE(x)  cx_tts_lpm_vote(x)
#else
#define CX_TTS_LPM_VOTE(x)
#endif

extern int mprintf(const char *fmt, ...);

// 使用 cx_quence_msg.h �?定义�? cx_event_t 结构�?
// 使用 cx_audio.h �?定义的�?�部变量 audio_tts_play_index �? aud_tts_play_mqtt_status_idx
// 使用 cx_quence_msg.h �?定义的消�?类型 MSG_IOT_TASK_TTS_AUDIO �?
// 使用 cx_audio.h �?定义的常�? AUDIO_TTS_REPLAY、AUDIO_TTS_UNCAP �?

/*===========================================================================
 *  Macro Definition
 ===========================================================================*/
#define QOS_LOG_TAG LOG_TAG_DEMO
//#define QOSA_PWM_AUDIO_TEST//pwm模拟audio测试

/* 单次放音等待 PLAY_FINISH 的上限: 正常文案 3~6s 播完, 留足余量;
   超时即认为本次放音链路异常, 释放资源让 TTS 任务继续处理后续消息 */
#define CX_TTS_PLAY_FINISH_TIMEOUT_MS   15000

/*===========================================================================
 *  Variate
 ===========================================================================*/
static qosa_task_t g_unir_tts_demo_task = QOSA_NULL;
qosa_msgq_t cx_tts_message_queue = QOSA_NULL;              // tts 消息队列
static qosa_sem_t  g_audio_tts_play_finish_sem;
static qosa_bool_t g_cx_tts_ready = QOSA_FALSE;
static qosa_bool_t g_cx_tts_opened = QOSA_FALSE;

cx_event_t tts_msg;

// codec Register configuration
#define ES8311_INIT_REG                                                                                                                                        \
    {                                                                                                                                                          \
        {0x01, 0x30, 0x00}, {0x02, 0x00, 0x00}, {0x03, 0x20, 0x00}, {0x16, 0x24, 0x00}, {0x04, 0x20, 0x00}, {0x05, 0x00, 0x00}, {0x0B, 0x00, 0x00},            \
            {0x0C, 0x00, 0x00}, {0x0F, 0x44, 0x00}, {0x10, 0x1F, 0x00}, {0x11, 0x7F, 0x00}, {0x00, 0x80, 0x00}, {0x00, 0x80, 0x00}, {0x01, 0x3F, 0x00},        \
            {0x01, 0xBF, 0x00}, {0x02, 0x18, 0x00}, {0x05, 0x00, 0x00}, {0x03, 0x10, 0x00}, {0x04, 0x10, 0x00}, {0x07, 0x00, 0x00}, {0x08, 0xFF, 0x00},        \
            {0x06, 0x03, 0x00}, {0x01, 0xBF, 0x00}, {0x06, 0x03, 0x00}, {0x13, 0x10, 0x00}, {0x1B, 0x0A, 0x00}, {0x1C, 0x6A, 0x00}, {0x09, 0x0D, 0x00},        \
            {0x0A, 0x0D, 0x00}, {0x09, 0x0D, 0x00}, {0x0A, 0x0D, 0x00}, {0x32, 0xBF, 0x00}, {0x09, 0x0D, 0x00}, {0x0A, 0x0D, 0x00}, {0x17, 0xBF, 0x00},        \
            {0x0E, 0x02, 0x00}, {0x12, 0x00, 0x00}, {0x14, 0x1A, 0x00}, {0x14, 0x1A, 0x00}, {0x0D, 0x01, 0x00}, {0x15, 0x20, 0x00}, {0x37, 0x48, 0x00},        \
            {0x45, 0x00, 0x00}, {0x0D, 0x01, 0x00}, {0x45, 0x00, 0x00}, {0x37, 0x08, 0x00}, {0x14, 0x1A, 0x00}, {0x12, 0x00, 0x00}, {0x0E, 0x00, 0x00},        \
            {0x32, 0xBF, 0x00},    /* ES8311 DAC 数字音量回退 0dB(0xBF): 0xFF 数字增益超 0dB 导致 TTS 满幅信号削波失真 */                       \
    }

typedef struct
{
    qosa_uint32_t regAddr; /*!< Register address */
    qosa_uint16_t val;     /*!< The configured value */
    qosa_uint16_t delay;   /*!< delay time */
} AUD_CODEC_REG_T;

/**
 * @brief codec initialization function
 *
 * This function performs the initialization configuration of the ES8311 audio codec,
 * including the setting of pin functions, the initialization of the I2C interface,
 * as well as the configuration of the internal registers of the codec.
 *
 * @param NONE
 *
 * @return Initialize the result. A value of 0 indicates success, while any non-zero value indicates failure.
 */
/* 功放使能: 只在实际播报期间上电, 播完立即关闭。
   原先 cx_gpio_init() 就把功放拉高且播完不复位, PA 静态电流(十几 mA)常驻 */
static void cx_tts_amp_power(int on)
{
    qosa_pin_cfg_t pin_cfg;

    memset(&pin_cfg, 0, sizeof(pin_cfg));
    qosa_get_pin_default_cfg(CX_BOARD_AUDIO_AMP_EN_PIN, &pin_cfg);
    qosa_gpio_set_level(pin_cfg.gpio_num,
                        on ? CX_BOARD_AUDIO_AMP_EN_ACTIVE_LEVEL : QOSA_GPIO_LEVEL_LOW);
}

/* ===== 播报用的 3V3 轨(AUDIO codec + 功放 PA)临时供电 =====
   VDD_3V3_EN 同时给 ES8311 codec、功放 PA、UWB 和内置 GNSS LDO 供电。
   静默省电时它被拉低, 掉电后 codec 回到复位态 —— 此时播报必然无声。
   这里在播报前按"引脚真实电平"判断, 缺电就临时拉起, 播完空闲一段时间再回断,
   让"静默态按键也能播报"和"播完继续省电"同时成立。

   ★ 11.23 版现场问题(按一次响、过一会儿再按不响 / 全程不响)的两个成因:
   1) 旧实现只在 cv_g_silent_flag==1 时才上电; 一旦轨因 UWB 复位/UWB 省电被断掉
      而设备还在"工作态", 就直接拿掉电的 codec 去播, 静默丢弃这一次播报;
   2) 旧实现信任 cx_uwb_power_is_on() 的缓存, 而缓存可能和真实电平不一致
      (开机 cx_gpio_init 已置高但缓存是 0; uwb_en=0 时缓存永远 0), 于是
      "以为有电"其实没电。现在统一按真实电平判断, 有电就复用, 没电就拉起来。 */
#define CX_TTS_SILENT_PWR_IDLE_MS   3000   /* 最后一条播报后再保持 3s, 供连续按键复用 */
static int          s_tts_pwr_hold     = 0;   /* 1: 3V3 是本次播报临时拉起的, 播完要交还 */
static int          s_tts_pwr_lpm_held = 0;   /* 1: 临时供电窗口内已禁睡, 需配对恢复 */
static int          s_tts_playing      = 0;   /* 1: 正在放音(这段时间 3V3 绝对不能断) */
static qosa_timer_t s_tts_pwr_off_timer = QOSA_NULL;

/* 播报前确保 3V3 已上电。返回 1 = 本次是临时拉起(播完需交还), 0 = 轨本来就有电 */
static int cx_tts_ensure_rail_power(void)
{
    if (cx_uwb_power_is_on())
    {
        return 0;                          /* 轨有电: 直接复用, 不动电源 */
    }

    mprintf("[TTS] play: 3V3 rail off, power on (silent=%d)\r\n", (int)cx_g_silent_flag);
    cx_uwb_set_power(1);
    /* 上电 + codec 初始化这 1s 多里若被 LPM 睡掉, I2C/音频时钟会被切,
       codec 初始化必失败。先禁睡, 断电时再恢复 */
    CX_TTS_LPM_VOTE(QOSA_FALSE);
    s_tts_pwr_lpm_held = 1;
    qosa_task_sleep_ms(400);               /* 等轨与 codec 上电稳定 */
    s_tts_pwr_hold = 1;
    return 1;
}

/* 1: 3V3 当前正被播报占用 —— 临时供电窗口内, 或者正在放音。
   静默态按需定位与其共用同一条轨, 定位收尾时要先问这句, 否则会把正在放的音断掉 */
int cx_tts_power_holding(void)
{
    return (s_tts_pwr_hold || s_tts_playing) ? 1 : 0;
}

/* 回断 3V3, 恢复静默供电状态。定时器回调/TTS 任务上下文都会调 */
static void cx_tts_silent_power_release(void)
{
    if (!s_tts_pwr_hold)
    {
        return;
    }
    s_tts_pwr_hold = 0;

    g_cx_tts_ready = QOSA_FALSE;           /* codec 即将掉电, 就绪状态作废 */
    cx_tts_amp_power(0);                   /* 先关功放, 避免断电瞬间 POP */

    /* 工作态: 3V3 必须保持(整机外设都靠它), 绝不能因为播报结束就断 */
    if (cx_g_silent_flag == 0)
    {
        if (s_tts_pwr_lpm_held)
        {
            s_tts_pwr_lpm_held = 0;
            CX_TTS_LPM_VOTE(QOSA_TRUE);
        }
        return;
    }

    if (cx_nand_aud_is_recording())
    {
        mprintf("[TTS] play done: recording, keep 3V3\r\n");
        return;
    }
    /* 静默态按需定位正在用 3V3(GNSS LDO): 不能断, 由定位结束点统一回断 */
    if (cx_gnss_power_busy())
    {
        mprintf("[TTS] play done: gnss fix busy, keep 3V3\r\n");
        return;
    }
    cx_uwb_set_power(0);
    mprintf("[TTS] play done: 3V3 off, back to silent\r\n");

    if (s_tts_pwr_lpm_held)
    {
        s_tts_pwr_lpm_held = 0;
        CX_TTS_LPM_VOTE(QOSA_TRUE);        /* 断电完成, 交还休眠许可 */
    }
}

static void cx_tts_pwr_off_cb(void *ctx)
{
    (void)ctx;
    cx_tts_silent_power_release();
}

static int cx_codec_init(void)
{
    qosa_int32_t    ret = 0;
    AUD_CODEC_REG_T reg_list[] = ES8311_INIT_REG;
    int reg_count = (int)(sizeof(reg_list) / sizeof(reg_list[0]));
    qosa_uint8_t reg09 = 0x00;
    qosa_uint8_t reg0A = 0x00;
    qosa_uint8_t if_reg09 = CX_BOARD_AUDIO_ES8311_REG09_I2S;
    qosa_uint8_t if_reg0A = CX_BOARD_AUDIO_ES8311_REG0A_I2S;
    mprintf("[TTS][D1] cx_codec_init enter\r\n");
    mprintf("[TTS][D1] codec mode=%s reg_count=%d\r\n",
            (CX_BOARD_AUDIO_DIGITAL_IF_MODE == CX_BOARD_AUDIO_DIGITAL_IF_PCM) ? "PCM" : "I2S",
            reg_count);

    // Enable codec power/PA before initialization
    // CODEC_PA: GPIO17 (pad index), active high
    mprintf("[TTS][D1] enable codec PA gpio17\r\n");
    qosa_gpio_init(CX_BOARD_AUDIO_AMP_EN_PIN, QOSA_GPIO_DIRECTION_OUTPUT, QOSA_GPIO_PULL_UP, QOSA_GPIO_LEVEL_HIGH);
    qosa_task_sleep_ms(1000);  // Delay for power stabilization

    if (CX_BOARD_AUDIO_DIGITAL_IF_MODE == CX_BOARD_AUDIO_DIGITAL_IF_PCM)
    {
        /* User confirmed USP0 function number is 1 */
        qosa_pin_set_func(26, 1); /* USP0_MCLK path */
        qosa_pin_set_func(30, 1); /* USP0_BCLK path */
        qosa_pin_set_func(31, 1); /* USP0_LRCK path */
        qosa_pin_set_func(32, 1); /* USP0_DIN path  */
        qosa_pin_set_func(33, 1); /* USP0_DOUT path */
        mprintf("[TTS][D1] pcm usp0 pinmux func=1 pins={26,30,31,32,33}\r\n");
    }

    // pin set
    qosa_pin_set_func(67, 2);
    qosa_pin_set_func(66, 2);
    mprintf(
        "[TTS][D1] codec i2c pinmux scl_pin=%d sda_pin=%d func=%d\r\n",
        CX_BOARD_AUDIO_CODEC_SCL_PIN,
        CX_BOARD_AUDIO_CODEC_SDA_PIN,
        CX_BOARD_AUDIO_CODEC_PINMUX_FUNC
    );

    // initialize IIC
    ret = qosa_i2c_init(CX_BOARD_AUDIO_CODEC_I2C_PORT, QOSA_IIC_STANDARD_MODE);
    mprintf("[TTS][D1] qosa_i2c_init ret=%d\r\n", ret);

    qosa_task_sleep_ms(100);  // Reduced delay after I2C init

    // Configure the codec register
    for (int i = 0; i < reg_count; i++)
    {
        ret = qosa_i2c_write(CX_BOARD_AUDIO_CODEC_I2C_PORT, CX_TTS_ES8311_I2C_ADDR, reg_list[i].regAddr, (qosa_uint8_t *)&(reg_list[i].val), 1);
        if (reg_list[i].regAddr == 0x09)
        {
            reg09 = (qosa_uint8_t)reg_list[i].val;
        }
        else if (reg_list[i].regAddr == 0x0A)
        {
            reg0A = (qosa_uint8_t)reg_list[i].val;
        }
        if ((ret != 0) || (i == 0) || (i == (reg_count - 1)))
        {
            mprintf("[TTS][D1] codec write i=%d reg=0x%02X ret=%x\r\n", i, reg_list[i].regAddr, ret);
        }
        qosa_task_sleep_ms(1);
    }

    if (CX_BOARD_AUDIO_DIGITAL_IF_MODE == CX_BOARD_AUDIO_DIGITAL_IF_PCM)
    {
        if_reg09 = CX_BOARD_AUDIO_ES8311_REG09_PCM;
        if_reg0A = CX_BOARD_AUDIO_ES8311_REG0A_PCM;
    }

    ret = qosa_i2c_write(CX_BOARD_AUDIO_CODEC_I2C_PORT, CX_TTS_ES8311_I2C_ADDR, 0x09, &if_reg09, 1);
    mprintf("[TTS][D1] force if reg=0x09 val=0x%02X ret=%d\r\n", if_reg09, ret);
    ret = qosa_i2c_write(CX_BOARD_AUDIO_CODEC_I2C_PORT, CX_TTS_ES8311_I2C_ADDR, 0x0A, &if_reg0A, 1);
    mprintf("[TTS][D1] force if reg=0x0A val=0x%02X ret=%d\r\n", if_reg0A, ret);

    reg09 = if_reg09;
    reg0A = if_reg0A;
    mprintf("[TTS][D1] codec if reg09=0x%02X reg0A=0x%02X\r\n", reg09, reg0A);
    mprintf("[TTS][D1] cx_codec_init exit ret=%d\r\n", ret);
    return ret;
}

/**
 * @brief TTS callback function to handle TTS events
 * 
 * This function serves as a callback handler for TTS events, releasing a semaphore when TTS playback is completed.
 * 
 * @param event Type of TTS event that indicates the specific TTS event occurred
 * @param data Pointer to the event-related data
 * @param size Size of the event data
 * @return No return value
 */
static void cx_tts_callback(qosa_tts_event_t event, qosa_uint8_t *data, qosa_uint32_t size)
{
    (void)data;
    (void)size;
    mprintf("[TTS][D2] callback event=%d sem=%p\r\n", event, g_audio_tts_play_finish_sem);
    if ((event == QOSA_TTS_EVENT_PLAY_FINISH) && (g_audio_tts_play_finish_sem != QOSA_NULL))
    {
        qosa_sem_release(g_audio_tts_play_finish_sem);
    }
}

/**
 * @brief Audio TTS test function
 * 
 * This function tests the audio TTS (Text-to-Speech) functionality by configuring TTS parameters,
 * playing the specified text, waiting for playback completion using a semaphore, and finally
 * closing the TTS service.
 * 
 * @return int Return value, 0 indicates success, -1 indicates failure
 */
static int cx_tts_do_play(const char *text)
{
    qosa_int32_t ret = 0;
    qosa_tts_cfg_t config = {0};
    mprintf("[TTS][D3] cx_tts_do_play enter\r\n");

    if ((text == QOSA_NULL) || (text[0] == '\0'))
    {
        return -1;
    }

    /* 获取音频 HAL 互斥锁 (与录音共享)。
       ★ 原来是无期限等待: 一旦别处漏放(例如信号量创建失败那条路径), 这里就永久卡死,
       TTS 任务再也消费不了队列, 现场"按键有上报但没声音、只能重启"就是这么来的。
       改成限时等待, 拿不到就放弃这一次(下次按键再来), 保证任务永不死亡。 */
    if (g_audio_hal_mutex != QOSA_NULL) {
        if (qosa_sem_wait(g_audio_hal_mutex, 8000) != QOSA_OK) {
            mprintf("[TTS][W] audio hal busy>8s, drop this play\r\n");
            return -1;
        }
    }

    /* 功放只在本次播报期间上电(互斥锁内开关, 避免并发播报互相切断) */
    cx_tts_amp_power(1);
    qosa_task_sleep_ms(50);

    // Configure TTS parameter structure, set language to Chinese, callback function to tts_callback
    config.langusge = QOSA_TTS_LANGUAGE_CHN;
    config.callback = cx_tts_callback;

    ret = qosa_sem_create(&g_audio_tts_play_finish_sem, 0);
    mprintf("[TTS][D3] qosa_sem_create ret=%d sem=%p\r\n", ret, g_audio_tts_play_finish_sem);
    if (ret != QOSA_OK)
    {
        cx_tts_amp_power(0);
        /* ★ 这里原先只关功放就返回, 没有释放音频 HAL 互斥锁 —— 一旦走到(信号量耗尽),
           后续所有播报都会永久卡在 qosa_sem_wait(WAIT_FOREVER) 上, 表现就是
           "前几次能播, 之后按什么都没声音, 只能重启" */
        if (g_audio_hal_mutex != QOSA_NULL) qosa_sem_release(g_audio_hal_mutex);
        return ret;
    }

    ret = qosa_tts_open(&config);
    mprintf("[TTS][D3] qosa_tts_open ret=%d\r\n", ret);
    if (ret != 0)
    {
        qosa_sem_delete(g_audio_tts_play_finish_sem);
        g_audio_tts_play_finish_sem = QOSA_NULL;
        if (g_audio_hal_mutex != QOSA_NULL) qosa_sem_release(g_audio_hal_mutex);
        return ret;
    }
    g_cx_tts_opened = QOSA_TRUE;

    /* 应用 MQTT 设置: 音量(av)走 HAL 档位主控制(与 g2 一致, 引擎增益不动),
       语速(a_speed)直传引擎原始值: 0=正常语速(出厂默认),
       正值加快(最大+32767), 负值减慢(有效性待实测)。每次播报无条件下发,
       防止参数跨 open/close 残留。
       注: 引擎字符串表仅明示 NORMAL=0 与 MAX=+32767,
       日志回读 set 后 get 的值可判断是否被钳位 */
    {
        
        int sp_ret = qosa_tts_param_cfg_set(QOSA_TTS_CONFIG_SPEED, systemset.audio_speed);
        int chk_sp = qosa_tts_param_cfg_get(QOSA_TTS_CONFIG_SPEED);
        mprintf("[TTS][VOL] param_cfg_set SPEED=%d after=%d ret=%d\r\n",
                (int)systemset.audio_speed,  chk_sp, sp_ret);
    }
    if (systemset.aud_level != 0) {
        /* 主音量由 HAL 档位控制(1~11 直接对应枚举); 每次播报前重新下发,
           防止 tts open/close 重置 HAL 音量, 也让 av 指令免重启即时生效 */
        qosa_aud_set_volume((qosa_aud_vol_level_e)systemset.aud_level);
        mprintf("[TTS][VOL] aud_set_volume level=%d\r\n", (int)systemset.aud_level);
    }

    CX_TTS_LPM_VOTE(QOSA_FALSE);   /* 放音开始: 禁止休眠 */
    ret = qosa_tts_play(QOSA_TTS_ENCODING_GKB, text, qosa_strlen(text));
    mprintf("[TTS][D3] qosa_tts_play ret=%d\r\n", ret);
    if (ret != 0)
    {
        CX_TTS_LPM_VOTE(QOSA_TRUE);
        qosa_sem_delete(g_audio_tts_play_finish_sem);
        g_audio_tts_play_finish_sem = QOSA_NULL;
        qosa_tts_close(QOSA_FALSE);
        g_cx_tts_opened = QOSA_FALSE;
        cx_tts_amp_power(0);
        if (g_audio_hal_mutex != QOSA_NULL) qosa_sem_release(g_audio_hal_mutex);
        return ret;
    }

    /* 不能无限等待: 电池冷启动时 modem 音频服务/codec 就绪慢, qosa_tts_play 可能
       返回成功后 PLAY_FINISH 回调永远不来, TTS 任务会永久卡死在这里, 之后所有
       播报消息堆积且插 USB 也无法恢复(只能重新开机). 超时后释放音频资源并让
       下次播报重新初始化, 保证任务永不死亡. */
    ret = qosa_sem_wait(g_audio_tts_play_finish_sem, CX_TTS_PLAY_FINISH_TIMEOUT_MS);
    mprintf("[TTS][D3] qosa_sem_wait ret=%d\r\n", ret);
    CX_TTS_LPM_VOTE(QOSA_TRUE);   /* 放音结束(成功/失败): 恢复休眠许可 */
    if (QOSA_OK != ret)
    {
        mprintf("[TTS][D3] play finish timeout(%dms), reset tts for self-heal\r\n",
                CX_TTS_PLAY_FINISH_TIMEOUT_MS);
        qosa_sem_delete(g_audio_tts_play_finish_sem);
        g_audio_tts_play_finish_sem = QOSA_NULL;
        qosa_tts_close(QOSA_FALSE);
        g_cx_tts_opened = QOSA_FALSE;
        g_cx_tts_ready = QOSA_FALSE;   /* 下次播报重新执行 cx_tts_init() */
        cx_tts_amp_power(0);
        if (g_audio_hal_mutex != QOSA_NULL) qosa_sem_release(g_audio_hal_mutex);
        return -1;
    }

    qosa_sem_delete(g_audio_tts_play_finish_sem);
    g_audio_tts_play_finish_sem = QOSA_NULL;

    qosa_tts_close(QOSA_FALSE);
    g_cx_tts_opened = QOSA_FALSE;
    cx_tts_amp_power(0);
    if (g_audio_hal_mutex != QOSA_NULL) qosa_sem_release(g_audio_hal_mutex);
    mprintf("[TTS][D3] cx_tts_do_play exit ok\r\n");
    return 0;
}


/**
 * @brief tts demo processing function
 * @param arg Task parameter pointer
 * @return No return value
 *
 * This function demonstrates audio functions, including external codec initialization,
 * tts play and message handling
 */
static void cx_tts_process(void *arg) {
    qosa_int32_t ret = 0;
    
    qosa_task_sleep_sec(5);
    mprintf("[TTS][D4] cx_tts_process start\r\n");

    /* 电池开机(无 VBUS)时 modem 音频服务就绪/codec 电源轨建立的时序与 USB 开机不同,
       开机初期 qosa_aud_output_ctrl / cx_codec_init 可能瞬时失败。旧实现失败即 return,
       tts 任务死亡后所有播报消息永久堆积在队列中, 整场会话无声且插 USB 也无法恢复
       (现象: USB 开机全程正常, 电池开机全程无播报)。
       现改为有限重试; 重试仍失败也不再退出任务, 后续每次播报由 cx_tts_init 继续自愈 */
    qosa_aud_i2s_cfg_t i2s_aud_cfg = {0, 0, 1, 1};
    int init_retry;
    for (init_retry = 0; init_retry < 5; init_retry++)
    {
        ret = qosa_aud_output_ctrl(QOSA_AUDIO_OUTPUT_EXTERNAL, &i2s_aud_cfg);
        mprintf("[TTS][D4] qosa_aud_output_ctrl retry=%d ret=%d\r\n", init_retry, ret);
        if (ret == QOSA_OK)
        {
            break;
        }
        qosa_task_sleep_sec(2);
    }

    // Configure SoC side digital audio interface to PCM mode
    // to match ES8311 PCM mode (reg09=0x01, reg0A=0x01)
    {
        qosa_dai_t dai_cfg;
        memset(&dai_cfg, 0, sizeof(dai_cfg));

        // Get current default interface config for debugging
        ret = qosa_audio_get_stream_iface(&dai_cfg);
        mprintf("[TTS][D4] get_stream_iface ret=%d io=%d mode=%d fsync=%d clock=%d format=%d sample=%d\r\n",
                ret, dai_cfg.io, dai_cfg.mode, dai_cfg.fsync, dai_cfg.clock, dai_cfg.format, dai_cfg.sample);

        // Set PCM mode: io field selects interface type (0=I2S, 1=PCM)
        dai_cfg.io = 1;                // PCM/DSP mode
        dai_cfg.mode = 0;              // Master mode
        dai_cfg.fsync = 0;             // Short frame sync (PCM)
        dai_cfg.clock = 0;             // Default clock
        dai_cfg.format = 0;            // 16-bit
        dai_cfg.sample = QOSA_AUDIO_HAL_16K_SAMPLES;
        dai_cfg.num_slots = 0;
        dai_cfg.slot_mapping = 0;

        ret = qosa_audio_set_stream_iface(&dai_cfg);
        mprintf("[TTS][D4] set_stream_iface(PCM) ret=%d io=%d mode=%d fsync=%d clock=%d format=%d sample=%d\r\n",
                ret, dai_cfg.io, dai_cfg.mode, dai_cfg.fsync, dai_cfg.clock, dai_cfg.format, dai_cfg.sample);

        // Verify the setting took effect
        memset(&dai_cfg, 0, sizeof(dai_cfg));
        ret = qosa_audio_get_stream_iface(&dai_cfg);
        mprintf("[TTS][D4] verify_stream_iface ret=%d io=%d mode=%d fsync=%d\r\n",
                ret, dai_cfg.io, dai_cfg.mode, dai_cfg.fsync);
    }
    
    // External codec initialization (同样有限重试, 失败不退出任务, 见上方注释)
    for (init_retry = 0; init_retry < 5; init_retry++)
    {
        ret = cx_codec_init();
        mprintf("[TTS][D4] cx_codec_init retry=%d ret=%d\r\n", init_retry, ret);
        if (ret == 0)
        {
            break;
        }
        qosa_task_sleep_sec(2);
    }
    if (ret != 0)
    {
        mprintf("[ERR] codec init failed with ret=%d, keep tts task alive for self-heal\n", ret);
    }

    // Initial TTS test play
    SendMsg2AudioForTTSKey(AUDIO_TTS_START,0);
    qosa_task_sleep_sec(1);

    while(true) {
        ret = qosa_msgq_wait(cx_tts_message_queue, (qosa_uint8_t *)&tts_msg, sizeof(cx_event_t), QOSA_WAIT_FOREVER);

        mprintf("[TTS][D4] cx_tts_process.message:%d, param1:%x, param2:%x\n", 
                tts_msg.id, tts_msg.param1, tts_msg.param2);

        switch (tts_msg.id) {
        case MSG_IOT_TASK_TTS_AUDIO:
            mprintf("[TTS][D4] Received MSG_IOT_TASK_TTS_AUDIO, param1=%d, param2=%d\n", 
                    tts_msg.param1, tts_msg.param2);
            
            if(tts_msg.param1 == AUDIO_TTS_USER_DEFINE) {
                mprintf("[TTS][D4] Received AUDIO_TTS_USER_DEFINE, start playback\n");
                if(g_is_audio_on==0)
                {
                    
                }
                else {cx_tts_play_text(audio_tts_user_define_string);}
            }else if(tts_msg.param1 == AUDIO_TTS_REPLAY) {
                mprintf("[TTS][D4] TTS REPLAY mode\n");
                /* 必须同步 play_index, 否则 cx_audio_tts_start_play 会按旧索引
                   重播上一条文案, cx_audio.c 的 REPLAY 后动作分支不会触发 */
                audio_tts_play_index = AUDIO_TTS_REPLAY;
                cx_audio_tts_start_play();
            }else {
                audio_tts_play_index = tts_msg.param1;
                aud_tts_play_mqtt_status_idx = tts_msg.param2;
                mprintf("[TTS][D4] Normal TTS play, index:%d, ble_index:%d\n", 
                        audio_tts_play_index, aud_tts_play_mqtt_status_idx);
                cx_audio_tts_start_play();
            }
            break;
            
        case MSG_IOT_TASK_RECORD_AUDIO_DATA:
            mprintf("[TTS][D4] Received MSG_IOT_TASK_RECORD_AUDIO_DATA\n");
            // Handle record audio data

            break;
            
        default:
            mprintf("[TTS][D4] cx_tts_process received unknown message:%d\n", tts_msg.id);
            break;
        }
        qosa_task_sleep_ms(1);
    } 
}


int cx_tts_task_init(void) {
    QLOGV("enter UniRTOS TTS DEMO !!!");
    
    int err = QOSA_OK;

    /* 静默态播报的 3V3 回断定时器(单次): 播完空闲窗口到期把 3V3 断回静默状态。
       创建失败时退化为"播完立即回断", 功能不受影响 */
    if (qosa_timer_create(&s_tts_pwr_off_timer, cx_tts_pwr_off_cb, QOSA_NULL) != QOSA_OK)
    {
        s_tts_pwr_off_timer = QOSA_NULL;
        mprintf("[TTS][W] pwr-off timer create failed\r\n");
    }

    err = qosa_msgq_create(&cx_tts_message_queue, sizeof(cx_event_t), 10);  // Optimized from 20 to 10
    if (err != QOSA_OK) 
    {
        mprintf("qosa_msgq_create failed!!!!");
        return err;
    }

    if (g_unir_tts_demo_task == QOSA_NULL) {
        err = qosa_task_create(
            &g_unir_tts_demo_task,
            CX_TTS_TEST_TASK_STACK_SIZE,
            CX_TTS_TEST_TASK_PRIO,
            "tts_demo",
            cx_tts_process,
            QOSA_NULL,
            1
        );

        if(err != QOSA_OK) {
            mprintf("qosa_task_create failed!!!!");
            return err;
        }
    }
    return QOSA_OK;
}

qosa_int32_t cx_tts_init(void)
{
    qosa_int32_t ret = QOSA_OK;
    qosa_aud_i2s_cfg_t i2s_aud_cfg = {0, 0, 1, 1};

    if (g_cx_tts_ready == QOSA_TRUE)
    {
        return QOSA_OK;
    }

    ret = qosa_aud_output_ctrl(QOSA_AUDIO_OUTPUT_EXTERNAL, &i2s_aud_cfg);
    if (ret != QOSA_OK)
    {
        return ret;
    }

    // Configure SoC side digital audio interface to PCM mode
    {
        qosa_dai_t dai_cfg;
        memset(&dai_cfg, 0, sizeof(dai_cfg));
        dai_cfg.io = 1;                // PCM/DSP mode
        dai_cfg.mode = 0;              // Master mode
        dai_cfg.fsync = 0;             // Short frame sync (PCM)
        dai_cfg.clock = 0;
        dai_cfg.format = 0;            // 16-bit
        dai_cfg.sample = QOSA_AUDIO_HAL_16K_SAMPLES;
        dai_cfg.num_slots = 0;
        dai_cfg.slot_mapping = 0;
        ret = qosa_audio_set_stream_iface(&dai_cfg);
        mprintf("[TTS][D4] cx_tts_init set_stream_iface(PCM) ret=%d io=%d\r\n", ret, dai_cfg.io);
    }

    ret = cx_codec_init();
    if (ret != QOSA_OK)
    {
        return ret;
    }

    /* HAL 音量按 av 指令配置(1~11 直接对应枚举档位); 0=从未配置, 维持最大档旧行为 */
    qosa_aud_set_volume((qosa_aud_vol_level_e)(systemset.aud_level != 0 ?
                        systemset.aud_level : QOSA_AUD_VOLUME_LEVEL_11));

    g_cx_tts_ready = QOSA_TRUE;
    return QOSA_OK;
}

qosa_bool_t cx_tts_is_ready(void)
{
    return g_cx_tts_ready;
}

/* 系统即将进入 LPM 休眠时调用: 休眠会切断 codec/DMA 时钟并丢失 ES8311 寄存器/功放使能,
   这里把就绪标志清零, 使唤醒后的下一次播报在 cx_tts_init() 中重新执行 cx_codec_init(),
   避免电池供电休眠唤醒后"电量播报之类"无声的问题(开机播报在休眠前播放故正常)。 */
void cx_tts_invalidate(void)
{
    g_cx_tts_ready = QOSA_FALSE;
}



qosa_int32_t cx_tts_play_text(const char *text)
{
    qosa_int32_t ret = QOSA_OK;
    int attempt;
    int had_pwr;

    /* 连续播报(双击/三击): 取消上一条挂的回断, 复用同一次 3V3 上电 */
    if (s_tts_pwr_off_timer != QOSA_NULL)
    {
        qosa_timer_stop(s_tts_pwr_off_timer);
    }
    /* codec/功放挂在 3V3 轨上, 轨没电就先补上(静默态省电会断掉它) */
    had_pwr = cx_tts_ensure_rail_power();

    /* codec/功放所在 3V3 轨被断过(静默省电 / UWB 复位)后, 首次 init 可能因
       3V3 刚建立、I2C 上拉未稳而瞬时失败。旧实现一失败就返回, 这条播报被静默
       丢弃 —— 现象就是"运动退出静默后 MQTT 指令能收到但没声音"。
       这里做有限重试, 保证上电抖动期也能把这一次播报补回来。 */
    for (attempt = 0; attempt < 4; attempt++)
    {
        ret = cx_tts_init();
        if (ret == QOSA_OK)
        {
            break;
        }
        mprintf("[TTS][W] cx_tts_init fail ret=%d, retry=%d\r\n", ret, attempt + 1);
        qosa_task_sleep_ms(300);
    }
    if (ret != QOSA_OK)
    {
        mprintf("[TTS][W] cx_tts_init give up ret=%d, drop this play\r\n", ret);
    }
    else
    {
        s_tts_playing = 1;
        ret = cx_tts_do_play(text);
        s_tts_playing = 0;

        /* ★ 播报本身失败(不是 init 失败): 典型是 3V3 刚恢复、qosa_tts_open/play
           返回非 0, 旧实现直接把这一次播报丢掉 —— 现场"收到指令但没声音, 只能重启"。
           这里把音频链路作废重来一次: codec 重新初始化后再播, 成功即恢复。 */
        if (ret != QOSA_OK)
        {
            mprintf("[TTS][W] do_play fail ret=%d, reinit and retry once\r\n", ret);
            g_cx_tts_ready = QOSA_FALSE;
            cx_tts_amp_power(0);
            qosa_task_sleep_ms(200);
            if (cx_tts_init() == QOSA_OK)
            {
                s_tts_playing = 1;
                ret = cx_tts_do_play(text);
                s_tts_playing = 0;
                mprintf("[TTS] retry play ret=%d\r\n", ret);
            }
        }
    }

    /* 播完不立刻断电: 留一个空闲窗口, 连续按键可复用同一次上电;
       窗口到期由单次定时器回断, 回到静默省电状态 */
    if (had_pwr)
    {
        if (s_tts_pwr_off_timer != QOSA_NULL)
        {
            qosa_timer_start(s_tts_pwr_off_timer, CX_TTS_SILENT_PWR_IDLE_MS, QOSA_FALSE);
        }
        else
        {
            cx_tts_silent_power_release();   /* 定时器创建失败: 退化为播完立即回断 */
        }
    }

    /* 播报过程中 CX_TTS_LPM_VOTE(FALSE→TRUE) 会让平台重配唤醒 pad, 把按键 pad
       的中断使能清掉。静默态期间没有"静默进/出"再去 mount, 于是第二次按键就
       进不了 ISR —— 现场"第一次按有语音、过一会儿按就没反应"即此。
       只在静默临时供电(had_pwr)时重挂: 工作态由 LPM 常禁睡, pad 不会被重配。 */
    if (had_pwr)
    {
        cx_key_wakeup_pin_mount();
    }
    return ret;
}

/* 3V3 轨掉过电后主动重建音频链路(由退出静默 / UWB 复位断电后调用)。
 * 该轨同时给 ES8311 codec 和功放 PA 供电, 断过电它们就回到复位态,
 * 而 g_cx_tts_ready 仍是 TRUE 时后续播报不会重跑 cx_codec_init(),
 * 于是"有指令、无声音", 只能整机重启恢复。这里强制清标志并完整重初始化。
 * 拿不到音频锁说明正在放音, 直接放弃, 交给 cx_tts_play_text() 的懒加载自愈。 */
qosa_int32_t cx_tts_reinit(void)
{
    qosa_int32_t ret = QOSA_OK;
    int attempt;

    g_cx_tts_ready = QOSA_FALSE;
    /* 退出静默/轨已恢复场景: 3V3 由 cx_set_board_workrun() 保持上电, 撤销临时供电标记,
       并停掉可能挂着的回断定时器, 避免把工作态的 3V3 断掉 */
    s_tts_pwr_hold = 0;
    s_tts_pwr_lpm_held = 0;   /* 工作态由 cx_set_board_workrun() 的 cx_lpm_set_allow_sleep(0) 兜底 */
    if (s_tts_pwr_off_timer != QOSA_NULL)
    {
        qosa_timer_stop(s_tts_pwr_off_timer);
    }
    if (g_cx_tts_opened == QOSA_TRUE)
    {
        qosa_tts_close(QOSA_FALSE);
        g_cx_tts_opened = QOSA_FALSE;
    }

    if (g_audio_hal_mutex != QOSA_NULL)
    {
        if (qosa_sem_wait(g_audio_hal_mutex, 3000) != QOSA_OK)
        {
            mprintf("[TTS][W] reinit skip: audio busy\r\n");
            return QOSA_OK;
        }
    }

    for (attempt = 0; attempt < 3; attempt++)
    {
        ret = cx_tts_init();
        if (ret == QOSA_OK)
        {
            break;
        }
        mprintf("[TTS][W] reinit fail ret=%d, retry=%d\r\n", ret, attempt + 1);
        qosa_task_sleep_ms(300);
    }

    if (g_audio_hal_mutex != QOSA_NULL)
    {
        qosa_sem_release(g_audio_hal_mutex);
    }
    /* cx_codec_init() 会为初始化把功放拉高; 重建完成即处于"待播报"状态,
       这里立刻关掉, 否则退出静默后 PA 静态电流(十几 mA)会一直挂着 */
    cx_tts_amp_power(0);
    mprintf("[TTS] reinit after power cycle: ret=%d\r\n", ret);
    return ret;
}


void cx_tts_deinit(void)
{
    if (g_cx_tts_opened == QOSA_TRUE)
    {
        qosa_tts_close(QOSA_FALSE);
        g_cx_tts_opened = QOSA_FALSE;
    }

    if (g_audio_tts_play_finish_sem != QOSA_NULL)
    {
        qosa_sem_delete(g_audio_tts_play_finish_sem);
        g_audio_tts_play_finish_sem = QOSA_NULL;
    }

    g_cx_tts_ready = QOSA_FALSE;
}
