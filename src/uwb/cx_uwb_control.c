#include <stdio.h>
#include <string.h>
#include <time.h>
#include <stdlib.h>

#include "qosa_sys.h"
#include "qosa_uart.h"
#include "cx_uart.h"
#include "cx_system.h"
#include "cx_datacall.h"
#include "cx_gpio.h"
#include "cx_uwb_control.h"
#include "cx_main.h"
#include "cx_tts.h"          /* 3V3 断电会复位音频 codec: cx_tts_invalidate() */

/*===========================================================================
 * UWB (V7) 模块业务驱动, 由 cx_tracker_app_new_g2/cx_user/cx_uwb_control.c 迁移:
 *   - ql_uart_read/write        -> qosa_uart_read/qosa_uart_write
 *   - ql_rtos_task_sleep_ms/s   -> qosa_task_sleep_ms
 *   - ext_cmd_uart              -> qosa_uart_write(EXT_UART_PORT, ...)
 *   - cx_set_ext_power(P55)     -> 本平台复用 VDD_3V3_EN(GNSS_LDO_EN) 做模块断电
  ===========================================================================*/

/*===========================================================================
 * Macro
  ===========================================================================*/
#define CX_UWB_PWR_PIN              VDD_3V3_EN   /* 本平台无独立 UWB 电源脚, 复用 3V3 使能脚 */
#define CX_UWB_TASK_STACK_SIZE      4096
#define CX_UWB_TASK_PRIO            QOSA_PRIORITY_NORMAL
#define CX_UWB_TASK_NAME            "uwb_task"

#define CX_UWB_POLL_PERIOD_MS       1000   /* 串口轮询周期 (与 800M cx_main 主循环 1s 一致) */
#define CX_UWB_IDLE_PERIOD_MS       5000   /* 静默/关闭 UWB 时的轮询周期, 避免频繁唤醒影响休眠 */
#define CX_UWB_VER_REQ_TICKS        21     /* 每 21s 主动发一次 VER (=1s 轮询 x 21) */
#define CX_UWB_VER_LOST_SEC         90     /* 超过 90s 收不到 VER 视为模块异常, 复位模块 */
#define CX_UWB_POS_LOST_SEC         30     /* 超过 30s 收不到 #POS 清除连接标志 */
#define CX_UWB_BAT_DEFAULT_SEC      60     /* uwb_i 兜底值 (与旧应用 <=0 或 >=1800 时取 60 一致) */

/*===========================================================================
 * Variable
  ===========================================================================*/
int  cx_g_uwb_connect_flag = 0;
int  cx_g_uwb_pos_time = 0;
int  cx_g_uwb_ver_time = 0;
char cx_g_uwb_version[128] = {0};
volatile int cx_g_uwb_ota_busy = 0;

static volatile int s_uwb_reinit_req = 0;
/* VER 超时连续计数: 前几次允许断电复位(模块真挂死), 之后只重建串口不再断 3V3。
   原因: VDD_3V3_EN 同轨还带 ES8311 codec/功放与 GNSS LDO, 模块不在位/不应答时
   每 90s 断一次电会让 codec 反复复位(现场"按键不播报")、并可能打断正在进行的
   静默定位。有应答立即清零, 正常设备行为不变。 */
static int s_uwb_ver_lost_cnt = 0;
/* 置位时表示 3V3 已由调用方(退出静默)恢复供电, 本次只需重建串口, 不再上下电 */
static volatile int s_uwb_reinit_skip_pwrcycle = 0;
static qosa_task_t  s_uwb_task_handle = QOSA_NULL;
/* 3V3 使能脚的当前电平(-1: 未知), 用于抑制重复写同一电平造成的额外跳变 */
static int s_uwb_pwr_state = -1;

/*===========================================================================
 * 回包解析回调
  ===========================================================================*/
static int uwb_parse_get_ver_state(char *val)
{
    /* sn=E4956EA7121E hw=7.0 cbid=FFFF fw=rtls-radio_5.22.0-FEM-RC1
       与 new_g2 一致: 回调静默, 应答可见性由 cx_uwb_control_process 的原始转储提供 */
    qosa_memset(cx_g_uwb_version, 0, sizeof(cx_g_uwb_version));
    sscanf(val, "%127[^\n]", cx_g_uwb_version);
    cx_g_uwb_ver_time = (int)time(NULL);
    s_uwb_ver_lost_cnt = 0;            /* 有应答: 复位计数, 下次超时仍可正常断电复位 */
    return 0;
}

static int uwb_parse_set_uart_state(char *val)
{
    (void)val;
    return 0;
}

/*
No RTLS WIN:  #NWK win=disc uwb_ch=3
RTLS WIN:     #NWK win=conn win_id=ABCD uwb_ch=3
*/
static int uwb_parse_get_connect_state(char *val)
{
    (void)val;
    return 0;
}

static int uwb_parse_get_disconnect_state(char *val)
{
    (void)val;
    cx_g_uwb_connect_flag = 0;
    return 0;
}

static int uwb_out_en_state(char *val)
{
    (void)val;
    return 0;
}

static int uwb_cbdidforce_state(char *val)
{
    (void)val;
    return 0;
}

static int uwb_cbdhcforce_state(char *val)
{
    (void)val;
    return 0;
}

/* 解析 "#POS x=-423449 y=191791 z=1008 sl=14 ..." 中 x/y/z/sl */
static int parse_data_frame(const char *data, int *x, int *y, int *z, int *sl)
{
    const char *ptr = data;
    int parsed = 0;

    while (*ptr) {
        if (strncmp(ptr, "x=", 2) == 0) {
            *x = atoi(ptr + 2);
            parsed++;
        } else if (strncmp(ptr, "y=", 2) == 0) {
            *y = atoi(ptr + 2);
            parsed++;
        } else if (strncmp(ptr, "z=", 2) == 0) {
            *z = atoi(ptr + 2);
            parsed++;
        } else if (strncmp(ptr, "sl=", 3) == 0) {
            *sl = atoi(ptr + 3);
            parsed++;
        }

        while (*ptr && *ptr != ' ' && *ptr != '\t') ptr++;
        while (*ptr == ' ' || *ptr == '\t') ptr++;
    }

    return (parsed == 4) ? 0 : -1;
}

static int uwb_pos_xyz_state(char *val)
{
    int x = 0, y = 0, z = 0, sl = 0;

    if (strlen(val) > 0) {
        if (parse_data_frame(val, &x, &y, &z, &sl) == 0) {
            if (x > 0) {
                cx_g_uwb_pos_time = (int)time(NULL);
                cx_g_uwb_connect_flag = 1;
            }
        }
    }
    return 0;
}

/*===========================================================================
 * 命令 <-> 回包 映射表 (表项顺序与 uwb_command_e 一致, 可直接用下标 c 取表)
  ===========================================================================*/
struct uwb_rec_msg_map_t
{
    uwb_command_e c;
    char *command;
    char *key;
    int (*pc)(char *);
};

static struct uwb_rec_msg_map_t g_uwb_rec_msg_map[] = {
    {.c = UWB_GET_VER,        .command = "VER\r\n",                .key = "sn=",              .pc = uwb_parse_get_ver_state},
    {.c = UWB_EN_UART,        .command = "CFG UART cmd=on\r\n",    .key = "#CFG UART cmd=on", .pc = uwb_parse_set_uart_state},
    {.c = UWB_CONNECT_MSG,    .command = "AT+QNETDEVCTL?\r\n",     .key = "#NWK win=conn",    .pc = uwb_parse_get_connect_state},
    {.c = UWB_DISCONNECT_MSG, .command = "AT+CREG?\r\n",           .key = "#NWK win=disc",    .pc = uwb_parse_get_disconnect_state},
    {.c = UWB_CBD_ID_FORCE,   .command = "CFG CBD id_force=ffff\r\n", .key = "#CMD_ERR",       .pc = uwb_cbdidforce_state},
    {.c = UWB_CBD_HC_FORCE,   .command = "CFG CBD hc_force=00\r\n", .key = "#CFG CBD id=",     .pc = uwb_cbdhcforce_state},
    {.c = UWB_OUT_EN_MSG,     .command = "CFG OUT en=P\r\n",       .key = "#CFG OUT en=P",    .pc = uwb_out_en_state},
    {.c = UWB_PARSE_MSG,      .command = "",                       .key = "#POS x=",          .pc = uwb_pos_xyz_state},
    {.c = UWB_BAT_MSG,        .command = "",                       .key = "#MSG hex=",        .pc = uwb_parse_set_uart_state},
};

#define UWB_MSG_MAP_NUM (int)(sizeof(g_uwb_rec_msg_map) / sizeof(struct uwb_rec_msg_map_t))

static char uwb_r_data[512];

/*===========================================================================
 * API
  ===========================================================================*/
int uwb_get_connect_state(void)
{
    return cx_g_uwb_connect_flag;
}

static int uwb_make_bat_msg_data(char *data, int data_len)
{
    char str[64] = {0};
    char strhex[128] = {0};
    int i, len;
    float bvol;

    bvol = module_data.bvol;
    bvol = bvol / (float)1000;

    snprintf(str, sizeof(str), "{\"sn\":\"%s\",\"ba\":\"%d\",\"vol\":\"%.01f\"}",
             systemset.SN, (int)module_data.mvol, bvol);

    len = (int)strlen(str);
    if (len > (int)(sizeof(strhex) / 2)) {
        len = (int)(sizeof(strhex) / 2);
    }
    for (i = 0; i < len; i++) {
        snprintf(&strhex[i * 2], 3, "%02X", (unsigned char)str[i]);
    }
    snprintf(data, data_len, "MSG hex=%s\r\n", strhex);

    return (int)strlen(strhex);
}

int set_uwb_command(uwb_command_e c)
{
    int ret = -1;
    char strhex[256] = {0};
    const char *command;
    int i;

    for (i = 0; i < UWB_MSG_MAP_NUM; i++) {
        if (c == g_uwb_rec_msg_map[i].c) {
            command = g_uwb_rec_msg_map[i].command;
            mprintf("wirte :%s\n", command);
            if (c == UWB_BAT_MSG) {
                uwb_make_bat_msg_data(strhex, sizeof(strhex));
                command = strhex;
            }
            if (command[0] == '\0') {
                return -1;   /* 纯解析表项, 不下发命令 */
            }
            if (qosa_uart_write(EXT_UART_PORT, (unsigned char *)command, (int)strlen(command)) < 0) {
                mprintf("UWB write fail\r\n");
                ret = -1;
            } else {
                ret = 0;
            }
            break;
        }
    }

    return ret;
}

int cx_uwb_control_process(void)
{
    int read_len;
    int i;

    if (cx_g_uwb_ota_busy) {
        return 0;
    }

    qosa_memset(uwb_r_data, 0, sizeof(uwb_r_data));
    read_len = qosa_uart_read(EXT_UART_PORT, (unsigned char *)uwb_r_data, sizeof(uwb_r_data) - 1);
    if (read_len > 0) {
        uwb_r_data[read_len] = '\0';
        mprintf("cx_uwb_control_process:%s,%d\r\n", uwb_r_data, read_len);
        for (i = 0; i < UWB_MSG_MAP_NUM; i++) {
            char *key = strstr(uwb_r_data, g_uwb_rec_msg_map[i].key);
            if (key) {
                g_uwb_rec_msg_map[i].pc(key);
                /* 一包数据可能包含多条应答, 不 break */
            }
        }
    }
    return read_len;
}

/* 供 OTA/DFU 直接读串口使用 */
int cx_uwb_uart_read(char *data, int read_len)
{
    int len;

    len = qosa_uart_read(EXT_UART_PORT, (unsigned char *)data, read_len);
    if (len < 0) {
        len = 0;
    }
    data[len] = '\0';
    return len;
}

void cx_uwb_uart_init(void)
{
    set_uwb_command(UWB_GET_VER);
    qosa_task_sleep_ms(300);
    cx_uwb_control_process();

    set_uwb_command(UWB_EN_UART);
    qosa_task_sleep_ms(300);
    cx_uwb_control_process();

    set_uwb_command(UWB_OUT_EN_MSG);
    qosa_task_sleep_ms(300);
    cx_uwb_control_process();

    set_uwb_command(UWB_CBD_ID_FORCE);
    qosa_task_sleep_ms(300);
    cx_uwb_control_process();

    set_uwb_command(UWB_CBD_HC_FORCE);
    qosa_task_sleep_ms(300);
    cx_uwb_control_process();

    mprintf("UWB init done, ver=%s\r\n", cx_g_uwb_version);
}

void cx_uwb_set_power(int on)
{
    qosa_pin_cfg_t pin_cfg;
    int changed;

    /* ★ 原来"缓存状态没变就直接 return"是错的: 开机 cx_gpio_init() 已把该脚置 HIGH,
       但 s_uwb_pwr_state 还是初值 0; uwb_en=0 的机器又不会在 UWB 任务里把缓存置 1。
       此时进静默调 cx_uwb_set_power(0) 会因"缓存已是 0"直接返回, 3V3 轨根本断不掉 ——
       现场表现就是"静默了但电流降不下来、根本不像进了静默"。
       现在每次都按目标电平驱动一次(写同一电平不会产生边沿, 无副作用),
       缓存只用来决定要不要打日志, 保证硬件状态永远与我们的意图一致。 */
    changed = (s_uwb_pwr_state != on);
    s_uwb_pwr_state = on;

    qosa_memset(&pin_cfg, 0, sizeof(qosa_pin_cfg_t));
    qosa_get_pin_default_cfg(CX_UWB_PWR_PIN, &pin_cfg);
    qosa_gpio_set_direction(pin_cfg.gpio_num, QOSA_GPIO_DIRECTION_OUTPUT);
    qosa_gpio_set_level(pin_cfg.gpio_num,
                        on ? QOSA_GPIO_LEVEL_HIGH : QOSA_GPIO_LEVEL_LOW);
    if (changed) {
        mprintf("UWB power %s\r\n", on ? "on" : "off");
    }
}

/* 供其它模块查询 3V3 轨当前是否已上电: 静默态按键播报需要临时上电再回断 */
int cx_uwb_power_is_on(void)
{
    return (s_uwb_pwr_state == 1) ? 1 : 0;
}

/* 注意: 本平台 VDD_3V3_EN 同时是内置 GNSS LDO 使能, 也同时给音频 codec/功放供电,
   断电窗口(100ms)内它们都会掉电, 重新上电后 GNSS 由模组自动重启,
   音频 codec 必须让 TTS 侧失效重初始化, 否则之后播报"有指令无声音" */
void cx_uwb_reset_init(void)
{
    cx_tts_invalidate();          /* 3V3 即将掉电: 音频链路作废, 下次播报重初始化 */
    cx_uwb_set_power(0);
    qosa_task_sleep_ms(100);
    cx_uwb_set_power(1);
    qosa_task_sleep_ms(3000);
    cx_uwb_uart_init();
}

void cx_uwb_request_reinit(void)
{
    s_uwb_reinit_req = 1;
}

void cx_uwb_request_reinit_after_power_on(void)
{
    s_uwb_reinit_skip_pwrcycle = 1;
    s_uwb_reinit_req = 1;
}

/*===========================================================================
 * 控制任务: 上电初始化 -> 轮询回包 -> 周期 VER -> 周期电量上报 -> 异常复位
  ===========================================================================*/
static void cx_uwb_task(void *param)
{
    int ver_ticks = 0;
    time_t time_now;
    time_t last_bat = 0;   /* 初值 0: 与旧应用一致, 首轮立即上报一次电量 */
    int bat_sec;

    (void)param;

    /* 等模组启动完成 */
    qosa_task_sleep_ms(5000);

    if (systemset.uwb_en) {
        /* VDD_3V3_EN 已在 cx_gpio_init() 中置 HIGH(该脚同时给内置 GNSS 供电),
           模组此刻其实已上电, 这里不再重复写使能脚, 保证上电初始化只经历一次 3V3 跳变 */
        s_uwb_pwr_state = 1;
        qosa_task_sleep_ms(3000);
        cx_uwb_uart_init();
    }

    while (1) {
        /* 升级期间让出串口 */
        if (cx_g_uwb_ota_busy) {
            qosa_task_sleep_ms(1000);
            continue;
        }

        /* 远程开关 uwb_en 后重新上下电 + 初始化 */
        if (s_uwb_reinit_req) {
            s_uwb_reinit_req = 0;
            cx_g_uwb_connect_flag = 0;
            if (systemset.uwb_en) {
                if (s_uwb_reinit_skip_pwrcycle) {
                    /* 退出静默: 3V3 轨刚由 cx_uwb_set_power(1) 恢复, 模块已重新上电,
                       只需等启动完成并重建串口。若在这里再断一次电, 同一轨上的
                       ES8311/功放会被二次复位, 退出静默后的播报又会无声 */
                    s_uwb_reinit_skip_pwrcycle = 0;
                    qosa_task_sleep_ms(3000);
                    cx_uwb_uart_init();
                    mprintf("UWB reinit after 3V3 on (no extra power cycle)\r\n");
                } else {
                    cx_uwb_reset_init();
                }
            } else {
                s_uwb_reinit_skip_pwrcycle = 0;
                /* VDD_3V3_EN 同时给内置 GNSS LDO 供电, 不能为关 UWB 而长期拉低,
                   这里只停止串口交互, 供电保持 */
                mprintf("UWB disabled, 3V3 rail kept on for GNSS\r\n");
            }
            ver_ticks = 0;
            last_bat = 0;
        }

        /* 与旧应用一致: 升级中/静默模式 完全暂停 UWB 串口交互 */
        if ((updategrade_flag == 0) && (cx_g_silent_flag == 0) &&
            systemset.uwb_en) {
            time_now = time(NULL);
            cx_uwb_control_process();

            /* 周期查询版本 */
            if (++ver_ticks >= CX_UWB_VER_REQ_TICKS) {
                ver_ticks = 0;
                set_uwb_command(UWB_GET_VER);
            }

            /* VER 超过 90s 无应答 -> 复位模块, 并重新计时(与旧应用 90s 重触发节奏一致)。
               ★ 只前 3 次断电复位: 模块不在位/持续不应答时, 反复断 3V3 会连带复位
               codec/功放(按键不播报)并可能打断静默定位。3 次之后改为只重建串口,
               供电保持, 保证音频与定位不被周期性打断。 */
            if (cx_g_uwb_ver_time != 0 &&
                (time_now - (time_t)cx_g_uwb_ver_time) > CX_UWB_VER_LOST_SEC) {
                cx_g_uwb_ver_time = (int)time_now;
                s_uwb_ver_lost_cnt++;
                if (s_uwb_ver_lost_cnt <= 3) {
                    mprintf("UWB no VER for %ds, reset(%d)\r\n",
                            CX_UWB_VER_LOST_SEC, s_uwb_ver_lost_cnt);
                    cx_uwb_reset_init();
                } else {
                    mprintf("UWB no VER for %ds, uart reinit only (3V3 kept)\r\n",
                            CX_UWB_VER_LOST_SEC);
                    cx_uwb_uart_init();
                }
                ver_ticks = 0;
            }

            /* 定位超时 -> 清除连接标志 */
            if (cx_g_uwb_connect_flag &&
                (time_now - (time_t)cx_g_uwb_pos_time) > CX_UWB_POS_LOST_SEC) {
                cx_g_uwb_connect_flag = 0;
            }

            /* 周期向模块上报本机电量 (uwb_i; <=0 或 >=1800 兜底 60s; 首轮立即上报) */
            bat_sec = (int)systemset.uwb_i;
            if ((bat_sec <= 0) || (bat_sec >= 1800)) {
                bat_sec = CX_UWB_BAT_DEFAULT_SEC;
            }
            if ((time_now - last_bat) > (time_t)bat_sec) {
                last_bat = time_now;
                set_uwb_command(UWB_BAT_MSG);
            }
        } else {
            ver_ticks = 0;
        }

        /* 静默/关闭 UWB/升级期间没必要 100ms 醒一次, 否则会把 LPM 的 delay_time
           反复顶掉, 模组进不了 sleep; 业务态保持原 100ms 轮询 */
        if ((updategrade_flag == 0) && (cx_g_silent_flag == 0) &&
            systemset.uwb_en) {
            qosa_task_sleep_ms(CX_UWB_POLL_PERIOD_MS);
        } else {
            qosa_task_sleep_ms(CX_UWB_IDLE_PERIOD_MS);
        }
    }
}

void cx_uwb_task_init(void)
{
    if (s_uwb_task_handle != QOSA_NULL) {
        return;
    }
    if (qosa_task_create(&s_uwb_task_handle,
                         CX_UWB_TASK_STACK_SIZE,
                         CX_UWB_TASK_PRIO,
                         CX_UWB_TASK_NAME,
                         cx_uwb_task,
                         QOSA_NULL) != QOSA_OK) {
        mprintf("UWB task create failed\r\n");
        s_uwb_task_handle = QOSA_NULL;
        return;
    }
    mprintf("UWB task created\r\n");
}
