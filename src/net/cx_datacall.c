/*================================================================
  Copyright (c) 2020 Quectel Wireless Solution, Co., Ltd.  All Rights Reserved.
  Quectel Wireless Solution Proprietary and Confidential.
=================================================================*/
/*=================================================================

                        EDIT HISTORY FOR MODULE

This section contains comments describing changes made to the module.
Notice that changes are listed in reverse chronological order.

WHEN              WHO         WHAT, WHERE, WHY
------------     -------     -------------------------------------------------------------------------------

=================================================================*/



#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>

#include "qosa_sys.h"
#include "qosa_network.h"
#include "qosa_power.h"

#include "qosa_log.h"
#include "qosa_datacall.h"
#include "qosa_ip_addr.h"
#include "qosa_adc.h"
#include "qosa_gpio.h"
#include "qosa_pinctrl.h"

#include "cx_uart.h"
#include "cx_gpio.h"

#include "cx_flash.h"
#include "cx_system.h"
#include "cx_datacall.h"
#include "cx_cw2015.h"
#include "cx_quence_msg.h"
#include "cx_led_task.h"

Module_Data_T module_data;
int g_network_status = 0;
int bat_test_mvol = -1;    /* 电量模拟测试值, -1=关闭 (串口 $$bat 命令设置) */

int cx_datacall_register(char *ip)
{
    qosa_datacall_errno_e ret = 0;
    // int i = 0;
    qosa_datacall_conn_t conn = 0;
    qosa_datacall_ip_info_t info = {0};
    char ip4_addr_str[64] = {0};
    qosa_uint8_t nSim = CX_SIM_IDX;
    int profile_idx = CX_PROFILE_IDX;

    /* 已注网时不置搜网标志, 避免每次 MQTT 重连都调本函数时绿灯闪跳一下;
       未注网才置标志并闪灯 (wait_attached 已注网时立即返回, 不额外耗时) */
    if(qosa_datacall_wait_attached(nSim, 1) != QOSA_TRUE)
    {
        SendMsg2mainForLedSet(CX_LED_SEARCH_NET_FLAG,1);
        qosa_task_sleep_sec(1);
    }
    cx_uart_log("========== cx_datacall_register start ==========");
    cx_uart_log("wait for network register done");
    
    // 等待网络注册 - 新SDK使用qosa_datacall_wait_attached
    qosa_bool_t is_attached = qosa_datacall_wait_attached(nSim, 120);
    if(is_attached == QOSA_TRUE){
        cx_uart_log("====network registered!!!!====");
    }else{
        g_network_status = 0;
        cx_uart_log("====network register failure!!!!!====");
        goto exit;
    }

    // 创建数据连接对象
    conn = qosa_datacall_conn_new(nSim, profile_idx, QOSA_DATACALL_CONN_TCPIP);
    
    // 检查数据连接信息，判断PDP是否激活
    if (QOSA_DATACALL_ERR_NO_ACTIVE == qosa_datacall_get_ip_info(conn, &info))
    {
        cx_uart_log("===start data call====");
        // PDP未激活，开始同步激活流程
        ret = qosa_datacall_start(conn, 30);  // 30秒超时
        cx_uart_log("===data call result:%d", ret);
        if(QOSA_DATACALL_OK != ret){
            cx_uart_log("====data call failure!!!!=====");
            goto exit;
        }
        
        // 重新获取IP信息
        ret = qosa_datacall_get_ip_info(conn, &info);
        if(ret != QOSA_DATACALL_OK){
            cx_uart_log("qosa_datacall_get_ip_info ret: %d", ret);
            qosa_datacall_stop(conn, 5000); // 等待最多5秒
            goto exit;
        }
    }
    
    cx_uart_log("info.ip_type: %d", info.ip_type);
    
    // 处理IPv4地址
    if(info.ip_type == QOSA_PDP_IPV4 || info.ip_type == QOSA_PDP_IPV4V6)
    {
        qosa_ip_addr_inet_ntop(QOSA_IP_ADDR_AF_INET, &info.ipv4_ip.addr.ipv4_addr, ip4_addr_str, sizeof(ip4_addr_str));
        cx_uart_log("IPv4 addr: %s", ip4_addr_str);
        if(ip != NULL)
        {
            sprintf(ip, "%s", ip4_addr_str);
        }
        
        qosa_ip_addr_inet_ntop(QOSA_IP_ADDR_AF_INET, &info.pri_dns.addr.ipv4_addr, ip4_addr_str, sizeof(ip4_addr_str));
        cx_uart_log("IPv4 pri_dns: %s", ip4_addr_str);
        
        qosa_ip_addr_inet_ntop(QOSA_IP_ADDR_AF_INET, &info.sec_dns.addr.ipv4_addr, ip4_addr_str, sizeof(ip4_addr_str));
        cx_uart_log("IPv4 sec_dns: %s", ip4_addr_str);
    }
    
    g_network_status = 1;
    /* 注网+拨号成功: 必须清除搜网标志, 否则 LED 任务 while(led_run_flag)
       永不退出, 绿灯 200ms 节拍无限闪 (原工程此处误写为置1) */
    SendMsg2mainForLedSet(CX_LED_SEARCH_NET_FLAG,0);
    return 0;
exit:

    SendMsg2mainForLedSet(CX_LED_SEARCH_NET_FLAG,0);
    return -1;
}


/* ADC0 外部分压还原系数: Vbat = Vadc * NUM/DEN (R_bottom=51k, R_top=100k, 总151k → 151/51) */
#define ADC0_DIVIDER_NUM   151
#define ADC0_DIVIDER_DEN   51

/* 电池在位判定阈值: ADC0 分压还原后电压低于此值视为电池已拔掉
   (锂电放电截至 3.0V, 2000mV 以下只可能是电池断开后的浮空读数) */
#define BAT_PRESENT_MIN_MV   2000

/*=============================================================================
 * 电量测量方案 (2026-11-04 改版):
 * - 新硬件 (chip_id==0): CW2015 电量计 (软件 I2C, SCL=pin28/SDA=pin29),
 *   SOC 与电池电压均由芯片直接给出, 原 ADC0+充放电 LUT 模型已停用不参与编译;
 *   充放电状态仍读 5V_IN_LEVEL(物理引脚81, 低=充电) 供上报
 * - 老硬件 (chip_id==1): 不区分充放电, 直接按 VBAT 电压查放电 LUT 判断电量
 * - 其他 chip_id: ADC0 分压 + 线性分段 (保留)
 *===========================================================================*/
typedef struct {
    uint16_t vol_mv;    /* 电压 mV */
    uint8_t  soc;       /* 电量百分比 */
} bat_soc_lut_t;

/* 放电: 电压(mV) -> SOC(%), 2A 实测放电曲线 (降序) */
static const bat_soc_lut_t g_bat_discharge_lut[] = {
    { 4183, 100 }, { 4041,  95 }, { 3973,  90 }, { 3908,  85 }, { 3848,  80 },
    { 3793,  75 }, { 3742,  70 }, { 3697,  65 }, { 3657,  60 }, { 3623,  55 },
    { 3595,  50 }, { 3569,  45 }, { 3538,  40 }, { 3511,  35 }, { 3477,  30 },
    { 3442,  25 }, { 3400,  20 }, { 3353,  15 }, { 3294,  10 }, { 3205,   0 },
    
};
#define BAT_DISCHARGE_LUT_SIZE  (sizeof(g_bat_discharge_lut) / sizeof(g_bat_discharge_lut[0]))

/* 充电: 电压(mV) -> SOC(%), CC 段实测 + CV 段线性外延至 4.35V (降序) */
#if 0   /* ===== 原 ADC0+充放电模型已停用, 不参与编译 ===== */
static const bat_soc_lut_t g_bat_charge_lut[] = {
    { 4350, 100 }, { 4300,  95 }, { 4250,  90 }, { 4200,  85 }, { 4150,  80 },
    { 4100,  75 }, { 4049,  65 }, { 4040,  60 }, { 4021,  55 }, { 4005,  50 },
    { 3988,  45 }, { 3967,  40 }, { 3939,  35 }, { 3903,  30 }, { 3859,  25 },
    { 3812,  20 }, { 3767,  15 }, { 3721,  10 }, { 3676,   5 }, { 3494,   0 },
};
#define BAT_CHARGE_LUT_SIZE  (sizeof(g_bat_charge_lut) / sizeof(g_bat_charge_lut[0]))

/* 充电时间曲线: 充电累计秒数 -> SOC 增量(%), CC 快 + CV 慢 */
typedef struct {
    uint16_t time_s;    /* 累计充电时长(秒) */
    uint8_t  soc_inc;   /* 相对起点的 SOC 增量(%) */
} bat_charge_curve_t;

static const bat_charge_curve_t g_charge_curve[] = {
    {   0,   0 }, { 300,   8 }, { 600,  16 }, { 900,  24 }, {1200,  32 },
    {1500,  40 }, {1800,  48 }, {2100,  56 }, {2400,  64 }, {3000,  72 },
    {3600,  80 }, {4800,  90 }, {6000, 100 },
};
#define CHARGE_CURVE_SIZE  (sizeof(g_charge_curve) / sizeof(g_charge_curve[0]))
#endif  /* ===== 原充电 LUT/时间曲线停用结束 ===== */

/* 电压 -> SOC: 查表 + 线性插值 (表按电压降序排列) */
static uint8_t bat_voltage_to_soc(const bat_soc_lut_t *lut, int size, uint32_t vol_mv)
{
    int i;

    if (vol_mv <= lut[size - 1].vol_mv) {
        return 0;
    }
    if (vol_mv >= lut[0].vol_mv) {
        return 100;
    }
    for (i = 0; i < size - 1; i++) {
        uint16_t v0 = lut[i].vol_mv;
        uint16_t v1 = lut[i + 1].vol_mv;
        if (vol_mv >= v1 && vol_mv <= v0) {
            uint8_t s0 = lut[i].soc;
            uint8_t s1 = lut[i + 1].soc;
            return s0 - (uint8_t)((uint32_t)(s0 - s1) * (v0 - vol_mv) / (v0 - v1));
        }
    }
    return 0;
}

/* 读 5V_IN_LEVEL(pin81) 判断是否充电: 低=5V输入=充电中 (低有效) */
int cx_5v_in_charging(void)
{
    static uint8_t pin_inited = 0;
    static qosa_uint32_t gpio_num = 0;
    qosa_pin_cfg_t pin_cfg = {0};
    qosa_gpio_level_e lvl = QOSA_GPIO_LEVEL_HIGH;

    if (!pin_inited) {
        qosa_get_pin_default_cfg(FIVE_V_IN_LEVEL, &pin_cfg);
        qosa_pin_set_func(FIVE_V_IN_LEVEL, pin_cfg.gpio_func);
        qosa_gpio_init(pin_cfg.gpio_num, QOSA_GPIO_DIRECTION_INPUT, QOSA_GPIO_PULL_NONE, QOSA_GPIO_LEVEL_LOW);
        gpio_num = pin_cfg.gpio_num;
        pin_inited = 1;
    }
    qosa_gpio_get_level(gpio_num, &lvl);
    /* 低有效: 5V_IN_LEVEL 为低 = 5V 输入 = 充电中 */
    return (lvl == QOSA_GPIO_LEVEL_LOW) ? 1 : 0;
}

uint8_t g_cx_charging_state = 0;   /* 充放电状态: 0=未充电 1=充电中 (仅新硬件 chip_id==0 更新) */

/* 新硬件电量计算: 按 5V_IN 检测充放电并切换曲线
 * vol_mv       : 滤波后的电池电压 (mV)
 * bat_present  : 电池在位标志 (原始电压 >= BAT_PRESENT_MIN_MV) */
#if 0   /* ===== 原新硬件 ADC0+充放电双 LUT 模型已停用, 改用 CW2015 电量计 ===== */
static uint32_t cx_bat_soc_new_hw(uint32_t vol_mv, int bat_present)
{
    static uint8_t last_charging = 0xFF;   /* 上次充放电状态, 0xFF=未判定 */
    static uint32_t nocharge_bat = 0;      /* 插入时刻的放电 SOC (充电起点) */
    static uint32_t nocharge_time = 0;     /* 插入时刻 (epoch 秒) */
    static uint32_t charge_peak = 0;       /* 充电期间 SOC 峰值, 拔出后防跳变 */
    static int last_present = 1;           /* 上次电池在位状态 */
    int charging = cx_5v_in_charging();
    uint32_t bvol;

    /* 电池不在位 (拔掉): 直接 0%。同步 last_charging, 防止重新插入时
       5V_IN 没有跳变而漏掉充电起点重算; 充放电状态仍跟随 5V_IN, 不改上报语义 */
    if (!bat_present) {
        last_present = 0;
        last_charging = (uint8_t)charging;
        return 0;
    }

    /* 充电状态变化 或 电池重新插入: 以当前电压重设充电起点 */
    if (charging != last_charging || !last_present) {
        uint8_t was_charging = last_charging;   /* 切换前的状态 */
        last_charging = (uint8_t)charging;
        if (charging) {
            if (was_charging == 0xFF || !last_present) {
                /* 开机首次判定 或 电池重新插入: 用放电 LUT 估算起点
                   (开机时 module_data.mvol 还是 0, 不能用) */
                nocharge_bat = bat_voltage_to_soc(g_bat_discharge_lut,
                                                  BAT_DISCHARGE_LUT_SIZE, vol_mv);
            } else {
                /* 运行中切换 (放电→充电): 保持切换前的 SOC, 保证电量连续
                   不能用放电 LUT 查插入后的升高电压, 否则会虚高跳变 */
                nocharge_bat = module_data.mvol;
            }
            nocharge_time = (uint32_t)time(NULL);
        }
        g_cx_charging_state = (uint8_t)charging;
    }
    last_present = 1;

    if (charging) {
        /* 充电: 时间曲线为主, 充电 LUT 封顶, floor 保护 (同 module_data.c) */
        uint32_t elapsed_s = (uint32_t)time(NULL) - nocharge_time;
        uint32_t soc_inc = 0;
        uint32_t curve_soc, lut_soc, floor_soc;
        uint32_t i;

        if (elapsed_s >= g_charge_curve[CHARGE_CURVE_SIZE - 1].time_s) {
            soc_inc = 100;
        } else {
            for (i = 0; i < CHARGE_CURVE_SIZE - 1; i++) {
                if (elapsed_s < g_charge_curve[i + 1].time_s) {
                    uint16_t t0 = g_charge_curve[i].time_s;
                    uint16_t t1 = g_charge_curve[i + 1].time_s;
                    uint8_t s0 = g_charge_curve[i].soc_inc;
                    uint8_t s1 = g_charge_curve[i + 1].soc_inc;
                    soc_inc = s0 + (uint32_t)(s1 - s0) * (elapsed_s - t0) / (t1 - t0);
                    break;
                }
            }
        }
        curve_soc = nocharge_bat + soc_inc;
        lut_soc = bat_voltage_to_soc(g_bat_charge_lut, BAT_CHARGE_LUT_SIZE, vol_mv);
        floor_soc = nocharge_bat + (soc_inc + 1) / 2;    /* 向上取整 */
        bvol = lut_soc < curve_soc ? lut_soc : curve_soc;
        if (bvol < floor_soc) {
            bvol = floor_soc;
        }
        if (bvol > 100) {
            bvol = 100;
        }
        if (bvol < module_data.mvol) {   /* 充电中 SOC 只升不降 */
            bvol = module_data.mvol;
        }
        charge_peak = bvol;
    } else {
        /* 放电: 放电 LUT; 拔出后先用充电峰值封顶, 防充电虚高电压导致跳变 */
        bvol = bat_voltage_to_soc(g_bat_discharge_lut, BAT_DISCHARGE_LUT_SIZE, vol_mv);
        if (charge_peak && bvol > charge_peak) {
            bvol = charge_peak;
        }
    }
    return bvol;
}
#endif  /* ===== cx_bat_soc_new_hw 停用结束 ===== */

qosa_int32_t GetModuleData(void)
{
    qosa_nw_scell_info_t scell_info = {0};
    int battery_vol,bvol;
    qosa_adc_errcode_e ret;
    static uint8_t is_first_run = 1;  // 新增：首次填充标志
    //==================== 新增：ADC电压滑动平均滤波静态缓存 ====================
    static int adc_buf[ADC_FILTER_WIN_NUM] = {0};
    static uint8_t adc_idx = 0;
    int adc_filter_val = 0;
    uint32_t adc_sum = 0;
    //==========================================================================

    // 获取服务小区信息（包含信号强度）
    if(qosa_nw_get_scell_info(0, &scell_info) == QOSA_NW_ERR_OK)
    {
        // 根据不同的RAT类型获取信号强度
        switch(scell_info.act)
        {
            case QOSA_NW_ACT_EUTRAN:
            case QOSA_NW_ACT_EUTRAN_NB_S1_MODE:
            case QOSA_NW_ACT_EUTRA_CONNECTED_TO_A_5GCN:
                // LTE使用rssi，需要转换为0-31的csq值
                // rssi单位是dBm*100，范围通常是-11300到-4800
                if(scell_info.lte.rssi != QOSA_NW_PI_INT16)
                {
                    // 将dBm转换为0-31的csq值：-113dBm=0, -48dBm=31
                    qosa_int16_t rssi_dbm = scell_info.lte.rssi / 100;
                    if(rssi_dbm <= -113)
                        module_data.csq = 0;
                    else if(rssi_dbm >= -48)
                        module_data.csq = 31;
                    else
                        module_data.csq = (qosa_uint8_t)((rssi_dbm + 113) * 31 / 65);
                }
                else
                {
                    module_data.csq = 99; // 无效值
                }
                break;
            case QOSA_NW_ACT_UTRAN:
            case QOSA_NW_ACT_UTRAN_HSDPA:
            case QOSA_NW_ACT_UTRAN_HSUPA:
            case QOSA_NW_ACT_UTRAN_HSPA:
                // WCDMA使用rssi_report，范围0-31或99
                if(scell_info.wcdma.rssi_report != 99)
                {
                    module_data.csq = (qosa_uint8_t)scell_info.wcdma.rssi_report;
                }
                else
                {
                    module_data.csq = 99; // 无效值
                }
                break;
            case QOSA_NW_ACT_GSM:
            case QOSA_NW_ACT_GSM_EGPRS:
            case QOSA_NW_ACT_GSM_COMPACT:
                // GSM使用signal_level，范围-113到-48 dBm
                if(scell_info.gsm.signal_level != QOSA_NW_PI_INT16)
                {
                    qosa_int16_t signal_dbm = scell_info.gsm.signal_level;
                    if(signal_dbm <= -113)
                        module_data.csq = 0;
                    else if(signal_dbm >= -48)
                        module_data.csq = 31;
                    else
                        module_data.csq = (qosa_uint8_t)((signal_dbm + 113) * 31 / 65);
                }
                else
                {
                    module_data.csq = 99; // 无效值
                }
                break;
            default:
                module_data.csq = 99; // 未知RAT类型
                break;
        }
    }
    else
    {
        module_data.csq = 99; // 获取失败
    }

    /* 负载电压: VBAT 引脚电压, 供 /update 的 v 字段上报;
       老硬件 (chip_id==1) 电池接在 VBAT 内部通道, 电量也取自此值 */
    int vbat = 0;
    if(qosa_get_vbat_volt(&vbat) == QOSA_ADC_SUCCESS)
        module_data.rawvol = (qosa_uint32_t)vbat;
    else
        vbat = 0;

    /* 新硬件 (chip_id==0): 电量/电压直接读 CW2015 电量计 (软件 I2C pin28/29),
       原 ADC0 分压 + 充放电双 LUT 模型停用, 不参与编译 */
    if(systemset.chip_id == 0)
    {
        cx_cw2015_battery_t cw_bat;
        static uint8_t cw_fail_cnt = 0;

        /* 充放电状态: 仍读 5V_IN_LEVEL(pin81), 低=充电, 供 /update 的 v 字段上报 */
        g_cx_charging_state = (uint8_t)cx_5v_in_charging();

        if(cx_cw2015_get_battery_status(&cw_bat) == CX_CW2015_OK)
        {
            cw_fail_cnt = 0;
            module_data.mvol = (qosa_uint32_t)cw_bat.soc_percent;   /* 0-100 % */
            module_data.bvol = (qosa_uint32_t)cw_bat.voltage_mv;    /* mV */
        }
        else if(++cw_fail_cnt >= 3)
        {
            /* CW2015 由电池供电, 连续读失败视为电池已拔掉 */
            cw_fail_cnt = 3;
            module_data.mvol = 0;
        }
    }
    else
    {
    // 获取电池状态（电量百分比、电压）: 外部 ADC0 通道读取
    ret = qosa_adc_get_volt(QOSA_ADC0_CHANNEL, &battery_vol);

    /* ADC0 外部分压还原: R_bottom=51k(到地), R_top=100k(串电池), 总151k
       Vbat = Vadc * 151/51 ≈ Vadc * 2.961 */
    if(ret == QOSA_ADC_SUCCESS)
    {
        battery_vol = (int)((long long)battery_vol * ADC0_DIVIDER_NUM / ADC0_DIVIDER_DEN);
    }
    //cx_uart_log("battery_vol=%d\n",  battery_vol);

    /* 电池在位判定: 用分压还原后的原始电压 (未经滤波), 滤波值在拔插瞬间有滞后 */
    int bat_present = (ret == QOSA_ADC_SUCCESS && battery_vol >= BAT_PRESENT_MIN_MV) ? 1 : 0;
    static int last_bat_present = 1;


    //==================== 新增：ADC滑动平均滤波逻辑 ====================
    if(ret == QOSA_ADC_SUCCESS)
    {
        // ---------- 首次运行：用当前值填满窗口，防止开机电压为0 ----------
        if (is_first_run) {
            for (uint8_t i = 0; i < ADC_FILTER_WIN_NUM; i++) {
                adc_buf[i] = battery_vol;
            }
            adc_idx = 0;
            is_first_run = 0;
        }
        // ---------- 电池重新插入：立即用当前电压填满窗口 ----------
        // 拔电池期间窗口已被 0 污染, 若不重置, 重新插入瞬间滤波电压仍接近 0,
        // 会把充电起点 nocharge_bat 误算成 0%, 电量只能按时间曲线 1%、2% 慢慢爬
        if (bat_present && !last_bat_present) {
            for (uint8_t i = 0; i < ADC_FILTER_WIN_NUM; i++) {
                adc_buf[i] = battery_vol;
            }
            adc_idx = 0;
        }
        last_bat_present = bat_present;
        // 存入缓存
        adc_buf[adc_idx] = battery_vol;
        adc_idx++;
        if(adc_idx >= ADC_FILTER_WIN_NUM)
            adc_idx = 0;
        // 求和取平均
        adc_sum=0;
        for(uint8_t i = 0; i < ADC_FILTER_WIN_NUM; i++)
        {
            adc_sum += adc_buf[i];
        }
        adc_filter_val = adc_sum / ADC_FILTER_WIN_NUM;
        // 滤波后电压覆盖原始battery_vol，后续全部使用平滑后的值
        battery_vol = adc_filter_val;
    }
    //==================================================================

    {
        if(systemset.chip_id == 1)
        {/* 老硬件: 电池电压在 VBAT 内部通道 (ADC0 未接电池), 不区分充放电,
            直接按 VBAT 电压查放电曲线判断电量 */
            bvol = (int)bat_voltage_to_soc(g_bat_discharge_lut, BAT_DISCHARGE_LUT_SIZE, (uint32_t)vbat);
        }else if(systemset.chip_id == 4350)
        {// 3.55---4.35

            battery_vol = battery_vol < 3550 ? 3550 : battery_vol;
            if(battery_vol < 3550)
            {
                battery_vol = 3550;
            }

            bvol =  ((battery_vol - 3550)  * 100)/ 800;
            bvol = bvol > 100 ? 100 : (bvol < 0 ? 0 : bvol);
        }else
        {// 3.3---4.12
            int low = 3300,mid20 = 3500;
            if(battery_vol > mid20)
            {// 4120
                bvol =  ((battery_vol - mid20)  * 80)/ 612;
                bvol = bvol + 20;
                bvol = bvol > 100 ? 100 : bvol;
            }else
            {
                battery_vol = battery_vol < low ? low : battery_vol;
                bvol =  ((battery_vol - low)  * 20)/ 200;
                bvol = bvol > 20 ? 20 : bvol;
            }
        }
    }
    if(systemset.chip_id == 1)
    {/* 老硬件: SOC 来自 VBAT, 不依赖 ADC0 读数成败 */
        module_data.mvol = bvol;
    }
    else if(ret == QOSA_ADC_SUCCESS)
    {
        module_data.mvol = bvol;  // 0-100 百分比
    }

    /* /update 上报的电池电压保持 ADC0 原始值 (老硬件/其他型号) */
    if(ret == QOSA_ADC_SUCCESS)
    {
        module_data.bvol = battery_vol;     // 单位：mV
    }
    else
    {
        cx_uart_log("qosa_adc_get_volt(ADC0)=%d\n",  ret);
    }
    }   /* end else: ADC0 电量方案 (老硬件 chip_id==1 / 4350 / 其他) */

    /* 电量模拟测试: 覆盖 ADC 计算值, 让 TTS 播报与 LED 分档按指定电量走 */
    if(bat_test_mvol >= 0)
    {
        module_data.mvol = (qosa_uint32_t)bat_test_mvol;
    }

    return 0;
}
