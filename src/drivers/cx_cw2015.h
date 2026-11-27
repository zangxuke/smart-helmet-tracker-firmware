#ifndef CX_CW2015_H
#define CX_CW2015_H

#include "ql_type.h"

/*===========================================================================
 * CW2015 电量计驱动 (软件 I2C 实现)
 * 
 * 硬件接线:
 *   - CW2015 SCL → 主控 AUX_RXD (物理引脚 28, GPIO10)
 *   - CW2015 SDA → 主控 AUX_TXD (物理引脚 29, GPIO11)
 *   - 外部 10K 上拉电阻到 VIO
 * 
 * 注意: 引脚 28/29 无硬件 I2C 功能, 使用软件 I2C (bit-banging)
 *===========================================================================*/

/* 软件 I2C 引脚配置 (物理引脚号) */
#define CX_CW2015_SCL_PIN               28   /* AUX_RXD → CW2015 SCL */
#define CX_CW2015_SDA_PIN               29   /* AUX_TXD → CW2015 SDA */

/* CW2015 I2C 地址 (7-bit, 左移 1 位) — 实测总线扫描确认 7bit=0x62 */
#define CX_CW2015_I2C_ADDR              (0x62 << 1)   /* 0xC4 */

/* CW2015 寄存器定义 */
#define CX_CW2015_REG_VERSION           0x00   /* R   IC 版本号, 高字节固定 0x73 */
#define CX_CW2015_REG_VCELL             0x02   /* R   14bit 电池电压, LSB=305uV */
#define CX_CW2015_REG_SOC               0x04   /* R   剩余电量, 高字节=整数%, 低字节=小数 */
#define CX_CW2015_REG_RRT_ALERT         0x06   /* R/W 剩余运行时间 + 低电量告警标志 */
#define CX_CW2015_REG_CONFIG            0x08   /* R/W [7:3]ATHD 告警阈值%, bit1 UFG 建模信息已更新 */
#define CX_CW2015_REG_MODE              0x0A   /* R/W 芯片状态命令 */
#define CX_CW2015_REG_BATINFO           0x10   /* W   电池建模信息起始地址 (0x10~0x4F, 共 64 字节) */

#define CX_CW2015_BATINFO_SIZE          64

/* CW2015 常量
   MODE(0x0A) 位域 (数据手册):
     [7:6] SLEEP: 上电默认 11=休眠(测量引擎停, SOC 恒 0), 写 00 唤醒
     [5:4] QSTRT: 写 11 触发快速启动 (自清), 按上电流程重算 SOC
     [3:0] POR  : 写 1111 复位重启 (烧写 profile 后需复位让其加载) */
#define CX_CW2015_VERSION_ID            0x73
#define CX_CW2015_MODE_NORMAL           0x00   /* SLEEP=00, 唤醒/正常 */
#define CX_CW2015_MODE_SLEEP            0xC0   /* SLEEP=11, 休眠 */
#define CX_CW2015_MODE_QUICKSTART       0x30   /* QSTRT=11, 快速启动 */
#define CX_CW2015_MODE_RESTART          0x0F   /* POR=1111, 复位重启 */

#define CX_CW2015_ALERT_THRESHOLD       3      /* 低电量告警阈值 % */
#define CX_CW2015_CONFIG_UFG            (1 << 1) /* CONFIG.bit1: 电池建模信息已烧写 */
#define CX_CW2015_CONFIG_ATHD           ((CX_CW2015_ALERT_THRESHOLD & 0x1F) << 3)

#define CX_CW2015_VCELL_UV_PER_LSB      305    /* 电压 LSB 单位: 305uV */

/* 电池数据合理范围 */
#define CX_CW2015_VALID_VOLTAGE_MIN_MV  2000
#define CX_CW2015_VALID_VOLTAGE_MAX_MV  5000

/* 错误码 */
#define CX_CW2015_OK                    0
#define CX_CW2015_ERR_I2C               (-1)
#define CX_CW2015_ERR_VERSION           (-2)
#define CX_CW2015_ERR_PARAM             (-3)
#define CX_CW2015_ERR_DATA              (-4)

/* 电池状态结构 */
typedef struct {
    u16 voltage_mv;      /* 电池电压 (mV) */
    u8  soc_percent;     /* 剩余电量 (%) */
} cx_cw2015_battery_t;

/*===========================================================================
 * 接口函数
 *===========================================================================*/

/**
 * @brief 初始化 CW2015 电量计
 *        - 初始化软件 I2C 引脚
 *        - 校验芯片版本号 (高字节必须为 0x73)
 *        - 配置告警阈值和休眠模式
 *        - 进入正常工作模式
 *
 * @return CX_CW2015_OK / CX_CW2015_ERR_I2C / CX_CW2015_ERR_VERSION
 */
int cx_cw2015_init(void);

/**
 * @brief 获取电池状态 (电压 + 电量)
 *
 * @param battery 输出电池状态, 不能为 NULL
 * @return CX_CW2015_OK / CX_CW2015_ERR_PARAM / CX_CW2015_ERR_I2C / CX_CW2015_ERR_DATA
 */
int cx_cw2015_get_battery_status(cx_cw2015_battery_t *battery);

#endif /* CX_CW2015_H */
