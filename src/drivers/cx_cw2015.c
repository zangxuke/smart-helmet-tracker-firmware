/*********************************************************************
 * cx_cw2015.c — CW2015 电量计驱动 (软件 I2C)
 *
 * 新硬件 (chip_id==0) 电池电量测量方案:
 *   CW2015BDR 电量计通过软件 I2C 读取 SOC / 电池电压。
 *   SCL = 物理引脚 28 (AUX_RXD, GPIO10)
 *   SDA = 物理引脚 29 (AUX_TXD, GPIO11)
 *   外部 10K 上拉到 VIO (见硬件图 U6), 故采用"只拉低、释放即高"的开漏时序。
 *
 * 注意: 引脚 28/29 在本 SDK 引脚表中无硬件 I2C 复用功能
 *       (硬件 I2C0 仅引脚 57/58), 因此必须 GPIO bit-banging。
 *********************************************************************/
#include "ql_type.h"
#include "qosa_gpio.h"
#include "qosa_pinctrl.h"
#include "qosa_sys.h"
#include "cx_uart.h"
#include "cx_cw2015.h"

#ifndef DEBUG_ENABLE
    #define DEBUG_ENABLE 1
#endif
#if DEBUG_ENABLE > 0
#define CX_CW_DEBUG(fmt, ...) mprintf("[CW2015][%s, %d] " fmt "\r\n", __FUNCTION__, __LINE__, ##__VA_ARGS__)
#else
#define CX_CW_DEBUG(fmt, ...)
#endif

/* I2C 读写重试次数: 电量计上电/唤醒初期可能 NACK */
#define CX_CW2015_I2C_RETRY_TIMES  3

/* ------------------------------------------------------------------------------------------------
 *                                       软件 I2C 底层
 * 两根线均配置为: 输出低 = 拉低; 输入 = 释放(外部上拉拉高), 模拟开漏, 永不主动驱动高
 * ------------------------------------------------------------------------------------------------
 */
static qosa_gpio_num_e g_cw_scl_gpio = QOSA_GPIO_10;
static qosa_gpio_num_e g_cw_sda_gpio = QOSA_GPIO_11;
static uint8_t g_cw_swi2c_inited = 0;

/* 运行时 I2C 地址 (8bit 写格式), init 时总线扫描可能修正 */
static uint8_t g_cw_i2c_addr = CX_CW2015_I2C_ADDR;

/* 位周期延时: Cortex-M3 busy-wait, 满足标准模式(>=4.7us)且远慢于 400K 上限, 时序宁慢勿快 */
static void cx_swi2c_delay(void)
{
    volatile uint32_t i;
    for (i = 0; i < 500; i++) {}  /* 增大延时, 确保时序足够慢 */
}

static void cx_swi2c_scl_low(void)
{
    qosa_gpio_init(g_cw_scl_gpio, QOSA_GPIO_DIRECTION_OUTPUT, QOSA_GPIO_PULL_NONE, QOSA_GPIO_LEVEL_LOW);
}

static void cx_swi2c_scl_release(void)
{
    qosa_gpio_init(g_cw_scl_gpio, QOSA_GPIO_DIRECTION_INPUT, QOSA_GPIO_PULL_NONE, QOSA_GPIO_LEVEL_LOW);
}

static void cx_swi2c_sda_low(void)
{
    qosa_gpio_init(g_cw_sda_gpio, QOSA_GPIO_DIRECTION_OUTPUT, QOSA_GPIO_PULL_NONE, QOSA_GPIO_LEVEL_LOW);
}

static void cx_swi2c_sda_release(void)
{
    qosa_gpio_init(g_cw_sda_gpio, QOSA_GPIO_DIRECTION_INPUT, QOSA_GPIO_PULL_NONE, QOSA_GPIO_LEVEL_LOW);
}

static int cx_swi2c_sda_read(void)
{
    qosa_gpio_level_e lvl = QOSA_GPIO_LEVEL_HIGH;
    qosa_gpio_get_level(g_cw_sda_gpio, &lvl);
    return (lvl == QOSA_GPIO_LEVEL_HIGH) ? 1 : 0;
}

/* SCL 电平读取: 仅总线扫描诊断(probe)使用, probe 停用后一并注释, 避免 unused-function */
#if 0
static int cx_swi2c_scl_read(void)
{
    qosa_gpio_level_e lvl = QOSA_GPIO_LEVEL_HIGH;
    qosa_gpio_get_level(g_cw_scl_gpio, &lvl);
    return (lvl == QOSA_GPIO_LEVEL_HIGH) ? 1 : 0;
}
#endif

static void cx_swi2c_start(void)
{
    cx_swi2c_sda_release();
    cx_swi2c_scl_release();
    cx_swi2c_delay();
    cx_swi2c_sda_low();          /* SCL 高期间 SDA 下降 = START */
    cx_swi2c_delay();
    cx_swi2c_scl_low();
    cx_swi2c_delay();
}

static void cx_swi2c_stop(void)
{
    cx_swi2c_scl_low();
    cx_swi2c_sda_low();          /* SCL 低期间先摆好 SDA=低 */
    cx_swi2c_delay();
    cx_swi2c_scl_release();      /* SCL 高期间 SDA 上升 = STOP */
    cx_swi2c_delay();
    cx_swi2c_sda_release();
    cx_swi2c_delay();
}

/* 写 1 字节 (MSB first), 返回 0=收到 ACK, 1=NACK */
static int cx_swi2c_write_byte(uint8_t data)
{
    int i;
    int nack;

    for (i = 7; i >= 0; i--) {
        if (data & (1 << i)) {
            cx_swi2c_sda_release();
        } else {
            cx_swi2c_sda_low();
        }
        cx_swi2c_delay();
        cx_swi2c_scl_release();
        cx_swi2c_delay();
        cx_swi2c_scl_low();
        cx_swi2c_delay();
    }

    /* ACK 时钟: 释放 SDA, 第 9 个时钟采样 (ACK=低) */
    cx_swi2c_sda_release();
    cx_swi2c_delay();
    cx_swi2c_scl_release();
    cx_swi2c_delay();
    nack = cx_swi2c_sda_read();
    cx_swi2c_scl_low();
    cx_swi2c_delay();
    return nack;
}

/* 读 1 字节 (MSB first), ack=1 发 ACK, ack=0 发 NACK */
static uint8_t cx_swi2c_read_byte(int ack)
{
    int i;
    uint8_t data = 0;

    cx_swi2c_sda_release();      /* SDA 释放, 从机驱动 */
    for (i = 7; i >= 0; i--) {
        cx_swi2c_delay();
        cx_swi2c_scl_release();
        cx_swi2c_delay();
        if (cx_swi2c_sda_read()) {
            data |= (1 << i);
        }
        cx_swi2c_scl_low();
        cx_swi2c_delay();
    }

    /* 主机 ACK/NACK */
    if (ack) {
        cx_swi2c_sda_low();
    } else {
        cx_swi2c_sda_release();
    }
    cx_swi2c_delay();
    cx_swi2c_scl_release();
    cx_swi2c_delay();
    cx_swi2c_scl_low();
    cx_swi2c_delay();
    cx_swi2c_sda_release();
    return data;
}

/* 总线恢复: 从机可能被中途打断卡在发送态, 连发 9 个 SCL 让其释放 SDA */
static void cx_swi2c_bus_recovery(void)
{
    int i;
    cx_swi2c_sda_release();
    for (i = 0; i < 9; i++) {
        cx_swi2c_scl_release();
        cx_swi2c_delay();
        cx_swi2c_scl_low();
        cx_swi2c_delay();
    }
    cx_swi2c_stop();
}

/* 寄存器突发读: CW2015 不支持 repeated start, 用两段独立事务
   事务1: START addr+W reg STOP ; 事务2: START addr+R 读 len 字节 STOP */
static int cx_swi2c_read_reg(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;

    cx_swi2c_start();
    if (cx_swi2c_write_byte((uint8_t)(g_cw_i2c_addr | 0x00))) {
        cx_swi2c_stop();
        return CX_CW2015_ERR_I2C;
    }
    if (cx_swi2c_write_byte(reg)) {
        cx_swi2c_stop();
        return CX_CW2015_ERR_I2C;
    }
    cx_swi2c_stop();          /* 结束写事务 */
    cx_swi2c_delay();
    cx_swi2c_start();         /* 重新发起读事务 */
    if (cx_swi2c_write_byte((uint8_t)(g_cw_i2c_addr | 0x01))) {
        cx_swi2c_stop();
        return CX_CW2015_ERR_I2C;
    }
    for (i = 0; i < len; i++) {
        buf[i] = cx_swi2c_read_byte(i < (len - 1) ? 1 : 0);
    }
    cx_swi2c_stop();
    return CX_CW2015_OK;
}

/* 寄存器写 1 字节 */
static int cx_swi2c_write_reg(uint8_t reg, uint8_t value)
{
    cx_swi2c_start();
    if (cx_swi2c_write_byte((uint8_t)(g_cw_i2c_addr | 0x00))) {
        cx_swi2c_stop();
        return CX_CW2015_ERR_I2C;
    }
    if (cx_swi2c_write_byte(reg)) {
        cx_swi2c_stop();
        return CX_CW2015_ERR_I2C;
    }
    if (cx_swi2c_write_byte(value)) {
        cx_swi2c_stop();
        return CX_CW2015_ERR_I2C;
    }
    cx_swi2c_stop();
    return CX_CW2015_OK;
}

/* 引脚初始化: 物理引脚 28/29 → GPIO10/11, 默认释放 (输入, 外部上拉) */
static void cx_swi2c_pin_init(void)
{
    qosa_pin_cfg_t pin_cfg = {0};

    if (g_cw_swi2c_inited) {
        return;
    }

    /* 显式设置引脚功能为 GPIO (func=0), 避免被 SDK 默认配置为 UART2 */
    qosa_pin_set_func(CX_CW2015_SCL_PIN, 0);  /* func 0 = GPIO */
    qosa_pin_set_func(CX_CW2015_SDA_PIN, 0);  /* func 0 = GPIO */

    qosa_get_pin_default_cfg(CX_CW2015_SCL_PIN, &pin_cfg);
    g_cw_scl_gpio = pin_cfg.gpio_num;
    CX_CW_DEBUG("SCL: pin %d -> GPIO %d", CX_CW2015_SCL_PIN, g_cw_scl_gpio);
    cx_swi2c_scl_release();

    qosa_get_pin_default_cfg(CX_CW2015_SDA_PIN, &pin_cfg);
    g_cw_sda_gpio = pin_cfg.gpio_num;
    CX_CW_DEBUG("SDA: pin %d -> GPIO %d", CX_CW2015_SDA_PIN, g_cw_sda_gpio);
    cx_swi2c_sda_release();

    g_cw_swi2c_inited = 1;
}

/* 读 16bit 寄存器 (大端: buf[0]=高字节) + 重试 */
static int cx_cw2015_reg_read16(uint8_t reg, uint16_t *value)
{
    uint8_t buf[2] = {0};
    uint8_t i;
    int ret = CX_CW2015_ERR_I2C;

    for (i = 0; i < CX_CW2015_I2C_RETRY_TIMES; i++) {
        ret = cx_swi2c_read_reg(reg, buf, 2);
        if (ret == CX_CW2015_OK) {
            *value = (uint16_t)((buf[0] << 8) | buf[1]);
            return CX_CW2015_OK;
        }
        qosa_task_sleep_ms(5);
    }
    CX_CW_DEBUG("reg 0x%02x read failed ret=%d", reg, ret);
    return ret;
}

/* 读 8bit 寄存器 + 重试 */
static int cx_cw2015_reg_read8(uint8_t reg, uint8_t *value)
{
    uint8_t i;
    int ret = CX_CW2015_ERR_I2C;

    for (i = 0; i < CX_CW2015_I2C_RETRY_TIMES; i++) {
        ret = cx_swi2c_read_reg(reg, value, 1);
        if (ret == CX_CW2015_OK) {
            return CX_CW2015_OK;
        }
        qosa_task_sleep_ms(5);
    }
    CX_CW_DEBUG("reg 0x%02x read8 failed ret=%d", reg, ret);
    return ret;
}

/* 写 8bit 寄存器 + 重试 */
static int cx_cw2015_reg_write8(uint8_t reg, uint8_t value)
{
    uint8_t i;
    int ret = CX_CW2015_ERR_I2C;

    for (i = 0; i < CX_CW2015_I2C_RETRY_TIMES; i++) {
        ret = cx_swi2c_write_reg(reg, value);
        if (ret == CX_CW2015_OK) {
            return CX_CW2015_OK;
        }
        qosa_task_sleep_ms(5);
    }
    CX_CW_DEBUG("reg 0x%02x write failed ret=%d", reg, ret);
    return ret;
}

/* ------------------------------------------------------------------------------------------------
 *                                       对外接口
 * ------------------------------------------------------------------------------------------------
 */

/* 总线扫描: 遍历所有合法 7bit 地址 (0x08~0x77), 逐个 START+addr+W 看谁 ACK。
   同时验证 ACK 检测通路本身是否正常 (空闲电平应被外部上拉拉高)
   —— 诊断函数, 调试期结束后停用 (地址已固化于头文件) */
#if 0
static void cx_swi2c_probe(void)
{
    uint8_t a7;
    uint8_t found_addr = 0;
    uint8_t hit_count = 0;

    /* 空闲电平诊断: 释放两线后应读到高 (外部 10K 上拉到 VDD_EXT) */
    cx_swi2c_scl_release();
    cx_swi2c_sda_release();
    cx_swi2c_delay();
    CX_CW_DEBUG("idle: SDA=%d SCL=%d (expect 1; if 0 -> pullup/wiring issue)",
                cx_swi2c_sda_read(), cx_swi2c_scl_read());

    /* 全地址扫描: 8bit 写格式 = (7bit << 1), 范围 0x10 ~ 0xEE */
    for (a7 = 0x08; a7 <= 0x77; a7++) {
        uint8_t aw = (uint8_t)(a7 << 1);
        cx_swi2c_start();
        int nack = cx_swi2c_write_byte(aw);
        cx_swi2c_stop();
        if (!nack) {
            CX_CW_DEBUG("scan HIT: 7bit=0x%02x (8bit W=0x%02x)", a7, aw);
            if (found_addr == 0) {
                found_addr = aw;
            }
            hit_count++;
        }
    }

    if (found_addr != 0) {
        g_cw_i2c_addr = found_addr;
        CX_CW_DEBUG("scan: %d device(s), use addr 0x%02x", hit_count, g_cw_i2c_addr);
    } else {
        CX_CW_DEBUG("scan: NO device ACK. idle high but no slave -> likely HW: "
                    "level mismatch (VDD_EXT vs chip VDD) / chip unpowered / CTG shorted");
    }
}
#endif  /* cx_swi2c_probe 诊断函数停用 */

/* 电池建模信息 (profile, 0x10~0x4F 共 64 字节):
   CW2015 的 SOC 算法完全依赖该 profile, 缺失时 SOC 恒为 0。
   注意: 下面是通用占位数据, 仅保证算法能出数; 正式量产必须向
   CellWise/模组厂索取与实际电池型号匹配的建模数据替换! */
static const uint8_t cx_cw2015_batinfo[CX_CW2015_BATINFO_SIZE] = {
    0x15, 0x7E, 0x7C, 0x5C, 0x64, 0x6A, 0x65, 0x5C,
    0x55, 0x53, 0x56, 0x61, 0x6F, 0x66, 0x50, 0x48,
    0x43, 0x42, 0x40, 0x43, 0x4B, 0x5F, 0x75, 0x7D,
    0x52, 0x44, 0x07, 0xAE, 0x11, 0x22, 0x40, 0x56,
    0x6C, 0x7C, 0x85, 0x86, 0x3D, 0x19, 0x8D, 0x1B,
    0x06, 0x34, 0x46, 0x79, 0x8D, 0x90, 0x90, 0x46,
    0x67, 0x80, 0x97, 0xAF, 0x80, 0x9F, 0xAE, 0xCB,
    0x2F, 0x00, 0x64, 0xA5, 0xB5, 0x11, 0xD0, 0x11
};

int cx_cw2015_init(void)
{
    int ret;
    uint8_t cfg = 0;
    uint8_t i;

    CX_CW_DEBUG("CW2015 init start, addr=0x%02x", CX_CW2015_I2C_ADDR);
    cx_swi2c_pin_init();
    qosa_task_sleep_ms(50);  /* 等待引脚稳定 */
    cx_swi2c_bus_recovery();
    /* 诊断代码(总线扫描/寄存器 dump), 调试期结束后注释; 地址已固化 0x62 于头文件
    cx_swi2c_probe();
    {
        uint16_t dump = 0;
        uint8_t r;
        for (r = 0x00; r <= 0x0A; r += 2) {
            if (cx_cw2015_reg_read16(r, &dump) == CX_CW2015_OK) {
                CX_CW_DEBUG("DUMP reg 0x%02x = 0x%04x", r, dump);
            } else {
                CX_CW_DEBUG("DUMP reg 0x%02x read ERR", r);
            }
        }
    }
    */

    /* 1. 唤醒: MODE[7:6]=00 (上电默认 11=休眠, 测量引擎停转, SOC 恒 0) */
    ret = cx_cw2015_reg_write8(CX_CW2015_REG_MODE, CX_CW2015_MODE_NORMAL);
    if (ret != CX_CW2015_OK) {
        return ret;
    }
    qosa_task_sleep_ms(100);

    /* 2. 检查电池建模信息: CONFIG.bit1(UFG)=0 表示 profile 从未烧写,
       此时电量算法无数据可依, SOC 恒 0 → 烧写 profile 并复位加载 */
    ret = cx_cw2015_reg_read8(CX_CW2015_REG_CONFIG, &cfg);
    if (ret != CX_CW2015_OK) {
        return ret;
    }
    CX_CW_DEBUG("CONFIG=0x%02x (UFG=%d)", cfg, (cfg & CX_CW2015_CONFIG_UFG) ? 1 : 0);

    if (!(cfg & CX_CW2015_CONFIG_UFG)) {
        CX_CW_DEBUG("batinfo missing, programming default profile...");
        for (i = 0; i < CX_CW2015_BATINFO_SIZE; i++) {
            ret = cx_cw2015_reg_write8((uint8_t)(CX_CW2015_REG_BATINFO + i), cx_cw2015_batinfo[i]);
            if (ret != CX_CW2015_OK) {
                return ret;
            }
        }
        /* 回读校验 */
        for (i = 0; i < CX_CW2015_BATINFO_SIZE; i++) {
            uint8_t v = 0;
            if (cx_cw2015_reg_read8((uint8_t)(CX_CW2015_REG_BATINFO + i), &v) != CX_CW2015_OK ||
                v != cx_cw2015_batinfo[i]) {
                CX_CW_DEBUG("batinfo verify fail at %d (0x%02x != 0x%02x)",
                            i, v, cx_cw2015_batinfo[i]);
                return CX_CW2015_ERR_DATA;
            }
        }
        /* 置 UFG + ATHD=3%, 保留 CONFIG 低 3 位 */
        cfg = (uint8_t)((cfg & 0x07) | CX_CW2015_CONFIG_UFG | CX_CW2015_CONFIG_ATHD);
        ret = cx_cw2015_reg_write8(CX_CW2015_REG_CONFIG, cfg);
        if (ret != CX_CW2015_OK) {
            return ret;
        }
        /* 复位重启, 让芯片加载新 profile */
        cx_cw2015_reg_write8(CX_CW2015_REG_MODE, CX_CW2015_MODE_RESTART);
        qosa_task_sleep_ms(10);
        cx_cw2015_reg_write8(CX_CW2015_REG_MODE, CX_CW2015_MODE_NORMAL);
        qosa_task_sleep_ms(500);
    } else {
        /* 已有 profile: 仅刷新 ATHD 阈值, 保留 UFG 等低位 */
        cfg = (uint8_t)((cfg & 0x07) | CX_CW2015_CONFIG_ATHD);
        cx_cw2015_reg_write8(CX_CW2015_REG_CONFIG, cfg);
    }

    /* 3. 不做 quick start: CW2015 常供电时芯片一直在 normal 模式自行更新 SOC,
       主控重启后再 QSTRT 会用重启瞬间(轻负载、电压回弹)的端电压重算 SOC,
       导致电量跳高、前后不连续。芯片冷上电场景已由上面 UFG=0 分支的
       RESTART 完成完整初始化, 无需 QSTRT */

    /* 诊断代码(版本打印/唤醒后轮询出数), 调试期结束后注释
    ret = cx_cw2015_reg_read16(CX_CW2015_REG_VERSION, &version);
    CX_CW_DEBUG("VERSION=0x%04x (ret=%d, ref high byte 0x%02x)", version, ret, CX_CW2015_VERSION_ID);
    {
        uint16_t vc = 0, soc = 0xFFFF;
        uint8_t n;
        for (n = 0; n < 10; n++) {
            qosa_task_sleep_ms(300);
            cx_cw2015_reg_read16(CX_CW2015_REG_VCELL, &vc);
            cx_cw2015_reg_read16(CX_CW2015_REG_SOC, &soc);
            if ((soc >> 8) > 0 && (soc >> 8) <= 100) {
                break;
            }
        }
        CX_CW_DEBUG("after wake: VCELL=0x%04x SOC=0x%04x (%u%%)", vc, soc, (unsigned)(soc >> 8));
    }
    */

    CX_CW_DEBUG("init ok");
    return CX_CW2015_OK;
}

int cx_cw2015_get_battery_status(cx_cw2015_battery_t *battery)
{
    int ret;
    uint16_t vcell_raw = 0;
    uint16_t soc_raw = 0;
    uint32_t voltage_mv;
    uint8_t soc_percent;

    if (battery == NULL) {
        return CX_CW2015_ERR_PARAM;
    }
    if (!g_cw_swi2c_inited) {
        cx_swi2c_pin_init();
    }

    /* 电池电压: VCELL 16bit raw, LSB=305uV (实测 0x31d0=12752 -> 3889mV, 与 SOC 一致) */
    ret = cx_cw2015_reg_read16(CX_CW2015_REG_VCELL, &vcell_raw);
    if (ret != CX_CW2015_OK) {
        return ret;
    }
    voltage_mv = (uint32_t)((uint32_t)vcell_raw * CX_CW2015_VCELL_UV_PER_LSB / 1000);
    if (voltage_mv < CX_CW2015_VALID_VOLTAGE_MIN_MV || voltage_mv > CX_CW2015_VALID_VOLTAGE_MAX_MV) {
        CX_CW_DEBUG("voltage %lu mV out of range, raw=0x%04x",
                    (unsigned long)voltage_mv, vcell_raw);
        return CX_CW2015_ERR_DATA;
    }

    /* 剩余电量: 高字节整数%, 低字节小数(1/256%) */
    ret = cx_cw2015_reg_read16(CX_CW2015_REG_SOC, &soc_raw);
    if (ret != CX_CW2015_OK) {
        return ret;
    }
    soc_percent = (uint8_t)(soc_raw >> 8);
    if ((soc_raw & 0xFF) >= 128 && soc_percent < 100) {
        soc_percent++;
    }
    if (soc_percent > 100) {
        soc_percent = 100;
    }

    battery->voltage_mv = (uint16_t)voltage_mv;
    battery->soc_percent = soc_percent;
    return CX_CW2015_OK;
}
