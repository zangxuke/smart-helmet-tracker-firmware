#ifndef __CX_GPIO_H__
#define __CX_GPIO_H__

#include "qosa_def.h"
#include "qosa_sys.h"
#include "qosa_gpio.h"
#include "cx_board_audio_pins.h"

/*===========================================================================
 *  Macro Definition
 ===========================================================================*/
#define QOS_LOG_TAG LOG_TAG_DEMO

#define GPIO_REPLAY                 5
#define EC800M_AUD_ONOFF            6
// #define EC800M_RST                  15
#define GPIO_KEY3                   16
#define EC800Z_SOS                         19
#define EC800_INT1                  20
#define EC800_SPK_EN                CX_BOARD_AUDIO_AMP_EN_PIN
#define BLE_SLEEP                   22
#define GPIO_KEY2                   25
// #define AP3426_INT_PIN30_GPIO29     30
// #define REPLAY_PIN31_GPIO30         31
// #define CAP_CONTROL_PIN32_GPIO31    32
// #define GPIO_LED_G                  55
// #define EC800_AP3426_INT            56
// #define EC800_I2C_SCL               57
// #define EC800_I2C_SDA               58
#define EC800_USB_BOOT              82
#define VDD_3V3_EN                  100  /* 内核 pin map: GNSS_LDO_EN, 应用保持输出 HIGH 供电 */
#define EC800_GNSS_WAKEUP           101  /* 内核 pin map: GNSS_VMAIN_EN, 应用层禁止抢占配置 */

/* 双色工作灯(高电平点亮): 红灯=物理pin16(GPIO25), 绿灯=物理pin25(PWM2)
   红灯使用 GPIO 控制, 绿灯使用 PWM 控制以降低亮度(配合红灯产生黄灯效果)
   _PIN 为物理引脚号, 用于 g_cx_gpio_cfg 表/qosa_pin_set_func;
   _GPIO 为GPIO编号, 用于 qosa_gpio_set_level */
#define EG800Z_LED_RED_PIN               16
#define EG800Z_LED_GREEN_PIN             25
#define EG800Z_LED_RED_GPIO              25

/* 绿灯 PWM 参数（原 EG800Z_LED_GREEN_GPIO 已废弃，改用 PWM2）: pin25 → PWM2, pinmux func=5 */
#define EG800Z_LED_GREEN_PWM_NUM         3      /* PWM 通道号 */
#define EG800Z_LED_GREEN_PWM_FUNC        5      /* pinmux 功能编号 */
#define EG800Z_LED_GREEN_PWM_PERIOD      2000   /* PWM 总周期 */
#define EG800Z_LED_GREEN_PWM_PSC         13     /* 预分频: 26MHz/13/2000 = 1kHz */
#define EG800Z_LED_GREEN_PWM_DUTY        200    /* 高电平周期数, 占空比 = 200/2000 = 10% (可调) */

#define BMA250_INT                  23
#define AP3426_INT                  30
#define CAP_CONTROL                 51   /* 物理引脚 51, GPIO 表中初始化为输出 */
#define FIVE_V_IN_LEVEL             81   /* 物理引脚 81, 新硬件 5V 输入检测 (低有效: 低=充电中) */

/*===========================================================================
  *  struct
  ===========================================================================*/
/**
 * @enum qosa_gpio_cfg_demo_t
 * @brief GPIO configuration structure definition
 */
typedef struct
{
    qosa_uint8_t          pin_num;
    qosa_gpio_direction_e gpio_dir;
    qosa_gpio_pull_e      gpio_pull;  // for input only
    qosa_gpio_level_e     gpio_lvl;   // for output only
} cx_gpio_cfg_demo_t;

/*===========================================================================
 *  Function Declaration
 ===========================================================================*/
extern void cx_gpio_init(void);
extern void cx_work_led_set(int green,int red);

/* 唤醒诊断实验(临时): pad 中断纯 RAM 计数, 详见 cx_gpio.c */
extern volatile qosa_uint32_t cx_pad_hit[3];
/* pad 注册结果: [0..2]=deinit ret, [3..5]=init ret, 0x7FFFFFFF=未执行 */
extern qosa_int32_t cx_key_lpm_dbg[6];
/* 重新挂载三个按键唤醒 pad(deinit + init), 供串口命令验证用 */
void cx_key_wakeup_pin_mount(void);

#define UNIRTOS_APP_RAMCODE_SECTION __attribute__((section(".unirtos_app_ramcode")))

#endif
