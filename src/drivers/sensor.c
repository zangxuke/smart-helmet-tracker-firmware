#include "sensor.h"
#include "bmp280.h"
#include "bma255.h"
#include "cx_ap3426.h"
#include "cx_silent.h"
#include "qosa_iic.h"
#include "qosa_gpio.h"
#include "cx_protocol_json.h"
#include "cx_system.h"
#include "qosa_pinctrl.h"
#ifndef DEBUG_ENABLE
    #define DEBUG_ENABLE 1
#endif

#if DEBUG_ENABLE > 0
    #define APP_DEBUG(fmt, ...) mprintf("[SENSOR][%s, %d] "fmt"\r\n", __FUNCTION__, __LINE__, ##__VA_ARGS__)
#else
    #define APP_DEBUG(FORMAT,...) 
#endif

int sensor_init(void) {
    mprintf("[SENSOR] sensor init\r\n");
    int ret = 0;
    // Configure I2C pin functions (SCL and SDA)
    qosa_pin_set_func(AP3426_I2C_SCL_PIN, AP3426_I2C_SCL_FUNC);
    qosa_pin_set_func(AP3426_I2C_SDA_PIN, AP3426_I2C_SDA_FUNC);

    // Initialize I2C channel in standard mode
    ret = qosa_i2c_init((qosa_i2c_channel_e)IIC_CHANNO, QOSA_IIC_STANDARD_MODE);
    if (ret != QOSA_I2C_SUCCESS) {
        APP_DEBUG("IIC_1 init failed, return %d\r\n", ret);
        return -1;
    }

    ret = bmp280_init();
    if (ret != 0) {
        APP_DEBUG("bmp280 init failed, return: %d\r\n", ret);
    } else {
        APP_DEBUG("bmp280 init success\r\n");
    }

    ret = bma250e_init(systemset.silent_timeout,systemset.silent_offset);
    if (ret != 0) {
        APP_DEBUG("bma250e init failed, return: %d\r\n", ret);
    } else {
        APP_DEBUG("bma250e init success\r\n");
    }
    /* 立即缓存芯片ID: 静默检测轮询可能早于MQTT注册报文组包(cx_protocol_json.c)执行,
       否则 bma250_chip_id=0 会导致芯片校验失败、静默检测被跳过 */
    bma250_chip_id = bma250e_get_chip_id();

    ret = AP3426_Init();
    if (ret != 0) {
        APP_DEBUG("AP3426 init failed, return: %d\r\n", ret);
    } else {
        APP_DEBUG("AP3426 init success\r\n");
    }
    
    return ret;
}