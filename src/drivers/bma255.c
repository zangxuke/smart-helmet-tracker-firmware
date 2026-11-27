// #include "ql_type.h"
// #include "ql_gpio.h"
#include "qosa_gpio.h"
// #include "ql_iic.h"
#include "qosa_iic.h"
#include "cx_uart.h"

#include "bma255.h"

#ifndef DEBUG_ENABLE
    #define DEBUG_ENABLE 1
#endif

#if DEBUG_ENABLE > 0
    #define APP_DEBUG(fmt, ...) mprintf("[BMA255][%s, %d] "fmt"\r\n", __FUNCTION__, __LINE__, ##__VA_ARGS__)
#else
    #define APP_DEBUG(FORMAT,...) 
#endif

#define IIC_CHANNO                    ((qosa_i2c_channel_e)BMA255_I2C_CHANNEL)
#define IIC_ADDR_BMA250E              (BMA255_I2C_SLAVE_ADDR)

u8 bma250e_get_chip_id();


static u8 bma250e_reg_read(u8 reg) {
    s32 err;
    u8 buf[5] = {0};
    err = qosa_i2c_read(IIC_CHANNO, IIC_ADDR_BMA250E, reg, buf, 0x01);
    if(err < 0) {
        APP_DEBUG("<--bma250e_reg_read addr return: 0x%x", err);
        return 0xFF;
    }
    return buf[0];
}

u8 bma250e_reg_write(u8 reg, u8 data) {
    s32 err=0;
    u8 buf[5] = {0};    

    buf[0] = data;
    buf[1] = data;
    err = qosa_i2c_write(IIC_CHANNO, IIC_ADDR_BMA250E, reg, buf, 0x01);
    if (err < 0) {
        APP_DEBUG("bma250e_write_byte error %x", err);
        return err;
    }

    for (size_t i = 0; i < 10; i++) {
        err = qosa_i2c_write(IIC_CHANNO, IIC_ADDR_BMA250E, reg, buf, 0x01);
        if (err < 0) {
            APP_DEBUG("bma250e_write_byte error %x", err);
            return err;
        }
        
        if(bma250e_reg_read(reg) != data) {
            APP_DEBUG("-------bma250e_write_byte reg:%x data 0x%x!=0x%x", reg, data,bma250e_reg_read(reg));
        }else {
            break;
        }
    }
    
    return 0;
}

//Contains the threshold definition for the high-g interrupt 修改high_g加�?�度上限阈�?? 
int bma250_change_high_th(int high) { // uint 62.5mg/16g
    u8 ret;
    int h;
    h = (high * 200) / 125;
    ret = bma250e_reg_write(BMA250_INT_4, h);
    APP_DEBUG("<--bma250e_fall HIGH:%d, BMA250_INT_4:%x-->\r\n",high, h);
    //if(high == 0)
    //    ret = bma250e_reg_write(BMA250_INT_MAP_2, 0);
    //else
        ret = bma250e_reg_write(BMA250_INT_MAP_2, 0x01);
    return ret;
}


float InvSqrt(float x) {
    float xhalf = 0.5f*x;
    union {
        float f;
        int i;
    } u;
    u.f = x;
    u.i = 0x5f375a86- (u.i >> 1); // gives initial guess y0
    x = u.f; // convert bits BACK to float
    x = x * (1.5f - xhalf * x * x); // Newton step, repeating increases accuracy
    x = x * (1.5f - xhalf * x * x); // Newton step, repeating increases accuracy
    x = x * (1.5f - xhalf * x * x); // Newton step, repeating increases accuracy
 
    return 1/x;
}


int bma250_change_fall_high(int high) {// [low_dur<7:0> + 1] ? 2 ms
    u8 ret;
    int t,value;
    float f_h = high;
    t =(int) (InvSqrt((f_h * 2.0f) / 100.0f) * (float)1000.0f);
    value =  (t / 2) - 1;
    APP_DEBUG("<--bma250e_fall h:%f,time =%d, BMA250_INT_0:%x-->\r\n",f_h, t, value);
    ret = bma250e_reg_write(BMA250_INT_0, value);
    bma250e_reg_write(BMA250_INT_MAP_2, 0x01);

    return ret;
}

int bma250_change_fall_speed(int g) {// according to low_th<7:0> ? 7.81 mg
    u8 ret;
    float low_g;
    int g_value;
    low_g =(float)(g * 100) / (float)7.81;
    g_value =  (int)low_g;
    APP_DEBUG("<--bma250e  float:%f,BMA250_INT_1=%x\r\n", low_g, g_value);
    ret = bma250e_reg_write(BMA250_INT_1, g_value);
    bma250e_reg_write(BMA250_INT_MAP_2, 0x01);

    return ret;
}

/**
 * @brief 将秒数转换为寄存器值（写入 0x27 高6位）
 * @param seconds 1~336
 * @return slo_no_mot_dur<5:0> 的值（bit 7-2）
 */
u8 bma253_calc_timeout_dur(u16 seconds)
{
    u8 dur;  // 6 位值（bit5~bit0）
    
    if (seconds >= 1 && seconds <= 16) {
        // <5:4> = 00: [<3:0> + 1] 秒
        dur = seconds - 1;           // 0x00 ~ 0x0F
    } else if (seconds >= 20 && seconds <= 80) {
        // <5:4> = 01: [<3:0> * 4 + 20] 秒
        dur = ((seconds - 20) / 4);  // 0x00 ~ 0x0F
        dur |= 0x10;                 // ✅ bit4 = 1 → <5:4> = 01
    } else if (seconds >= 88 && seconds <= 336) {
        // <5> = 1: [<4:0> * 8 + 88] 秒
        dur = ((seconds - 88) / 8);  // 0x00 ~ 0x1F
        dur |= 0x20;                 // ✅ bit5 = 1 → <5> = 1
    } else {
        dur = 0x3F;                  // ✅ 6 位最大值 = 336 秒
    }
    
    return dur;
}

// 调用：写入 0x27 时，将 dur 左移 2 位
void bma250e_set_timeout(u16 seconds)
{
    u8 dur = bma253_calc_timeout_dur(seconds);
    int result=bma250e_reg_write(BMA250_INT_5, dur << 2);
    if (result < 0)            
        APP_DEBUG("<--bma250e BMA250_INT_5 fail ret=%d-->\r\n",result);
}

/**
 * @brief 将阈值(mg)转换为寄存器值
 * @param threshold_mg 阈值，单位 mg（31~7968）
 * @return 寄存器值（0x01~0xFF）
 */
void bma253_set_threshold(u16 threshold_mg)
{
    int result;
    result =bma250e_reg_write(BMA250_INT_7, (u8)threshold_mg);
    if (result < 0)            
        APP_DEBUG("<--bma250e BMA250_INT_7 fail ret=%d-->\r\n",result);
    
}


void bma250e_update_no_motion(u16 timeout_sec, u16 threshold_mg) {
      bma250e_set_timeout(timeout_sec);
      bma253_set_threshold(threshold_mg);
}

void bma250e_clear_flag(void) {
        // 1. 写 reset_int = 1，清除锁存中断
        bma250e_reg_write(BMA250_INT_RST_LATCH, 0x8F);
        // 0x8F = bit7=1（清除）+ latch_int=1111（锁存模式）
        // 2. 恢复锁存模式（可选，如果后续还要用锁存）
        bma250e_reg_write(BMA250_INT_RST_LATCH, 0x0F);
}
void bma250e_config(u16 silent_timeout,u16 silent_offset) {
    u8 bGRange = 0; // G值范�?
    u8 bBwd = 0;    // 带宽
    u8 bSleep = 0;  // 休眠级别
    int result;

    /* 高位保留�?0
       range<3:0>:Selection of accelerometer g-range
        ´0011b´ ±2g range;
        ´0101b´ ±4g range;
        ´1000b´ ±8g range;
        ´1100b´ ±16g range;
        all other settings �? reserved (do not use)
    */
    bGRange = 0xc;  // 16g
    bma250e_reg_write(BMA250E_REG_GRANGE, bGRange);

    /* 高位保留�?0
       bw<4:0>: Selection of data filter bandwidth
        ´00xxxb´ �? 7.81 Hz, ´01000b´ �? 7.81 Hz, ´01001b´ �? 15.63 Hz,
        ´01010b´ �? 31.25 Hz, ´01011b´ �? 62.5 Hz, ´01100b´ �? 125 Hz,
        ´01101b´ �? 250 Hz, ´01110b´ �? 500 Hz, ´01111b´ �? 1000 Hz,
        ´1xxxxb´ �? 1000 Hz
    */
    bBwd = 0xe;  //bandwidth, interrupt interval,8 is 7.81hz
    bma250e_reg_write(BMA250E_REG_BWD, bBwd);

    /*  suspend, low_power_en, deep_suspend: <7:4>
        Main power mode configuration setting {suspend; lowpower_en;
        deep_suspend}:
        {0; 0; 0} �? NORMAL mode;
        {0; 0; 1} �? DEEP_SUSPEND mode;
        {0; 1; 0} �? LOW_POWER mode;
        {1; 0; 0} �? SUSPEND mode;
        {all other} �? illegal
        Please note that only certain power mode transitions are permitted.
        sleep_dur<3:0>: Configures the sleep phase duration in LOW_POWER mode:
        ´0000b´ to ´0101b´ �? 0.5 ms, ´0110b´ �? 1 ms,
        ´0111b´ �? 2 ms, ´1000b´ �? 4 ms,
        ´1001b´ �? 6 ms, ´1010b´ �? 10 ms,
        ´1011b´ �? 25 ms, ´1100b´ �? 50 ms,
        ´1101b´ �? 100 ms, ´1110b´ �? 500 ms,
        ´1111b´ �? 1 s
        Please note, that all application specific settings which are not equal to the default settings
        (refer to 6.2 register map), must be re-set to its designated values after DEEP_SUSPEND.
    */
    bSleep = 0x40 | 0x1e;// LOW_POWER_en,1000ms; /* 默认正常模式，低功�?�模式可以配置级别，比如0x4C代表休眠1ms */
    bma250e_reg_write(BMA250E_REG_PM, bSleep);
    bma250e_reg_write(BMA250E_REG_PMU_LOW_POWER, 0);//sleeptimer_mode=0  lpm1,lowpower_mode=0 

#ifndef BMP_AS_FILTERING
    bma250e_reg_write(BMA250E_REG_SCR, 0x00);        // acquire unfiltered acceleration data
#endif

//  // configure sensor interrupt
//  bmp_as_write_register(BMP_IMR2, 0x01);       // map new data interrupt to INT1 pin
//  bmp_as_write_register(BMP_ISR2, 0x10);       // enable new data interrupt
//  
//  // enable CC430 interrupt pin for data read out from acceleration sensor
//  AS_INT_IFG &= ~AS_INT_PIN;                   // Reset flag
//  AS_INT_IE  |=  AS_INT_PIN;                   // Enable interrupt
//Contains the interrupt reset bit and the interrupt mode selection. 

// clear any latched interrupts, and latch intr  temporary ,250ms
result = bma250e_reg_write(BMA250_INT_RST_LATCH, 0x00);

    qosa_task_sleep_ms(100);
if (result < 0)            
    APP_DEBUG("<--bma250e BMA250_INT_RST_LATCH fail ret=%d-->\r\n",result);  
    //Contains the behavioural configuration (electrical behaviour) of the interrupt pins.
  
/*  
int2_od: select �?0’push-pull, or �?1�? open drain behavior for INT2 pin
int2_lvl: select �?0’active low, or �?1’active high level for INT2 pin
int1_od: select �?0’push-pull, or �?1�? open drain behavior for INT1 pin
int1_lvl: select �?0’active low, or �?1’active high level for INT1 pin  
INT 1 is  DTR
DTR
*/    
    //intr 1:push-pull,active low; intr 2:push-pull,active low
    result = bma250e_reg_write(BMA250_INT_OUT_CTRL, 0x02);
    if (result < 0)            
        APP_DEBUG("<--bma250e BMA250_INT_OUT_CTRL fail ret=%d-->\r\n",result);

    //Controls which interrupt signals are mapped to the INT1 pin
    //disable int1 single tap and high-g to int1
    result = bma250e_reg_write(BMA250_INT_MAP_0, 0x08);  // int1
    if (result < 0)//          goto out
        APP_DEBUG("<--bma250e BMA250_INT_MAP_0 fail ret=%d-->\r\n",result);
    // close int2
    result = bma250e_reg_write(BMA250_INT_MAP_1, 0);   //   
    if (result < 0)// enable int2
        APP_DEBUG("<--bma250e BMA250_INT_MAP_1 fail ret=%d-->\r\n",result);
    result = bma250e_reg_write(BMA250_INT_MAP_2, 0x00); // int2
    if (result < 0)            
        APP_DEBUG("<--bma250e BMA250_INT_MAP_2 fail ret=%d-->\r\n",result);


    //Controls which interrupt engines in group 0 are enabled
    // single tap interrupt enable
    result = bma250e_reg_write(BMA250_INT_EN_0, 0x00);   
    if (result < 0)            
        APP_DEBUG("<--bma250e BMA250_INT_EN_0 fail ret=%d-->\r\n",result);
    //Controls which interrupt engines in group 1 are enabled
    //enable low-g and  high-g interrupt:x-axis, y-axis, z-axis
    result = bma250e_reg_write(BMA250_INT_EN_1, 0x00);
    if (result < 0)            
        APP_DEBUG("<--bma250e BMA250_INT_EN_1 fail ret=%d-->\r\n",result);
    

    result =bma250e_reg_write(BMA250_INT_EN_2, 0x0F);
    if (result < 0)            
        APP_DEBUG("<--bma250e BMA250_INT_EN_2 fail ret=%d-->\r\n",result);
    
     // 12. No-motion 延迟时间：20秒（0x00 = 1秒）
    // 0x0F = 16秒，0x40 = 20秒
   bma250e_set_timeout(silent_timeout);
    
    // 13. No-motion 阈值：16g量程下约 62mg
    bma253_set_threshold(silent_offset);
}

// 函数名字写的是BMA250E，但实际是BMA255
// BMA255是BMA250E的升级版本，寄存器地址和功能基本一样，兼容BMA250E
int bma250e_init(u16 silent_timeout,u16 silent_offset) {
    // s32 ret = 0;

    // qosa_pin_set_func(BMA255_I2C_SCL_PIN, BMA255_I2C_SCL_FUNC);
    // qosa_pin_set_func(BMA255_I2C_SDA_PIN, BMA255_I2C_SDA_FUNC);

    // ret = qosa_i2c_init(IIC_CHANNO, QOSA_IIC_STANDARD_MODE);
    // if (ret != QOSA_I2C_SUCCESS) {
    //     APP_DEBUG("bma250e_init qosa_i2c_init failed ret=%d", ret);
    //     return ret;
    // }
    uint8_t chipID = bma250e_get_chip_id();
    if(chipID != 0xfa) {
        APP_DEBUG("bma250e_get_chip_id=0x%x\n", chipID);
        return -1;
    }

    bma250e_config(silent_timeout,silent_offset);
    //bma250e_setrange(16);
    return 0;
}

u8 bma250e_get_chip_id() {
    u8 chipID = 0x0;
    chipID = bma250e_reg_read(BMA250E_REG_CHIP_ID);
    APP_DEBUG("<- BMA250E chip ID = 0x%x->\r\n", chipID);
    return chipID;
}

u8 bama250e_get_offset() {
    u8 offset = 0;
    /* FIXME */
    return offset;
}

//得到加�?�度�?(原始�?)
//gx,gy,gz:�?螺仪x,y,z轴的原始读数(有符�?)
int bma250e_get_acceleration(s16 *gx, s16 *gy, s16 *gz) {
    s16 acc_x,acc_y,acc_z;
    u16 buf[6];

    buf[1] = (u8)bma250e_reg_read(BMA250E_REG_ACC_X_LSB);
    buf[0] = (u8)bma250e_reg_read(BMA250E_REG_ACC_X_MSB);
    buf[3] = (u8)bma250e_reg_read(BMA250E_REG_ACC_Y_LSB);
    buf[2] = (u8)bma250e_reg_read(BMA250E_REG_ACC_Y_MSB);
    buf[5] = (u8)bma250e_reg_read(BMA250E_REG_ACC_Z_LSB);
    buf[4] = (u8)bma250e_reg_read(BMA250E_REG_ACC_Z_MSB);

    //acc_x = (u8)bma250e_reg_read(BMA250E_REG_ACC_X_MSB);
    //acc_x = (acc_x << 8) | (u8)bma250e_reg_read(BMA250E_REG_ACC_X_LSB);
    //acc_y = (u8)bma250e_reg_read(BMA250E_REG_ACC_Y_MSB);
    //acc_y = (acc_y << 8) | (u8)bma250e_reg_read(BMA250E_REG_ACC_Y_LSB);
    //acc_z = (u8)bma250e_reg_read(BMA250E_REG_ACC_Z_MSB);
    //acc_z = (acc_z << 8) | (u8)bma250e_reg_read(BMA250E_REG_ACC_Z_LSB);
    
    acc_x = (buf[0] << 8) | buf[1];
    acc_y = (buf[2] << 8) | buf[3];
    acc_z = (buf[4] << 8) | buf[5];

    *gx = acc_x / 64;
    *gy = acc_y / 64;
    *gz = acc_z / 64;
    APP_DEBUG(" XYZ=%d,%d,%d(%02x,%02x,%02x,%02x,%02x,%02x)\r\n",
        *gx, *gy,*gz, buf[0], buf[1], buf[2], buf[3], buf[4], buf[5]);
    return 0;

}


u8 bma250e_getint1status(void) {
    u8 ret;
    ret = bma250e_reg_read(0x9);
    if(ret == 0xFF) {
        APP_DEBUG("<--bma250e_getint1status read fail ret=%d-->\r\n",ret);
        return 0;
    }
    APP_DEBUG("<- BMA250E int1status = 0x%x->\r\n", ret);
    return ret;
}

u8 bma250e_clearintstatus(void) {
    u8 result;
    // clear any latched interrupts, and latch intr  temporary ,500ms
    result = bma250e_reg_write(BMA250_INT_RST_LATCH, 0x82);      

    if (result < 0)            
        APP_DEBUG("<--bma250e BMA250_INT_RST_LATCH fail ret=%d-->\r\n",result);  
        //Contains the behavioural configuration (electrical behaviour) of the interrupt pins.
  
    return result;
}


u8 bma250e_getrange(void) {
    u8 ret, range;
    range = bma250e_reg_read(0xf);
    range = range & BMA250_RANGE_MASK;

    switch (range) {
    case BMA250_RANGE_16G:
        ret = 16;
        break;
    case BMA250_RANGE_8G:
        ret = 8;
        break;
    case BMA250_RANGE_4G:
        ret = 4;
        break;
    case BMA250_RANGE_2G:
        ret = 2;
        break;
    default:
        ret = 0;
        break;
    }

    return ret;
}
void bma250e_setrange(u8 range) {
    u8 flag,result;
    switch (range) {
    case 16:
        flag = BMA250_RANGE_16G;
        break;
    case 8:
        flag = BMA250_RANGE_8G;
        break;
    case 4:
        flag = BMA250_RANGE_4G;
        break;
    case 2:
        
    default:
        flag = BMA250_RANGE_2G;
        break;
    }
    result = bma250e_reg_write(BMA250E_REG_GRANGE, flag);
    if (result < 0)//          goto out
        APP_DEBUG("<--bma250e_setrange ret=%d-->\r\n",result);
}

/*********************************************************************
 * @fn      BMA250E_GetSleep
 *
 * @brief   获取睡眠模式
 *
 * @param   SleepMode -> 睡眠状�??
 *
 * @return  None.
 */
bool bma250e_getsleep(void) {
//   bool ret = FALSE;
    u8 SleepMode,value;
    SleepMode = bma250e_reg_read(0x11);
    if(SleepMode == 0xFF) {
        APP_DEBUG("<--bma250e_getsleep read fail ret=%d-->\r\n",SleepMode);
        return FALSE;
    }
    value = BMA250_SLEEP_MODE_SUSPEND & SleepMode;
    return value ? 1 : 0;
}

/*********************************************************************
 * @fn      BMA250E_SetSleep
 *
 * @brief   设置是否睡眠
 *
 * @param   sleep -> 是否休眠
 *
 * @return  None.
 */
bool bma250e_setsleep(bool sleep) {
    bool ret = 0;
    u8 SleepMode = 0;
    SleepMode = bma250e_getsleep();
    SleepMode = SleepMode & (~BMA250_SLEEP_MODE_LOW_POWER);
    if (sleep) {
        SleepMode |= BMA250_SLEEP_MODE_SUSPEND;
    }
    ret = bma250e_reg_write(0x11,SleepMode);           

    return ret;
} 

