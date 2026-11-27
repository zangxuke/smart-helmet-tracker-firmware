#include "ql_type.h"
#include "qosa_sys.h"
#include "qosa_iic.h"
#include "qosa_gpio.h"

#include "bmp280.h"

#ifndef DEBUG_ENABLE
    #define DEBUG_ENABLE 1
#endif

#if DEBUG_ENABLE > 0
#define APP_DEBUG(fmt, ...) mprintf("[BMP280][%s, %d] "fmt"\r\n", __FUNCTION__, __LINE__, ##__VA_ARGS__)

#else
#define APP_DEBUG(FORMAT,...) 
#endif

/* ------------------------------------------------------------------------------------------------
*                                           Local Variables
* ------------------------------------------------------------------------------------------------
*/
static u8 calData[CALIB_DATA_SIZE+20];


static u8 mode = BMP280_NORMAL_MODE;
static u8 t_sb = BMP280_T_SB3;
static u8 p_oversampling = BMP280_P_MODE_5;
static u8 t_oversampling = BMP280_T_MODE_2;
static u8 filter_coefficient = BMP280_FILTER_MODE_4;

static u8 bmp280_reg_read(u8 reg,u8 *data,u8 len);
static u8 bmp280_reg_write(u8 reg, u8 data) {
    s32 err=0;
    u8 buf[8] = {0};
#if 1
    buf[0] = data;
    buf[1] = data;
    err = qosa_i2c_write((qosa_i2c_channel_e)IIC_CHANNO, IIC_ADDR_BMP280, reg, buf, 0x01);
    if (err < 0) {
        APP_DEBUG("bmp280_write_byte error %x", err);
        return err;
    }

    for (int i = 0; i < 10; i++) {
        err = qosa_i2c_write((qosa_i2c_channel_e)IIC_CHANNO, IIC_ADDR_BMP280, reg, buf, 0x01);
        if (err < 0) {
            APP_DEBUG("bmp280_write_byte error %x", err);
            return err;
        }
        bmp280_reg_read(reg,buf,1);
        if(buf[0] != data) {
            APP_DEBUG("-------bmp280_write_byte reg:%x data 0x%x!=0x%x", reg, data,buf[0]);
        }else {
            break;
        }
    }
#else
    buf[0] = data;
    buf[1] = data;
    err = ql_i2c_write(IIC_CHANNO, IIC_ADDR_BMP280, reg, buf, 1);
    //err = Ql_IIC_Write(IIC_CHANNO, IIC_ADDR_BMP280, buf, 2);
    if (err < 0)
    {
        APP_DEBUG("bmp280_reg_write error %d!!\n", err);
        return err;
    } 
#endif
    
    return 0;
}



static u8 bmp280_reg_read(u8 reg,u8 *data,u8 len) {
    s32 err;
    u8 buffer[8];
   /* 
    err = ql_i2c_write(IIC_CHANNO, IIC_ADDR_BMP280, reg, buf, 1);
    //err = Ql_IIC_Write(IIC_CHANNO, IIC_ADDR_BMP280, &reg, 1);
    if(err< 0)
    {
        APP_DEBUG("\r\n<--bmp280_reg_read addr write fail ret=%d-->\r\n",err);
        return err;
    }
    */
    //iic_read(handle_iic, IIC_ADDR_BMP280, reg, buffer, len);
    //if(err< 0)
    //{
    //    APP_DEBUG("<--bmp280_reg_read addr ret=%d",err);
    //    return err;
    //}
    for(size_t i = 0; i < len; i++) {
        err = qosa_i2c_read((qosa_i2c_channel_e)IIC_CHANNO, IIC_ADDR_BMP280, reg+i, buffer, 1);
        if (err < 0) {
            APP_DEBUG("<--bmp280_reg_read data read fail ret=%x-->", err);
            return (u8)err;
        }
        //err = Ql_IIC_Read(IIC_CHANNO, IIC_ADDR_BMP280, data, len);
        //if(err < 0)
        //{
        //    APP_DEBUG("<--bmp280_reg_read data read fail ret=%d-->",err);
        //    return err;
        //}
        data[i] = buffer[0];
        //APP_DEBUG("<--bmp280_reg_read data[%d]:0x%x", i, buffer[0]);
    }
    return 0;
}


u8 bmp280_get_chip_id() {
    u8 chipID = 0x0;
    bmp280_reg_read(ADDR_PROD_ID, &chipID, 1);
    APP_DEBUG("<- bmp280_get_chip_id chip ID = 0x%x->\r\n", chipID);
    return chipID;
}


/* Returns temperature in DegC, float precision. Output value of ��51.23�� equals 51.23 DegC. */
float bmp280_compensate_temperature_double(s32 adc_T) {
    Bmp280Calibration_t *p = (Bmp280Calibration_t *)calData;
    float var1, var2, temperature;

    var1 = (((float) adc_T) / 16384.0 - ((float) p->dig_T1) / 1024.0)
            * ((float) p->dig_T2);
    var2 = ((((float) adc_T) / 131072.0 - ((float) p->dig_T1) / 8192.0)
            * (((float) adc_T) / 131072.0 - ((float) p->dig_T1) / 8192.0))
            * ((float) p->dig_T3);
    p->t_fine = (s32) (var1 + var2);
    temperature = (var1 + var2) / 5120.0;

    return temperature;
}

/* Returns pressure in Pa as float. Output value of ��96386.2�� equals 96386.2 Pa = 963.862 hPa */
float bmp280_compensate_pressure_double(s32 adc_P) {
    float var1, var2, pressure;
    Bmp280Calibration_t *p = (Bmp280Calibration_t *)calData;
 
    var1 = ((float) p->t_fine / 2.0) - 64000.0f;
    var2 = var1 * var1 * ((float) p->dig_P6) / 32768.0f;
    var2 = var2 + var1 * ((float) p->dig_P5) * 2.0f;
    var2 = (var2 / 4.0) + (((float) p->dig_P4) * 65536.0f);
    var1 = (((float) p->dig_P3) * var1 * var1 / 524288.0f
            + ((float) p->dig_P2) * var1) / 524288.0f;
    var1 = (1.0 + var1 / 32768.0f) * ((float) p->dig_P1);
    
    if (var1 == 0.0) {
        return 0; // avoid exception caused by division by zero
    }
    
    pressure = 1048576.0 - (float) adc_P;
    pressure = (pressure - (var2 / 4096.0f)) * 6250.0f / var1;
    var1 = ((float) p->dig_P9) * pressure * pressure / 2147483648.0f;
    var2 = pressure * ((float) p->dig_P8) / 32768.0f;
    pressure = pressure + (var1 + var2 + ((float) p->dig_P7)) / 16.0f;
    
    return pressure;
}


/**************************************************************************************************
 * @fn          sensorBmp280Read
 *
 * @brief       Read temperature and pressure data
 *
 * @param       data - buffer for temperature and pressure (6 bytes)
 *
 * @return      TRUE if valid data
 */

u8 bmp280_get_t_p(s32 *temp, u32 *press) {
    u8 data[16];
    s32 utemp, upress;
    Bmp280Calibration_t *p = (Bmp280Calibration_t *)calData;
    s32 v_x1_u32r;
    s32 v_x2_u32r;
    s32 temperature;
    uint32_t pressure;


    bmp280_reg_read(ADDR_PRESS_MSB, &data[0],3);
    bmp280_reg_read(ADDR_TEMP_MSB, &data[3],3);

    // Pressure
    upress = (s32)((((uint32_t)(data[0])) << 12) | (((uint32_t)(data[1])) << 4) | ((uint32_t)data[2] >> 4));

    // Temperature
    utemp = (s32)((( (uint32_t) (data[3])) << 12) | (((uint32_t)(data[4])) << 4) | ((uint32_t)data[5] >> 4));

    // Compensate temperature
    v_x1_u32r  = ((((utemp >> 3) - ((s32)p->dig_T1 << 1))) * ((s32)p->dig_T2)) >> 11;
    v_x2_u32r  = (((((utemp >> 4) - ((s32)p->dig_T1)) * ((utemp >> 4) - ((s32)p->dig_T1))) >> 12) * ((s32)p->dig_T3)) >> 14;
    p->t_fine = v_x1_u32r + v_x2_u32r;
    temperature  = (p->t_fine * 5 + 128) >> 8;
    *temp = temperature;

    // Compensate pressure
    v_x1_u32r = (((s32)p->t_fine) >> 1) - (s32)64000;
    v_x2_u32r = (((v_x1_u32r >> 2) * (v_x1_u32r >> 2)) >> 11) * ((s32)p->dig_P6);
    v_x2_u32r = v_x2_u32r + ((v_x1_u32r * ((s32)p->dig_P5)) << 1);
    v_x2_u32r = (v_x2_u32r >> 2) + (((s32)p->dig_P4) << 16);
    v_x1_u32r = (((p->dig_P3 * (((v_x1_u32r >> 2) * (v_x1_u32r >> 2)) >> 13)) >> 3) +
    ((((s32)p->dig_P2) * v_x1_u32r) >> 1)) >> 18;
    v_x1_u32r = ((((32768+v_x1_u32r)) * ((s32)p->dig_P1)) >> 15);

    if (v_x1_u32r == 0)
        return 0xFF; /* Avoid exception caused by division by zero */

    pressure = (((uint32_t)(((s32)1048576) - upress) - (v_x2_u32r >> 12))) * 3125;
    if (pressure < 0x80000000)
        pressure = (pressure << 1) / ((uint32_t)v_x1_u32r);
    else
        pressure = (pressure / (uint32_t)v_x1_u32r) * 2;
    v_x1_u32r = (((s32)p->dig_P9) * ((s32)(((pressure >> 3) * (pressure >> 3)) >> 13))) >> 12;
    v_x2_u32r = (((s32)(pressure >> 2)) * ((s32)p->dig_P8)) >> 13;
    pressure = (uint32_t)((s32)pressure + ((v_x1_u32r + v_x2_u32r + p->dig_P7) >> 4));

    *press = pressure;

    return 0;
}


/**************************************************************************************************
 * @fn          sensorBmp280Enable
 *
 * @brief       Enable/disable measurements
 *
 * @param       enable - flag to turn the snesor on/off
 *
 * @return      none

 Use case           Mode    Over sampling   osrs_p  osrs_t  IIR filter coeff. Timing    ODR[Hz] BW [Hz]  
                            setting                         (see 3.3.3)                 (see 3.8.2) (see 3.3.3)
 handheld device
 low-power          Normal  Ultra high      ��16     ��2      4                tstandby=   10.0    0.92
 (e.g. Android)             resolution                                       62.5 ms

 handheld device
 dynamic            Normal  Standard        ��4      ��1      16               tstandby=   83.3      1.75
 (e.g. Android)             resolution                                       0.5 ms
 
 Weather
 monitoring        Forced  Ultra low power  ��1      ��1      Off              1/min       1/60      full
                            (lowest power)
 
 Elevator / floor
 change            Normal   Standard        ��4      ��1       4               tstandby=   7.3       0.67
 detection                  resolution                                      125 ms
 
 Drop detection    Normal   Lowpower        ��2      ��1      Off              tstandby =  125      full
                                                                             0.5 ms
 Indoor
 navigation        Normal  Ultra high       ��16     ��2      16              tstandbyms=  26.3     0.55
                            resolution                                      0.5 
 */
void bmp280_enable(u8 enable) {
    u8 val,reg;
    //u8 err;
    
    reg = ADDR_CTRL_MEAS;
    if (enable) {
        // Enable forced mode
        val = mode | OSRSP(p_oversampling) | OSRST(t_oversampling);
    }else {
        val = PM_OFF;
    }
    bmp280_reg_write(reg, val);
    
    reg = ADDR_CONFIG;
    val = FILTER(filter_coefficient) | TSB(t_sb);
    bmp280_reg_write(reg, val);
}

/**************************************************************************************************
 * @fn          bmp280_init
 *
 * @brief       Initalise the sensor
 *
 * @return      none
 */
int bmp280_init(void) {
    //u8 ret;
    u8 val,i;
    s32 ret;
    //ret = Ql_IIC_Config(1,TRUE, IIC_ADDR_BMP280, 40);// just for the IIC controller
    //if(ret < 0)
    //{
    //    APP_DEBUG("\r\n<--Failed !! bmp280_init IIC controller Ql_IIC_Config channel 1 fail ret=%d-->\r\n",ret);
    //    return;
    //}

    // qosa_pin_set_func(BMP280_I2C_SCL_PIN, BMP280_I2C_SCL_FUNC);
    // qosa_pin_set_func(BMP280_I2C_SDA_PIN, BMP280_I2C_SDA_FUNC);

    // ret = qosa_i2c_init((qosa_i2c_channel_e)IIC_CHANNO, QOSA_IIC_STANDARD_MODE);
    // if (ret != QOSA_I2C_SUCCESS) {
    //     APP_DEBUG("bmp280_init qosa_i2c_init failed ret=%d", ret);
    //     return ret;
    // }

    for(i = 0; i < CALIB_DATA_SIZE; i++) {
        ret = bmp280_reg_read(ADDR_CALIB + i, &calData[i], 1);
        if (ret != 0) {
            APP_DEBUG("[BMP280] bmp280_init bmp280_reg_read failed ret=%d\n", ret);
            return ret;
        }
        APP_DEBUG("[BMP280] calData:%d",calData[i]);
    }

    // Reset the sensor
    val = VAL_RESET_EXECUTE;
    ret = bmp280_reg_write(ADDR_RESET, val);
    if (ret != 0) {
        APP_DEBUG("[BMP280] bmp280_init bmp280_reg_write failed ret=%d\n", ret);
        return ret;
    }
    
    qosa_task_sleep_ms(200);
    
    APP_DEBUG("<--bmp280_enable-->");
    bmp280_enable(1);
    APP_DEBUG("<--bmp280_init-->");
    return 0;
}


/**************************************************************************************************
 * @fn          sensorBmp280Convert
 *
 * @brief       Convert raw data to object and ambience tempertaure
 *
 * @param       data - raw data from sensor
 *
 * @param       temp - converted temperature
 *
 * @param       press - converted pressure
 *
 * @return      none
 **************************************************************************************************/
void sensorBmp280Convert(u8 *data, s32 *temp, u32 *press) {
    s32 utemp, upress;
    Bmp280Calibration_t *p = (Bmp280Calibration_t *)calData;
    s32 v_x1_u32r;
    s32 v_x2_u32r;
    s32 temperature;
    u32 pressure;

    // Pressure
    upress = (s32)((((u32)(data[0])) << 12) | (((u32)(data[1])) << 4) | ((u32)data[2] >> 4));

    // Temperature
    utemp = (s32)((( (u32) (data[3])) << 12) |    (((u32)(data[4])) << 4) | ((u32)data[5] >> 4));

    // Compensate temperature
    v_x1_u32r  = ((((utemp >> 3) - ((s32)p->dig_T1 << 1))) * ((s32)p->dig_T2)) >> 11;
    v_x2_u32r  = (((((utemp >> 4) - ((s32)p->dig_T1)) * ((utemp >> 4) - ((s32)p->dig_T1))) >> 12) * ((s32)p->dig_T3)) >> 14;
    p->t_fine = v_x1_u32r + v_x2_u32r;
    temperature  = (p->t_fine * 5 + 128) >> 8;
    *temp = temperature;

    // Compensate pressure
    v_x1_u32r = (((s32)p->t_fine) >> 1) - (s32)64000;
    v_x2_u32r = (((v_x1_u32r >> 2) * (v_x1_u32r >> 2)) >> 11) * ((s32)p->dig_P6);
    v_x2_u32r = v_x2_u32r + ((v_x1_u32r * ((s32)p->dig_P5)) << 1);
    v_x2_u32r = (v_x2_u32r >> 2) + (((s32)p->dig_P4) << 16);
    v_x1_u32r = (((p->dig_P3 * (((v_x1_u32r >> 2) * (v_x1_u32r >> 2)) >> 13)) >> 3) +
      ((((s32)p->dig_P2) * v_x1_u32r) >> 1)) >> 18;
    v_x1_u32r = ((((32768+v_x1_u32r)) * ((s32)p->dig_P1))    >> 15);

    if (v_x1_u32r == 0)
        return; /* Avoid exception caused by division by zero */

    pressure = (((u32)(((s32)1048576) - upress) - (v_x2_u32r >> 12))) * 3125;
    if (pressure < 0x80000000)
        pressure = (pressure << 1) / ((u32)v_x1_u32r);
    else
        pressure = (pressure / (u32)v_x1_u32r) * 2;
    v_x1_u32r = (((s32)p->dig_P9) * ((s32)(((pressure >> 3) * (pressure >> 3)) >> 13))) >> 12;
    v_x2_u32r = (((s32)(pressure >> 2)) * ((s32)p->dig_P8)) >> 13;
    pressure = (u32)((s32)pressure + ((v_x1_u32r + v_x2_u32r + p->dig_P7) >> 4));

    *press = pressure;
}



/**************************************************************************************************
 * @fn          sensorBmp280Convert
 *
 * @brief       Convert raw data to object and ambience tempertaure
 *
 * @param       data - raw data from sensor
 *
 * @param       temp - converted temperature
 *
 * @param       press - converted pressure
 *
 * @return      none
 **************************************************************************************************/
void bmp280_convert_tp(s32 utemp, s32 upress, s32 *temp, u32 *press) {
    //s32 utemp, upress;
    Bmp280Calibration_t *p = (Bmp280Calibration_t *)calData;
    s32 v_x1_u32r;
    s32 v_x2_u32r;
    s32 temperature;
    u32 pressure;

    // Pressure
    //upress = (s32)((((u32)(data[0])) << 12) | (((u32)(data[1])) << 4) | ((u32)data[2] >> 4));

    // Temperature
    //utemp = (s32)((( (u32) (data[3])) << 12) |    (((u32)(data[4])) << 4) | ((u32)data[5] >> 4));

    // Compensate temperature
    v_x1_u32r  = ((((utemp >> 3) - ((s32)p->dig_T1 << 1))) * ((s32)p->dig_T2)) >> 11;
    v_x2_u32r  = (((((utemp >> 4) - ((s32)p->dig_T1)) * ((utemp >> 4) - ((s32)p->dig_T1))) >> 12) * ((s32)p->dig_T3)) >> 14;
    p->t_fine = v_x1_u32r + v_x2_u32r;
    temperature  = (p->t_fine * 5 + 128) >> 8;
    *temp = temperature;

    // Compensate pressure
    v_x1_u32r = (((s32)p->t_fine) >> 1) - (s32)64000;
    v_x2_u32r = (((v_x1_u32r >> 2) * (v_x1_u32r >> 2)) >> 11) * ((s32)p->dig_P6);
    v_x2_u32r = v_x2_u32r + ((v_x1_u32r * ((s32)p->dig_P5)) << 1);
    v_x2_u32r = (v_x2_u32r >> 2) + (((s32)p->dig_P4) << 16);
    v_x1_u32r = (((p->dig_P3 * (((v_x1_u32r >> 2) * (v_x1_u32r >> 2)) >> 13)) >> 3) +
      ((((s32)p->dig_P2) * v_x1_u32r) >> 1)) >> 18;
    v_x1_u32r = ((((32768+v_x1_u32r)) * ((s32)p->dig_P1))    >> 15);

    if (v_x1_u32r == 0)
        return; /* Avoid exception caused by division by zero */

    pressure = (((u32)(((s32)1048576) - upress) - (v_x2_u32r >> 12))) * 3125;
    if (pressure < 0x80000000)
        pressure = (pressure << 1) / ((u32)v_x1_u32r);
    else
        pressure = (pressure / (u32)v_x1_u32r) * 2;
    v_x1_u32r = (((s32)p->dig_P9) * ((s32)(((pressure >> 3) * (pressure >> 3)) >> 13))) >> 12;
    v_x2_u32r = (((s32)(pressure >> 2)) * ((s32)p->dig_P8)) >> 13;
    pressure = (u32)((s32)pressure + ((v_x1_u32r + v_x2_u32r + p->dig_P7) >> 4));

    *press = pressure;
}



