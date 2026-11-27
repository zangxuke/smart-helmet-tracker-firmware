#ifndef BMP280_H
#define BMP280_H

#include "ql_type.h"
#include "cx_uart.h"

/*===========================================================================
 *  Current chip IIC config (hardware IIC)
 *  Note: slave address is 7-bit format.
 ===========================================================================*/
#define BMP280_I2C_CHANNEL                      0
#define BMP280_I2C_SLAVE_ADDR                   (0x76 << 1)  /* SPI_DO = 0 */

/* Reference iic_demo pinmux configuration */
#define BMP280_I2C_SCL_PIN                      57
#define BMP280_I2C_SCL_FUNC                     2
#define BMP280_I2C_SDA_PIN                      58
#define BMP280_I2C_SDA_FUNC                     2

#define IIC_CHANNO                              BMP280_I2C_CHANNEL
#define IIC_ADDR_BMP280                         BMP280_I2C_SLAVE_ADDR

// Registers
#define ADDR_CALIB                          0x88
#define ADDR_PROD_ID                        0xD0
#define ADDR_RESET                          0xE0
#define ADDR_STATUS                         0xF3
#define ADDR_CTRL_MEAS                      0xF4
#define ADDR_CONFIG                         0xF5
#define ADDR_PRESS_MSB                      0xF7
#define ADDR_PRESS_LSB                      0xF8
#define ADDR_PRESS_XLSB                     0xF9
#define ADDR_TEMP_MSB                       0xFA
#define ADDR_TEMP_LSB                       0xFB
#define ADDR_TEMP_XLSB                      0xFC

// Reset values
#define VAL_PROD_ID                         0x58
#define VAL_RESET                           0x00
#define VAL_STATUS                          0x00
#define VAL_CTRL_MEAS                       0x00
#define VAL_CONFIG                          0x00
#define VAL_PRESS_MSB                       0x80
#define VAL_PRESS_LSB                       0x00
#define VAL_TEMP_MSB                        0x80
#define VAL_TEMP_LSB                        0x00

// Test values
#define VAL_RESET_EXECUTE                   0xB6
#define VAL_CTRL_MEAS_TEST                  0x55

// Misc.
#define MEAS_DATA_SIZE                      6
#define CALIB_DATA_SIZE                     24

#define RES_OFF                             0
#define RES_ULTRA_LOW_POWER                 1
#define RES_LOW_POWER                       2
#define RES_STANDARD                        3
#define RES_HIGH                            5
#define RES_ULTRA_HIGH                      6

// Bit fields in CTRL_MEAS register
#define PM_OFF                              0
#define PM_FORCED                           1
#define PM_NORMAL                           3

#define OSRST(v)                            ((v) << 5)
#define OSRSP(v)                            ((v) << 2)


#define TSB(v)                              ((v) << 5)
#define FILTER(v)                           ((v) << 2)





/* ��foreced mode�£�1s�Ĳ������ڣ��¶Ⱥ���ѹʹ����͵ľ��Ȳɼ�����ʹ����С���˲���ϵ��,
 * ���ݵĲɼ�ʱ������6ms��ƽ������Ϊ3.27uA��
 * */
 
/* ��foreced mode�£�1s�Ĳ�������, �¶Ⱥ���ѹʹ����ߵľ��Ȳɼ�����ʹ�������˲���ϵ����
 * ���ݵĲɼ�ʱ������70ms��ƽ������Ϊ30uA��
 * */
 
typedef enum {
    BMP280_T_MODE_SKIP = 0x0,    /*skipped*/
    BMP280_T_MODE_1,            /*x1*/
    BMP280_T_MODE_2,            /*x2*/
    BMP280_T_MODE_3,            /*x4*/
    BMP280_T_MODE_4,            /*x8*/
    BMP280_T_MODE_5                /*x16*/
} BMP280_T_OVERSAMPLING;
 
typedef enum {
    BMP280_SLEEP_MODE = 0x0,
    BMP280_FORCED_MODE,
    BMP280_NORMAL_MODE = 0x3
} BMP280_WORK_MODE;
 
typedef enum {
    BMP280_P_MODE_SKIP = 0x0,    /*skipped*/
    BMP280_P_MODE_1,            /*x1*/
    BMP280_P_MODE_2,            /*x2*/
    BMP280_P_MODE_3,            /*x4*/
    BMP280_P_MODE_4,            /*x8*/
    BMP280_P_MODE_5                /*x16*/
} BMP280_P_OVERSAMPLING;
 
typedef enum {
    BMP280_FILTER_OFF = 0x0,    /*filter off*/
    BMP280_FILTER_MODE_1,        /*0.223*ODR  2*/
    BMP280_FILTER_MODE_2,        /*0.092*ODR  4*/
    BMP280_FILTER_MODE_3,        /*0.042*ODR  8*/
    BMP280_FILTER_MODE_4         /*0.021*ODR  16*/
} BMP280_FILTER_COEFFICIENT;
 
typedef enum {
    BMP280_T_SB1 = 0x0,        /*0.5ms*/
    BMP280_T_SB2,            /*62.5ms*/
    BMP280_T_SB3,            /*125ms*/
    BMP280_T_SB4,            /*250ms*/
    BMP280_T_SB5,            /*500ms*/
    BMP280_T_SB6,            /*1000ms*/
    BMP280_T_SB7,            /*2000ms*/
    BMP280_T_SB8,            /*4000ms*/
} BMP280_T_SB;

/* ------------------------------------------------------------------------------------------------
*                                           Type Definitions
* ------------------------------------------------------------------------------------------------
*/
typedef struct {
    u16 dig_T1;
    s16 dig_T2;
    s16 dig_T3;
    u16 dig_P1;
    s16 dig_P2;
    s16 dig_P3;
    s16 dig_P4;
    s16 dig_P5;
    s16 dig_P6;
    s16 dig_P7;
    s16 dig_P8;
    s16 dig_P9;
    s32 t_fine;
} Bmp280Calibration_t;

extern void sensorBmp280Convert(u8 *data, s32 *temp, u32 *press);
extern void bmp280_enable(u8 enable);
extern u8 bmp280_get_t_p(s32 *temp, u32 *pressure);
extern void bmp280_convert_tp(s32 utemp, s32 upress, s32 *temp, u32 *press);
extern int bmp280_init(void);
extern float bmp280_compensate_temperature_double(s32 adc_T);
extern float bmp280_compensate_pressure_double(s32 adc_P);
extern u8 bmp280_get_chip_id(void);

#endif
