#ifndef BMA250E_H
#define BMA250E_H

#include "ql_type.h"

#define CHIP_ID_BMA250      0x3
#define CHIP_ID_BMA250E     0xF9
#define CHIP_ID_BMA255      0xFA
#define CHIP_ID_STK8BA58    0x87
#define CHIP_ID_STK8321     0x23

typedef enum{
    BMA250E_REG_CHIP_ID         = 0x0,
    BMA250E_REG_ACC_X_LSB       = 0x02,
    BMA250E_REG_ACC_X_MSB       = 0x03,
    BMA250E_REG_ACC_Y_LSB       = 0x04,
    BMA250E_REG_ACC_Y_MSB       = 0x05,
    BMA250E_REG_ACC_Z_LSB       = 0x06,
    BMA250E_REG_ACC_Z_MSB       = 0x07,
    BMA250E_REG_GRANGE          = 0x0F, // g Range
    BMA250E_REG_BWD             = 0x10, // Bandwidth
    BMA250E_REG_PM              = 0x11, // Power modes
    BMA250E_REG_PMU_LOW_POWER   = 0x12,
    BMA250E_REG_SCR             = 0x1E, // Special Control Register
    BMA250E_REG_RESET           = 0x14, // Soft reset register writing 0xB6 causes reset
    BMA250E_REG_ISR1            = 0x16, // Interrupt settings register 1
    BMA250E_REG_ISR2            = 0x17, // Interrupt settings register 2
    BMA250E_REG_IMR1            = 0x19, // Interrupt mapping register 1
    BMA250E_REG_IMR2            = 0x1A, // Interrupt mapping register 2
    BMA250E_REG_IMR3            = 0x1B, // Interrupt mapping register 3
    
    BMA250_INT_EN_0 = 0x16,        
    BMA250_INT_EN_1,         
    BMA250_INT_EN_2,        
    BMA250_INT_MAP_0,        
    BMA250_INT_MAP_1,        
    BMA250_INT_MAP_2,
    
    BMA250_INT_OUT_CTRL         = 0x20,
    BMA250_INT_RST_LATCH        = 0x21,
    BMA250_INT_0, 
    BMA250_INT_1,
    BMA250_INT_2,
    BMA250_INT_3, 
    BMA250_INT_4,
    BMA250_INT_5,
    BMA250_INT_6, 
    BMA250_INT_7,
    BMA250_INT_8,
    BMA250_INT_9,
    BMA250_REG_END,
    BMA250E_REG_STATE_READY     = 0x36
}BMA250E_REG_DEF;

enum{
    ACTIVED   = 0x01,         
    LOW_POWER = 0x02,
    SUSPEND   = 0x04 
};

enum{
    MODE_2G  =  0x03,
    MODE_4G  =  0x05,
    MODE_8G  =  0x08,
    MODE_16G =  0x0C
};
enum{
    TAP_QUIET_30MS,
    TAP_QUIET_20MS
};

enum{
    TAP_SHOCK_50MS,
    TAP_SHOCK_75MS
};

/////////////////////////////////////////////////////////////////////////////////////////////////////
// Used with register 0x0F (BMA250_REG_PMU_RANGE)
#define BMA250_RANGE_MASK               ((u8)(0x0F))  // Selection of accelerometer g-range: 
  #define BMA250_RANGE_2G               ((u8)(0x03))  // +/- 2G
  #define BMA250_RANGE_4G               ((u8)(0x05))  // +/- 4G
  #define BMA250_RANGE_8G               ((u8)(0x08))  // +/- 8G
  #define BMA250_RANGE_16G              ((u8)(0x0C))  // +/- 16G


/////////////////////////////////////////////////////////////////////////////////////////////////////
// Used with register 0x10 (BMA250_REG_PMU_BW)
#define BMA250_BANDWIDTH_MASK           ((u8)(0x1F))  // selection of the acceleration data filter bandwidth
  #define BMA250_BANDWIDTH_7P81         ((u8)(0x08))  //  7.81 Hz
  #define BMA250_BANDWIDTH_15P63        ((u8)(0x09))  //  15.63 Hz
  #define BMA250_BANDWIDTH_31P25        ((u8)(0x0A))  //  31.25 Hz
  #define BMA250_BANDWIDTH_62P5         ((u8)(0x0B))  //  62.5  Hz
  #define BMA250_BANDWIDTH_125          ((u8)(0x0C))  // 125    Hz
  #define BMA250_BANDWIDTH_250          ((u8)(0x0D))  // 250    Hz
  #define BMA250_BANDWIDTH_500          ((u8)(0x0E))  // 500    Hz
  #define BMA250_BANDWIDTH_1000         ((u8)(0x0F))  //1000    Hz


/////////////////////////////////////////////////////////////////////////////////////////////////////
// Used with register 0x11 (BMA250_REG_PMU_LPW)
#define BMA250_SLEEP_MODE_MASK               ((u8)(0xE0))   // selection of the acceleration data filter bandwidth
  #define BMA250_SLEEP_MODE_NORMAL           ((u8)(0x00))   // normal
  #define BMA250_SLEEP_MODE_DEEP_SUSPEND     ((u8)(0x20))   // deep suspend
  #define BMA250_SLEEP_MODE_LOW_POWER        ((u8)(0x40))   // low power
  #define BMA250_SLEEP_MODE_SUSPEND          ((u8)(0x80))   // suspend
#define BMA250_SLEEP_DURATION_MASK           ((u8)(0x1E))   // selection of the acceleration data filter bandwidth
  #define BMA250_SLEEP_DURATION_0P5          ((u8)(0x00))   // 0.5 ms
  #define BMA250_SLEEP_DURATION_1            ((u8)(0x0C))   // 1.0 ms
  #define BMA250_SLEEP_DURATION_2            ((u8)(0x0E))   // 2.0 ms
  #define BMA250_SLEEP_DURATION_4            ((u8)(0x10))   // 4.0 ms
  #define BMA250_SLEEP_DURATION_6            ((u8)(0x12))   // 6.0 ms
  #define BMA250_SLEEP_DURATION_10           ((u8)(0x14))   // 10 ms
  #define BMA250_SLEEP_DURATION_25           ((u8)(0x16))   // 25 ms
  #define BMA250_SLEEP_DURATION_50           ((u8)(0x18))   // 50 ms
  #define BMA250_SLEEP_DURATION_100          ((u8)(0x1A))   // 100 ms
  #define BMA250_SLEEP_DURATION_500          ((u8)(0x1C))   // 500 ms
  #define BMA250_SLEEP_DURATION_1000         ((u8)(0x1E))   // 1000 ms


/////////////////////////////////////////////////////////////////////////////////////////////////////
// Used with register 0x12 (BMA250_REG_PMU_LOW_POWER)
#define BMA250_LOW_POWER_MODE_FLAG               ((u8)(0x40))   // configuration for SUSPEND and LOW_POWER mode. 
#define BMA250_SLEEP_TIMER_MODE_FLAG             ((u8)(0x20))   // selection of the acceleration data filter bandwidth

/*===========================================================================
 *  Current chip IIC config (hardware IIC)
 *  Note: slave address is 7-bit format.
 ===========================================================================*/
#define BMA255_I2C_CHANNEL                        0
#define BMA255_I2C_SLAVE_ADDR                     0x18
/* #define BMA255_I2C_SLAVE_ADDR                  0x0F */  /* FOR STK8321 */

/* Select corresponding I2C channel, PIN, and function configuration based on hardware connection */
#define BMA255_I2C_SCL_PIN                        57
#define BMA255_I2C_SCL_FUNC                       2
#define BMA255_I2C_SDA_PIN                        58
#define BMA255_I2C_SDA_FUNC                       2

extern int bma250e_init(u16 silent_timeout,u16 silent_offset);
extern bool bma250e_getsleep(void);
extern bool bma250e_setsleep(bool sleep);
extern u8 bma250e_getrange(void);
extern void bma250e_setrange(u8 range);
extern s32 bma250e_get_accelera_data();
extern int bma250_change_high_th(int high_th);
extern int bma250_change_fall_speed(int g);
extern int bma250_change_fall_high(int high);
extern u8 bma250e_get_chip_id();

extern u8 bma250e_getint1status(void);

extern u8 bma250e_clearintstatus(void);
extern int bma250e_get_acceleration(s16 *gx, s16 *gy, s16 *gz);

extern u8 bma250e_reg_write(u8 reg, u8 data);
extern void bma250e_config(u16 silent_timeout,u16 silent_offset);

extern void bma250e_update_no_motion(u16 timeout_sec, u16 threshold_mg);
extern void bma250e_clear_flag(void);
#endif
