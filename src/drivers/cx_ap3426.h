#ifndef CX_AP3426_H
#define CX_AP3426_H

#include "ql_type.h"

/* Current chip IIC config (reference iic_demo) */
#define AP3426_I2C_CHANNEL          0
#define AP3426_I2C_SLAVE_ADDR       0x1E

#define AP3426_I2C_SCL_PIN          57
#define AP3426_I2C_SCL_FUNC         2
#define AP3426_I2C_SDA_PIN          58
#define AP3426_I2C_SDA_FUNC         2

uint8_t AP3426_Init(void);
extern void test_ap3426_demo(void);
extern void AP3426_ReadData(unsigned short *ir, unsigned short *ps, unsigned short *als);
extern void cx_ap3426_power(int on);

#endif
