#include "ql_type.h"

#include "qosa_sys.h"
#include "qosa_iic.h"
#include "qosa_gpio.h"

#include <stdio.h>

#include "cx_ap3426.h"
#include "cx_uart.h"

#ifndef DEBUG_ENABLE
    #define DEBUG_ENABLE 1
#endif

#if DEBUG_ENABLE > 0
    #define APP_DEBUG(fmt, ...) mprintf("[AP3426][%s, %d] "fmt"\r\n", __FUNCTION__, __LINE__, ##__VA_ARGS__)
#else
    #define APP_DEBUG(FORMAT,...) 
#endif

#define IIC_CHANNO       AP3426_I2C_CHANNEL
#define IIC_ADDR_AP3426  AP3426_I2C_SLAVE_ADDR

#define SYS_CONFIG_ADDR         0x0

#define IR_DATA_LOW             0xA
#define IR_DATA_HIGH            0xB
#define ALS_DATA_LOW            0xC
#define ALS_DATA_HIGH           0xD
#define PS_DATA_LOW             0xE
#define PS_DATA_HIGH            0xF

#define SYS_SW_RESET            0x4
#define SYS_ALS_PS_IR_ACT       0x3

/*
 * Function: void AP3426_WriteOneByte(uint8_t reg, uint8_t data)
 * Parameters: reg - AP3426 register address, data - data to write
 * Return: none
 * Description: Write one byte to AP3426
 */
void AP3426_WriteOneByte(uint8_t reg, uint8_t data) {
    unsigned char wrtBuff[2];
    wrtBuff[0] = data;
    qosa_i2c_write((qosa_i2c_channel_e)IIC_CHANNO, IIC_ADDR_AP3426, reg, wrtBuff, 1);
    APP_DEBUG("< AP3426_WriteOneByte i2c value=0x%x >", data);
}

/*
 * Function: uint8_t AP3426_ReadOneByte(uint8_t reg)
 * Parameters: reg - AP3426 register address
 * Return: read data from AP3426
 * Description: Read one byte from AP3426
 */
uint8_t AP3426_ReadOneByte(uint8_t reg) {
    uint8_t read_data = 0;
    unsigned char rdBuff[2];
    qosa_i2c_read((qosa_i2c_channel_e)IIC_CHANNO, IIC_ADDR_AP3426, reg, rdBuff, 1);
    APP_DEBUG("< read i2c value= 0x%x >", rdBuff[0]); // Little endian
    read_data = rdBuff[0];
    return read_data;
}

/*
 * Function: uint8_t AP3426_Init(void)
 * Parameters: none
 * Return: 0 success, 1 failure
 * Description: Initialize AP3426
 */
uint8_t AP3426_Init(void) {
    uint8_t ret_value = 0;
    // int iRet;

    // // Configure I2C pin functions (SCL and SDA)
    // qosa_pin_set_func(AP3426_I2C_SCL_PIN, AP3426_I2C_SCL_FUNC);
    // qosa_pin_set_func(AP3426_I2C_SDA_PIN, AP3426_I2C_SDA_FUNC);

    // // Initialize I2C channel in standard mode
    // iRet = qosa_i2c_init((qosa_i2c_channel_e)IIC_CHANNO, QOSA_IIC_STANDARD_MODE);
    // if (iRet != QOSA_I2C_SUCCESS) {
    //     APP_DEBUG("AP3426 i2c init failed, ret=%d", iRet);
    //     return 1;
    // }

    AP3426_WriteOneByte(SYS_CONFIG_ADDR, SYS_SW_RESET); // System software reset
    qosa_task_sleep_ms(50);
    AP3426_WriteOneByte(SYS_CONFIG_ADDR, SYS_ALS_PS_IR_ACT); // Enable IR+PS+ALS function
    qosa_task_sleep_ms(50);
    ret_value = AP3426_ReadOneByte(SYS_CONFIG_ADDR); // Read configuration register value

    mprintf("[AP3426] I2C config register addr: 0x%x\r\n", SYS_CONFIG_ADDR);
    mprintf("[AP3426] I2C write value: 0x%x\r\n", SYS_ALS_PS_IR_ACT);
    mprintf("[AP3426] I2C read back value: 0x%x\r\n", ret_value);
    return 0;
}

/*
 * Function: void AP3426_Read_IR_Data(uint16_t *pIR)
 * Parameters: IR pointer
 * Return: none
 * Description: Read AP3426 IR (infrared) data
 * 
 * IR ADC channel data is represented as 10-bit data distributed across two registers.
 * The low byte provides the lower bits of the ADC value, and the high byte provides the upper bits.
 * When reading the low byte register, the high byte is stored until the next read cycle.
 * Therefore, after reading both low and high byte data registers, an additional read operation
 * on the high byte register is required to ensure accurate values.
 * 
 * This module includes ambient light sensor [ALS], proximity sensor [PS], and infrared LED ir
 */
void AP3426_Read_IR_Data(unsigned short *pIR) {
    unsigned short ir_l = 0, ir_h = 0;
    ir_l = AP3426_ReadOneByte(IR_DATA_LOW);
    ir_h = AP3426_ReadOneByte(IR_DATA_HIGH);
    *pIR = ((ir_h & 0x3) << 8) | (ir_l);
    if (ir_h & 0xc) {
        *pIR = 0;
    }
}

/*
 * Function: void AP3426_Read_PS_Data(uint16_t *pPS)
 * Parameters: PS pointer
 * Return: none
 * Description: Read AP3426 PS (proximity) data
 * 
 * PS ADC channel data is represented as 10-bit data distributed across two registers.
 * The low byte provides the lower bits of the ADC value, and the high byte provides the upper bits.
 * When reading the low byte register, the high byte is stored until the next read cycle.
 * Therefore, after reading both low and high byte data registers, an additional read operation
 * on the high byte register is required to ensure accurate values.
 * 
 * This module includes ambient light sensor [ALS], proximity sensor [PS], and infrared LED ir
 */
void AP3426_Read_PS_Data(unsigned short *pPS) {
    unsigned short ps_l = 0, ps_h = 0;
    ps_l = AP3426_ReadOneByte(PS_DATA_LOW);
    ps_h = AP3426_ReadOneByte(PS_DATA_HIGH);
    *pPS = ((ps_h & 0x3) << 8) | (ps_l);
    if (ps_h & 0xc) {
        *pPS = 0;
    }
}

/*
 * Function: void AP3426_Read_ALS_Data(uint16_t *pALS)
 * Parameters: ALS pointer
 * Return: none
 * Description: Read AP3426 ALS (ambient light) data
 * 
 * ALS ADC channel data is represented as 16-bit data distributed across two registers.
 * The low byte provides the lower bits of the ADC value, and the high byte provides the upper bits.
 * When reading the low byte register, the high byte is stored until the next read cycle.
 * Therefore, after reading both low and high byte data registers, an additional read operation
 * on the high byte register is required to ensure accurate values.
 * 
 * This module includes ambient light sensor [ALS], proximity sensor [PS], and infrared LED ir
 */
void AP3426_Read_ALS_Data(unsigned short *pALS) {
    unsigned short als_l = 0, als_h = 0;
    als_l = AP3426_ReadOneByte(ALS_DATA_LOW);
    als_h = AP3426_ReadOneByte(ALS_DATA_HIGH);
    *pALS = (als_h << 8) | (als_l);
}

/*
 * Function: void AP3426_ReadData(unsigned short *ir, unsigned short *ps, unsigned short *als)
 * Parameters: ir, ps, als pointers
 * Return: none
 * Description: Test reading AP3426 sensor data
 * 
 * This module includes ambient light sensor [ALS], proximity sensor [PS], and infrared LED ir
 */
void AP3426_ReadData(unsigned short *ir, unsigned short *ps, unsigned short *als) {
    AP3426_Read_IR_Data(ir);
    AP3426_Read_PS_Data(ps);
    AP3426_Read_ALS_Data(als);

    APP_DEBUG("AP3426 IR = 0x%x\r\n", *ir);
    APP_DEBUG("AP3426 PS = 0x%x\r\n", *ps);
    APP_DEBUG("AP3426 ALS = 0x%x\r\n", *als);
}

/*
 * Function: void AP3426_ReadDataTest(void)
 * Parameters: none
 * Return: none
 * Description: Test reading AP3426 sensor data
 */
void AP3426_ReadDataTest(void) {
    unsigned short ir = 0, ps = 0, als = 0;
    AP3426_Read_IR_Data(&ir);
    AP3426_Read_PS_Data(&ps);
    AP3426_Read_ALS_Data(&als);
    APP_DEBUG("\r\n");
    APP_DEBUG("AP3426 IR = 0x%x\r\n", ir);
    APP_DEBUG("AP3426 PS = 0x%x\r\n", ps);
    APP_DEBUG("AP3426 ALS = 0x%x\r\n", als);
}

/*
 * Function: void cx_ap3426_power(int on)
 * Parameters: on - 1 to power on (enable ALS/PS/IR), 0 to standby
 * Return: none
 * Description: AP3426 无独立供电 GPIO, 通过 I2C 写 SYS_CONFIG 软断电:
 *              on=0 写 0x0 关闭 ALS/PS/IR 使能进入最低功耗待机;
 *              on=1 写回 SYS_ALS_PS_IR_ACT 恢复工作。
 */
static int g_ap3426_standby = 0;

void cx_ap3426_power(int on) {
    if (on) {
        if (g_ap3426_standby) {
            AP3426_WriteOneByte(SYS_CONFIG_ADDR, SYS_ALS_PS_IR_ACT); // 恢复 ALS+PS+IR 使能
            qosa_task_sleep_ms(50);
            g_ap3426_standby = 0;
        }
        APP_DEBUG("AP3426 power ON");
    } else {
        if (!g_ap3426_standby) {
            AP3426_WriteOneByte(SYS_CONFIG_ADDR, 0x0); // 清除使能位, 进入 standby
            qosa_task_sleep_ms(50);
            g_ap3426_standby = 1;
        }
        APP_DEBUG("AP3426 power OFF(standby)");
    }
}

void test_ap3426_demo(void) {
    static int flag = 0;
    // On Windows, \n\r represents carriage return
    // If encoding errors occur during compilation, add --locale=english in
    // "Option for target" -> "C/C++" -> "Misc Controls"

    if (flag == 0) {
        // Initialize I2C
        // cx_ap3426_power(1);
        // Initialize AP3426
        AP3426_Init();
        flag = 1;
        qosa_task_sleep_ms(500);
    }
    AP3426_ReadDataTest(); // Read AP3426 data
}
