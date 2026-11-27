#include "qosa_sys.h"
#include "qosa_spi.h"
#include "qosa_gpio.h"
#include "qosa_def.h"
#include "qosa_log.h"
#include <string.h>
#include "cx_uart.h"
#include "w25n01gv.h"
#include "qosa_pinctrl.h"

/*
 * 文件名字虽然是 w25n01gv.c，但是实际上项目使用的是w25n02kv这款 SPI NAND Flash。
 * W25N02KV 是一款 SPI NAND Flash，提供了高达 2Gb 的存储容量。
 * 截至2026年4月27日的更新，目前已经确定有3个API可以正常使用，分别是W25_EraseBlock、W25_WriteData和W25_ReadData，这些API的实现都在w25n01gv.c文件中。
 * 其他API的实现可能存在问题，或者还没有进行测试验证。
 * 因此在cx_main.c中测试W25N01GV SPI NAND Flash的读写功能时，暂时只调用了这三个API来验证Flash是否正常工作。
 * 其他API的实现可能需要后续进行修复和完善。
 * 
 * W25N02KV以块（Block）为单位进行擦除，一共有2048个块，每个块的大小为128KB，每一个块有64个页（Page）。
 * 以页（Page）为单位进行读写，每页的大小为2048字节。
 * 可以看到程序里面涉及到2种地址，分别是PageAddr和BytesAddr。
 * PageAddr是以页为单位的地址，范围是0~65535（因为总共有65536页）
 * PageAddr[15:6]可以被认为是块地址
 * PageAddr[5:0]可以被认为是块内的页地址
 * 
 * 而BytesAddr表示每个页内的字节地址，范围是0~2047（因为每页有2048字节）。在进行读写操作时，需要同时指定PageAddr和BytesAddr来确定具体的读写位置。
 */


#ifndef DEBUG_ENABLE
    #define DEBUG_ENABLE 1
#endif

#if DEBUG_ENABLE > 0
    #define APP_DEBUG(fmt, ...) mprintf("[W25N01GV][%s, %d] "fmt"\r\n", __FUNCTION__, __LINE__, ##__VA_ARGS__)
#else
    #define APP_DEBUG(FORMAT,...) 
#endif

/* 逐页读写打印: 录音/上传时每页刷屏且串口阻塞拖慢循环, 默认关闭; 排查驱动时改为 1 */
#if 0
    #define PAGE_DEBUG(fmt, ...) mprintf("[W25N01GV][%s, %d] "fmt"\r\n", __FUNCTION__, __LINE__, ##__VA_ARGS__)
#else
    #define PAGE_DEBUG(FORMAT,...)
#endif

const qosa_uint32_t frameFormatList[] 
                    = {QOSA_SPI_CLK_CPOL0_CPHA0, QOSA_SPI_CLK_CPOL0_CPHA1, QOSA_SPI_CLK_CPOL1_CPHA0, QOSA_SPI_CLK_CPOL1_CPHA1};

#define W25_STATUS_OIP  (0x01)
#define W25_STATUS_EFAIL (0x04)
#define W25_STATUS_PFAIL (0x08)

static qosa_uint8_t g_w25_spi_inited = 0;
// static qosa_uint8_t g_w25_use_software_cs = 1;

// static void w25n01gv_cs_select(void);
// static void w25n01gv_cs_deselect(void);
static qosa_spi_clk_e w25n01gv_select_clock(qosa_uint32_t bitRate);
static bool w25n01gv_spi_open(uint32_t bitRate);
void W25_power_disable(void);

uint32_t w25n01gv_id;

static void delay_xms(uint8_t time)
{
    qosa_task_sleep_ms(time);
}

void w25n01gv_init(void)
{
    (void)W25_power_enble();
}

// static void w25n01gv_cs_select(void)
// {
//     if (g_w25_use_software_cs)
//     {
//         qosa_gpio_set_level(UNIR_EC800ZCNLC_SPI1_CS_GPIO_NUM, QOSA_GPIO_LEVEL_LOW);
//     }
// }

// static void w25n01gv_cs_deselect(void)
// {
//     if (g_w25_use_software_cs)
//     {
//         qosa_gpio_set_level(UNIR_EC800ZCNLC_SPI1_CS_GPIO_NUM, QOSA_GPIO_LEVEL_HIGH);
//     }
// }

static qosa_spi_clk_e w25n01gv_select_clock(qosa_uint32_t bitRate)
{
    if (bitRate <= 812500U)
    {
        return QOSA_SPI_CLK_812_5KHZ;
    }
    if (bitRate <= 1625000U)
    {
        return QOSA_SPI_CLK_1_625MHZ;
    }
    if (bitRate <= 3250000U)
    {
        return QOSA_SPI_CLK_3_25MHZ;
    }
    if (bitRate <= 6500000U)
    {
        return QOSA_SPI_CLK_6_5MHZ;
    }
    if (bitRate <= 13000000U)
    {
        return QOSA_SPI_CLK_13MHZ;
    }
    if (bitRate <= 26000000U)
    {
        return QOSA_SPI_CLK_26MHZ;
    }
    return QOSA_SPI_CLK_52MHZ;
}
/*******************************************************************************
* @fn          extFlashSelect
*
* @brief       Select the external flash on the SensorTag
*
* @param       none
*
* @return      none
*/

static void spi_cs_select(void)
{
    // w25n01gv_cs_select();
    qosa_gpio_set_level(UNIR_EC800ZCNLC_SPI1_CS_GPIO_NUM, QOSA_GPIO_LEVEL_LOW);
}

/*******************************************************************************
* @fn          extFlashDeselect
*
* @brief       Deselect the external flash on the SensorTag
*
* @param       none
*
* @return      none
*/
static void spi_cs_deselect(void)
{
    // w25n01gv_cs_deselect();
    qosa_gpio_set_level(UNIR_EC800ZCNLC_SPI1_CS_GPIO_NUM, QOSA_GPIO_LEVEL_HIGH);
}

void W25_power_up(void)
{
    qosa_gpio_set_level(UNIR_EC800ZCNLC_SPI1_RST_GPIO_NUM, QOSA_GPIO_LEVEL_HIGH);
}


void W25_power_down(void)
{
    qosa_gpio_set_level(UNIR_EC800ZCNLC_SPI1_RST_GPIO_NUM, QOSA_GPIO_LEVEL_LOW);
}

/*******************************************************************************
* @fn          Spi_open
*
* @brief       Open the RTOS SPI driver
*
* @param       bitRate - transfer speed in bits/sec,The bit rates are supported to 2 MHz and higher
*
* @return      true if success
*/
static bool w25n01gv_spi_open(uint32_t bitRate)
{
    qosa_spi_clk_e clk = w25n01gv_select_clock(bitRate);

    if (g_w25_spi_inited)
    {
        return true;
    }

    // if (qosa_spi_init(UNIR_TEST_SPI_PORT, QOSA_SPI_TRANSMIT_POLLING, clk) != QOSA_SPI_SUCCESS)
    // {
    //     return false;
    // }

    if(qosa_spi_init(UNIR_TEST_SPI_PORT, QOSA_SPI_TRANSMIT_POLLING, clk) != QOSA_SPI_SUCCESS)
    {
        return false;
    }

    g_w25_spi_inited = 1;
    return true;
}
/*******************************************************************************
* @fn          Spi_close
*
* @brief       Close the RTOS SPI driver
*
* @return      none
*/
static void Spi_close(void)
{
    if (g_w25_spi_inited)
    {
        qosa_spi_deinit(UNIR_TEST_SPI_PORT);
        g_w25_spi_inited = 0;
    }
}

/*******************************************************************************
*
*   SPI interface
*
*******************************************************************************/

/*******************************************************************************
* @fn          Spi_write
*
* @brief       Write to an SPI device
*
* @param       buf - pointer to data buffer
* @param       len - number of bytes to write
*
* @return      '0' if success, -1 if failed
*/
static int Spi_write(uint8_t *buf, size_t len) {
    if (!g_w25_spi_inited || buf == NULL || len == 0) {
        return -1;
    }

    uint8_t dummy_rx[64] = {0};
    size_t sent = 0;

    while (sent < len) {
        size_t chunk = (len - sent > sizeof(dummy_rx)) ? sizeof(dummy_rx) : (len - sent);

        if (qosa_spi_write_read(UNIR_TEST_SPI_PORT, dummy_rx, &buf[sent], (qosa_uint32_t)chunk) != QOSA_SPI_SUCCESS) {
            return -1;
        }

        sent += chunk;
    }

    return 0;
}


/*******************************************************************************
* @fn          Spi_read
*
* @brief       Read from an SPI device
*
* @param       buf - pointer to data buffer
* @param       len - number of bytes to write
*
* @return      '0' if success, -1 if failed
*/
// static int Spi_read(uint8_t *buf, size_t len) {
//     if (!g_w25_spi_inited || buf == NULL || len == 0)
//     {
//         return -1;
//     }

//     uint8_t dummy_tx[64];
//     size_t recved = 0;

//     (void)memset(dummy_tx, 0xFF, sizeof(dummy_tx));

//     while (recved < len) {
//         size_t chunk = (len - recved > sizeof(dummy_tx)) ? sizeof(dummy_tx) : (len - recved);

//         if (qosa_spi_write_read(UNIR_TEST_SPI_PORT, buf + recved, dummy_tx, (qosa_uint32_t)chunk) != QOSA_SPI_SUCCESS) {
//             return -1;
//         }

//         recved += chunk;
//     }

//     return 0;
// }

void w25n01gv_close(void)
{
    W25_power_disable();
}


static bool w25n01gv_spi_dummy_read(size_t offset, size_t length, uint8_t *buf)
{
    uint8_t tx[8] = {0};
    uint8_t rx[8] = {0};

    if (buf == NULL || length == 0 || (length + 1U) > sizeof(tx))
    {
        return false;
    }

    tx[0] = (uint8_t)offset;
    // w25n01gv_cs_select();
    spi_cs_select();
    if (qosa_spi_write_read(UNIR_TEST_SPI_PORT, rx, tx, (qosa_uint32_t)(length + length % 2)) != QOSA_SPI_SUCCESS)
    {
        // w25n01gv_cs_deselect();
        spi_cs_deselect();
        return false;
    }

    mprintf("[W25N01GV][%s,%d] tx:[", __FILE__, __LINE__);
    for(size_t i = 0; i < 8; i++)
        mprintf("0x%x ",tx[i]);
    mprintf("]\r\n");

    mprintf("[W25N01GV][%s,%d] rx:[", __FILE__, __LINE__);
    for(size_t i = 0; i < 8; i++)
        mprintf("0x%x ",rx[i]);
    mprintf("]\r\n");


    memcpy(buf, &rx[1], length);
    // w25n01gv_cs_deselect();
    spi_cs_deselect();
    return true;
}

/* See ExtFlash.h file for description */
//static bool w25n01gv_spi_FIFO_read(size_t offset, size_t length, uint8_t *buf)
//{
//    uint8_t wbuf[16];
//    uint8_t rbuf[16];
//    int i;

    /* SPI is driven with very low frequency (1MHz < 33MHz fR spec)
    * in this temporary implementation.
    * and hence it is not necessary to use fast read. */
//    wbuf[0] = offset;
//    wbuf[1] = 0;

//    spi_cs_select();
//    if (Spi_write(wbuf, 1))
//    {
        /* failure */
//        spi_cs_deselect();
//        return 1;
//    }
//    if (Spi_read(rbuf, 6))
//    {
        /* failure */
//        spi_cs_deselect();
//        return 1;
//    }

//    spi_cs_deselect();
//    for(i = 0; i < 6;i++)
//      buf[i] = rbuf[i];

//    return 0;
//}

/* See ExtFlash.h file for description */
/*length <= 8*/
/*static bool w25n01gv_spi_write(size_t offset, size_t length, uint8_t *buf)
{*/
    /* Wait till previous erase/program operation completes */
    /*uint16_t i;
    uint8_t wbuf[9];
    wbuf[0] = offset;
    for(i=0;i<length;i++)
    {
    	wbuf[i+1] = buf[i];
    }

    spi_cs_select();
    if (Spi_write(wbuf, length+1))
    {*/
        /* failure */
        /*spi_cs_deselect();
        return false;
    }
    spi_cs_deselect();

    return true;
}*/

/* See ExtFlash.h file for description */
/*length <= 8*/
/*static bool w25n01gv_spi_dummy_write(size_t offset, size_t length, uint8_t *buf)
{*/
    /* Wait till previous erase/program operation completes */
    /*uint16_t i;  
    uint8_t wbuf[10];
    wbuf[0] = offset;
    wbuf[1] = 0;

    for(i=0;i<length;i++)
    {
    	wbuf[i+2] = buf[i];
    }
    spi_cs_select();
    if (Spi_write(wbuf, length+2))
    {*/
        /* failure */
        /*spi_cs_deselect();
        return false;
    }
    spi_cs_deselect();

    return true;
}*/
bool w25n01gv_write_reg(uint8_t reg,uint8_t data)
{
    uint8_t wbuf[3] = {0};
    wbuf[0] = W25X_WriteStatusRegister;
    wbuf[1] = reg;
    wbuf[2] = data;
    // w25n01gv_cs_select();
    spi_cs_select();
    if (Spi_write(wbuf,3))
    {
        /* failure */
        // w25n01gv_cs_deselect();
        spi_cs_deselect();
        return false;
    }
    // w25n01gv_cs_deselect();
    spi_cs_deselect();
    return true;
}
uint8_t w25n01gv_read_reg(uint8_t reg)
{
    uint8_t tx[3] = {W25X_ReadStatusRegister, reg, 0x00};
    uint8_t rx[3] = {0};

    // w25n01gv_cs_select();
    spi_cs_select();
    if (qosa_spi_write_read(UNIR_TEST_SPI_PORT, rx, tx, sizeof(tx)) != QOSA_SPI_SUCCESS)
    {
        // w25n01gv_cs_deselect();
        spi_cs_deselect();
        return 1;
    }
    // w25n01gv_cs_deselect()
    spi_cs_deselect();
    return rx[2];
}

bool W25_power_enble(void)
{
    bool f;
    qosa_uint32_t mode = QOSA_SPI_MODE_MASTER;
    qosa_uint32_t frame = QOSA_SPI_CLK_CPOL1_CPHA1;
    qosa_uint32_t nss = QOSA_SPI_NSS_MASTER_SOFTWARE;
    // qosa_uint32_t order = QOSA_SPI_MSB_FIRST;
    qosa_uint32_t width = QOSA_SPI_WIDTH_1_BYTES;

    qosa_pin_set_func(UNIR_EC800ZCNLC_SPI1_MOSI_PIN, UNIR_EC800ZCNLC_SPI1_MOSI_PIN_FUNC);
    qosa_pin_set_func(UNIR_EC800ZCNLC_SPI1_MISO_PIN, UNIR_EC800ZCNLC_SPI1_MISO_PIN_FUNC);
    qosa_pin_set_func(UNIR_EC800ZCNLC_SPI1_CLK_PIN, UNIR_EC800ZCNLC_SPI1_CLK_PIN_FUNC);
    qosa_pin_set_func(UNIR_EC800ZCNLC_SPI1_CS_PIN, UNIR_EC800ZCNLC_SPI1_CS_PIN_FUNC);
    qosa_pin_set_func(UNIR_EC800ZCNLC_SPI1_RST_PIN, UNIR_EC800ZCNLC_SPI1_RST_PIN_FUNC);

    qosa_gpio_init(UNIR_EC800ZCNLC_SPI1_CS_GPIO_NUM, QOSA_GPIO_DIRECTION_OUTPUT, QOSA_GPIO_PULL_UP, QOSA_GPIO_LEVEL_HIGH);
    qosa_gpio_init(UNIR_EC800ZCNLC_SPI1_RST_GPIO_NUM, QOSA_GPIO_DIRECTION_OUTPUT, QOSA_GPIO_PULL_UP, QOSA_GPIO_LEVEL_HIGH);
    // w25n01gv_cs_deselect();
    spi_cs_deselect();

    qosa_gpio_set_level(UNIR_EC800ZCNLC_SPI1_RST_GPIO_NUM, QOSA_GPIO_LEVEL_HIGH);
    qosa_task_sleep_ms(1);
    qosa_gpio_set_level(UNIR_EC800ZCNLC_SPI1_RST_GPIO_NUM, QOSA_GPIO_LEVEL_LOW);
    qosa_task_sleep_ms(2);
    qosa_gpio_set_level(UNIR_EC800ZCNLC_SPI1_RST_GPIO_NUM, QOSA_GPIO_LEVEL_HIGH);
    qosa_task_sleep_ms(5);

    f = w25n01gv_spi_open(13000000U);
    if (!f)
    {
        return false;
    }

    qosa_spi_ioctl(UNIR_TEST_SPI_PORT, QOSA_SPI_IOCTL_SET_MODE, (void *)&mode);
    qosa_spi_ioctl(UNIR_TEST_SPI_PORT, QOSA_SPI_IOCTL_SET_CLK_POLARITY_PHASE, (void *)&frame);
    qosa_spi_ioctl(UNIR_TEST_SPI_PORT, QOSA_SPI_IOCTL_SET_NSS_MODE, (void *)&nss);
    // qosa_spi_ioctl(UNIR_TEST_SPI_PORT, QOSA_SPI_IOCTL_SET_BIT_ORDER, (void *)&order);
    qosa_spi_ioctl(UNIR_TEST_SPI_PORT, QOSA_SPI_IOCTL_SET_DATA_WIDTH, (void *)&width);

    W25_power_up();
    qosa_task_sleep_ms(5);
    // (void)w25n01gv_write_reg(W25X_ProtectionRegister, 0x00);
    W25_ReadID();
    return f;
} 

void W25_power_disable(void)
{
    // w25n01gv_cs_deselect();
    spi_cs_deselect();
    Spi_close();
    W25_power_down();
}
/*???W25N01GV��?ID (0xAA21,???��?????W25N01GV) */
int W25_ReadID(void)
{
    uint32_t temp = 0;
    uint8_t rbuf[8] = {0};

	(void)w25n01gv_spi_dummy_read(W25X_JedecDeviceID,6,rbuf);               //
	temp = (rbuf[1] << 16 | rbuf[2] << 8 | rbuf[3]) & 0xffffff;
    mprintf("[W25N01GV][%s, %d] flash id: %02x %02x %02x\r\n",(char*)__FUNCTION__,__LINE__, rbuf[1], rbuf[2], rbuf[3]);
	/*if(temp != 0xEFAA21)
		(void)w25n01gv_spi_dummy_read(W25X_JedecDeviceID,3,rbuf);*/
    return (int)temp;
}

	
static bool W25_Write_Enable(void)
{
    uint8_t wbuf[1];
    wbuf[0] = W25X_WriteEnbleLatch;
    spi_cs_select();
    if (Spi_write(wbuf,1))
    {
        /* failure */
        spi_cs_deselect();
        return false;
    }
    spi_cs_deselect();
    return true;	
}

static bool W25_Write_Disable(void)
{
    uint8_t wbuf[1];
    wbuf[0] = W25X_WriteDisbleLatch;
    spi_cs_select();
    if (Spi_write(wbuf,1))
    {
        /* failure */
        spi_cs_deselect();
        return false;
    }
    spi_cs_deselect();
    return true;
}

static void W25_Wait_Busy(void)
{
    qosa_uint32_t timeout_ms = 3000;
    uint8_t status = 0;

    while (timeout_ms--)
    {
        status = w25n01gv_read_reg(W25X_StatusRegister);
        if ((status & W25_STATUS_OIP) == 0)
        {
            return;
        }
        qosa_task_sleep_ms(1);
    }

    APP_DEBUG("wait busy timeout, status=0x%02x", status);
}

static bool W25_Check_Last_Op_Status(void)
{
    uint8_t status = w25n01gv_read_reg(W25X_StatusRegister);

    if ((status & (W25_STATUS_EFAIL | W25_STATUS_PFAIL)) != 0)
    {
        APP_DEBUG("operation fail, status=0x%02x", status);
        return false;
    }

    return true;
}

/*??????��??buf??????*/
bool W25_WriteBuff(uint16_t CA_add,uint8_t *pBuffer,uint16_t NumByteToWrite)
{
    uint8_t wbuf[3] = {0};

    if (pBuffer == NULL || NumByteToWrite == 0 || NumByteToWrite > PAGE_SIZE || ((uint32_t)CA_add + NumByteToWrite) > PAGE_SIZE)
    {
        return false;
    }
                             
    wbuf[0] = W25X_PageProgram;
    wbuf[1] = ((uint8_t)((CA_add >> 8) & 0x07));							//????16bit??? 
    wbuf[2] = ((uint8_t)CA_add & 0xFF);

    //for(i = 0; i < NumByteToWrite; i++){
    //	wbuf[i+3] = pBuffer[i];                   //???��??  
    //}
    spi_cs_select();
    if (Spi_write(wbuf,3))
    {
        /* failure */
        spi_cs_deselect();
        return false;
    }
    if (Spi_write(pBuffer,NumByteToWrite))
    {
        /* failure */
        spi_cs_deselect();
        return false;
    }
    spi_cs_deselect();
    return true;
}

/*??????��??flash???*/
bool W25_WriteData(uint8_t* pBuffer,uint16_t BytesAddr, uint16_t PageAddr,uint16_t NumByteToWrite)
{ 
    uint8_t *wbuf = NULL;
    uint8_t *txbuf = NULL;
    uint8_t *rxbuf = NULL;
    uint32_t txlen = 0;

    if (pBuffer == NULL || NumByteToWrite == 0 || NumByteToWrite > PAGE_SIZE || ((uint32_t)BytesAddr + NumByteToWrite) > PAGE_SIZE)
    {
        return false;
    }

    if (!W25_Write_Enable())
    {
        return false;
    }

    txlen = (uint32_t)NumByteToWrite + 3U;
    txbuf = (uint8_t *)qosa_malloc(txlen * sizeof(uint8_t));
    rxbuf = (uint8_t *)qosa_malloc(txlen * sizeof(uint8_t));
    wbuf = (uint8_t *)qosa_malloc(4 * sizeof(uint8_t));
    if (txbuf == NULL || rxbuf == NULL || wbuf == NULL) {
        if (txbuf != NULL) qosa_free(txbuf);
        if (rxbuf != NULL) qosa_free(rxbuf);
        if (wbuf != NULL) qosa_free(wbuf);
        (void)W25_Write_Disable();
        return false;
    }

    txbuf[0] = W25X_PageProgram;
    txbuf[1] = (uint8_t)((BytesAddr >> 8) & 0x07);
    txbuf[2] = (uint8_t)(BytesAddr & 0xFF);
    memcpy(&txbuf[3], pBuffer, NumByteToWrite);

    spi_cs_select();
    if (qosa_spi_write_read(UNIR_TEST_SPI_PORT, rxbuf, txbuf, txlen) != QOSA_SPI_SUCCESS) {
        spi_cs_deselect();
        qosa_free(txbuf); qosa_free(rxbuf); qosa_free(wbuf);
        (void)W25_Write_Disable();
        return false;
    }
    spi_cs_deselect();

    delay_xms(20);

    wbuf[0] = W25X_ProgramExecute;		
    wbuf[1] = 0;																							//8-bit dummy clocks
    wbuf[2] = (uint8_t)((PageAddr >> 8) & 0xFF);
    wbuf[3] = (uint8_t)(PageAddr & 0xFF);

    spi_cs_select();
    /* 0x10 Program Execute 仅需 4 字节 (opcode+1dummy+2addr), 不能复用数据段的 txlen */
    if (qosa_spi_write_read(UNIR_TEST_SPI_PORT, rxbuf, wbuf, 4) != QOSA_SPI_SUCCESS) {
        spi_cs_deselect();
        (void)W25_Write_Disable();
        qosa_free(txbuf); qosa_free(rxbuf); qosa_free(wbuf);
        return false;
    }
    spi_cs_deselect();

    W25_Wait_Busy();
    if (!W25_Check_Last_Op_Status()) {
        (void)W25_Write_Disable();
        qosa_free(txbuf); qosa_free(rxbuf); qosa_free(wbuf);
        return false;
    }

    qosa_free(txbuf); qosa_free(rxbuf); qosa_free(wbuf);

    (void)W25_Write_Disable();
    PAGE_DEBUG("write data to page %u, bytes addr %u, num bytes %u", PageAddr, BytesAddr, NumByteToWrite);
    delay_xms(20);
    return true;
} 

/*????????????????????????*/
bool W25_ReadBuff(uint16_t PageAddr)
{
    /* 13H Page Data Read: 0x13 + 1字节(8 dummy clocks) + 2字节行地址, 共 4 字节
       与 0x10 Program Execute 格式对称 (本芯片 ID=EF AA 22, dummy 为 8clk) */
    uint8_t wbuf[4] = {0};
    wbuf[0] = W25X_PageDataRead;
    wbuf[1] = 0x00;                                   /* 8-bit dummy */
    wbuf[2] = (uint8_t)((PageAddr >> 8) & 0xFF);      /* RA15-RA8 */
    wbuf[3] = (uint8_t)(PageAddr & 0xFF);             /* RA7-RA0 */

    PAGE_DEBUG("load page %u, tx:[0x%02x 0x%02x 0x%02x 0x%02x]",
              PageAddr, wbuf[0], wbuf[1], wbuf[2], wbuf[3]);

    spi_cs_select();
    if (Spi_write(wbuf,4))
    {
        /* failure */
        spi_cs_deselect();
        return false;
    }
    spi_cs_deselect();
    W25_Wait_Busy();
    return true;	
}

/*????????????��??????*/
bool W25_ReadData(uint8_t* pBuffer,uint16_t BytesAddr, uint16_t PageAddr,uint16_t NumByteToRead)
{
    // uint8_t wbuf[4] = {0};
    uint8_t *wbuf = NULL;
    uint8_t *rbuf = NULL;
    uint32_t read_len = 0;

    if (pBuffer == NULL || NumByteToRead == 0 || NumByteToRead > PAGE_SIZE || ((uint32_t)BytesAddr + NumByteToRead) > PAGE_SIZE) {
        return false;
    }

    read_len = (uint32_t)NumByteToRead + 4U;

    if (!W25_ReadBuff(PageAddr)) {
        return false;
    }

    rbuf = (uint8_t*)qosa_malloc(read_len * sizeof(uint8_t));
    wbuf = (uint8_t*)qosa_malloc(read_len * sizeof(uint8_t));
    if (rbuf == NULL || wbuf == NULL) {
        if (rbuf != NULL) qosa_free(rbuf);
        if (wbuf != NULL) qosa_free(wbuf);
        return false;
    }

    delay_xms(20);

    wbuf[0] = W25X_ReadData;                            //????????????????????0x03h??
    wbuf[1] = ((uint8_t)((BytesAddr >> 8) & 0x07));     //????16bit??? 
    wbuf[2] = ((uint8_t)BytesAddr & 0xFF);
    wbuf[3] = 0;                                        //8-bit dummy clocks
    spi_cs_select();
    if (qosa_spi_write_read(UNIR_TEST_SPI_PORT, rbuf, wbuf, read_len) != QOSA_SPI_SUCCESS) {
        spi_cs_deselect();
        qosa_free(rbuf); qosa_free(wbuf);
        return false;
    }
    memcpy(pBuffer, rbuf + 4, NumByteToRead);
    qosa_free(rbuf); qosa_free(wbuf);
    // if(Spi_write(wbuf, 4))
    // {
    //     /* failure */
    //     spi_cs_deselect();
    //     return false;
    // }
    // if(Spi_read(pBuffer,NumByteToRead))
    // {
    //     spi_cs_deselect();
    //     return false;
    // }
    spi_cs_deselect();
    PAGE_DEBUG("read data from page %u, bytes addr %u, num bytes %u", PageAddr, BytesAddr, NumByteToRead);
    delay_xms(20);
    return true;
}

/*????????128KB??*/
bool W25_EraseBlock(uint16_t PageAddr)
{
    uint8_t wbuf[4] = {0};
	
    if (!W25_Write_Enable())
    {
        return false;
    }
	delay_xms(20);
	
    wbuf[0] = W25X_BlockEarse;
    wbuf[1] = 0;
    wbuf[2] = (uint8_t)((PageAddr >> 8) & 0xff);
    wbuf[3] = (uint8_t)(PageAddr & 0xfF);
	spi_cs_select();
    if (Spi_write(wbuf,4))
    {
      /* failure */
      spi_cs_deselect();
      (void)W25_Write_Disable();
      return false;
    }
    spi_cs_deselect();
	W25_Wait_Busy();
    delay_xms(20);
    if (!W25_Check_Last_Op_Status())
    {
        (void)W25_Write_Disable();
        return false;
    }
    (void)W25_Write_Disable();	
	return true;
}

void w25n01gv_test(void)
{
    /* 【Flash 余量紧张】W25N01GV 读写已于 2026-10-26 验证通过, 测试体暂时屏蔽;
       需复测时将下方 #if 0 改为 #if 1 即可恢复 */
#if 0
    uint8_t wbuf[64];
    uint8_t rbuf[64] = {0};
    uint8_t id_buf[3] = {0};
    uint8_t status = 0;

    for (uint16_t i = 0; i < 64; i++)
    {
        wbuf[i] = 0x71;
    }

    id_buf[0] = (uint8_t)((W25_ReadID() >> 16) & 0xFF);
    id_buf[1] = (uint8_t)((W25_ReadID() >> 8) & 0xFF);
    id_buf[2] = (uint8_t)(W25_ReadID() & 0xFF);
    APP_DEBUG("test: read id = 0x%02x 0x%02x 0x%02x", id_buf[0], id_buf[1], id_buf[2]);

    (void)w25n01gv_read_reg(W25X_ProtectionRegister);
    (void)w25n01gv_write_reg(W25X_ProtectionRegister,0);
    status = w25n01gv_read_reg(W25X_ProtectionRegister);
    APP_DEBUG("test: protect reg = 0x%02x", status);

    (void)W25_ReadData(rbuf,0,32, 64);
    APP_DEBUG("test: read data[0..15] = 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x",
              rbuf[0], rbuf[1], rbuf[2], rbuf[3], rbuf[4], rbuf[5], rbuf[6], rbuf[7],
              rbuf[8], rbuf[9], rbuf[10], rbuf[11], rbuf[12], rbuf[13], rbuf[14], rbuf[15]);

    (void)W25_EraseBlock(32);
    status = w25n01gv_read_reg(W25X_StatusRegister);
    APP_DEBUG("test: status after erase = 0x%02x", status);

    (void)W25_ReadData(rbuf,0,32, 64);
    APP_DEBUG("test: read back[0..15] = 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x",
              rbuf[0], rbuf[1], rbuf[2], rbuf[3], rbuf[4], rbuf[5], rbuf[6], rbuf[7],
              rbuf[8], rbuf[9], rbuf[10], rbuf[11], rbuf[12], rbuf[13], rbuf[14], rbuf[15]);

    (void)W25_WriteData(wbuf,0,32,64);
    status = w25n01gv_read_reg(W25X_StatusRegister);
    APP_DEBUG("test: status after write = 0x%02x", status);

    (void)W25_ReadData(rbuf,0,32, 64);
    APP_DEBUG("test: final read[0..15] = 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x",
              rbuf[0], rbuf[1], rbuf[2], rbuf[3], rbuf[4], rbuf[5], rbuf[6], rbuf[7],
              rbuf[8], rbuf[9], rbuf[10], rbuf[11], rbuf[12], rbuf[13], rbuf[14], rbuf[15]);
#endif
}