/*
 * 目前已经在qos_applications/apps/cx_tracker_app/CMakeLists.txt中移除了这个文件：
 * ```
 * list(REMOVE_ITEM CORE_SRC ${CMAKE_CURRENT_SOURCE_DIR}/user/cx_spinand.c)
 * ```
 * 也就是说这个文件不会被编译进最终的固件中。以下是这个文件的内容，仅供参考。
 */
#include "qosa_sys.h"
#include "qosa_spi.h"
#include "qosa_gpio.h"
#include "qosa_def.h"
#include "qosa_log.h"
#include <string.h>
#include "cx_uart.h"
#include "cx_spinand.h"

#ifndef DEBUG_ENABLE
    #define DEBUG_ENABLE 1
#endif

#if DEBUG_ENABLE > 0
    #define APP_DEBUG(fmt, ...) mprintf("[SPI_NAND][%s, %d] "fmt"\r\n", __FUNCTION__, __LINE__, ##__VA_ARGS__)
#else
    #define APP_DEBUG(FORMAT,...) 
#endif

static qosa_uint8_t g_spinand_use_sw_cs = 1;

static void cx_spinand_cs_low(void)
{
    if (g_spinand_use_sw_cs)
    {
        qosa_gpio_set_level(UNIR_EC800ZCNLC_SPI1_CS_GPIO_NUM, QOSA_GPIO_LEVEL_LOW);
    }
}

static void cx_spinand_cs_high(void)
{
    if (g_spinand_use_sw_cs)
    {
        qosa_gpio_set_level(UNIR_EC800ZCNLC_SPI1_CS_GPIO_NUM, QOSA_GPIO_LEVEL_HIGH);
    }
}

static qosa_int32_t cx_spinand_write_enable(void)
{
    qosa_uint8_t cmd = CX_SPINAND_CMD_WRITE_ENABLE;
    APP_DEBUG("write enable");
    cx_spinand_cs_low();
    if (qosa_spi_write(UNIR_TEST_SPI_PORT, &cmd, 1) != QOSA_SPI_SUCCESS)
    {
        cx_spinand_cs_high();
        APP_DEBUG("write enable failed");
        return CX_SPINAND_ERR_SPI;
    }
    cx_spinand_cs_high();
    return CX_SPINAND_OK;
}

qosa_int32_t cx_spinand_get_feature(qosa_uint8_t addr, qosa_uint8_t *val)
{
    qosa_uint8_t tx[3] = {CX_SPINAND_CMD_GET_FEATURE, addr, 0x00};
    qosa_uint8_t rx[3] = {0};

    if (val == QOSA_NULL)
    {
        APP_DEBUG("get feature null param");
        return CX_SPINAND_ERR_PARAM;
    }

    cx_spinand_cs_low();
    if (qosa_spi_write_read(UNIR_TEST_SPI_PORT, rx, tx, sizeof(tx)) != QOSA_SPI_SUCCESS)
    {
        cx_spinand_cs_high();
        APP_DEBUG("get feature 0x%02x failed", addr);
        return CX_SPINAND_ERR_SPI;
    }
    cx_spinand_cs_high();

    *val = rx[2];
    APP_DEBUG("get feature 0x%02x = 0x%02x", addr, *val);
    return CX_SPINAND_OK;
}

qosa_int32_t cx_spinand_set_feature(qosa_uint8_t addr, qosa_uint8_t val)
{
    qosa_uint8_t tx[3] = {CX_SPINAND_CMD_SET_FEATURE, addr, val};

    APP_DEBUG("set feature 0x%02x = 0x%02x", addr, val);
    cx_spinand_cs_low();
    if (qosa_spi_write(UNIR_TEST_SPI_PORT, tx, sizeof(tx)) != QOSA_SPI_SUCCESS)
    {
        cx_spinand_cs_high();
        APP_DEBUG("set feature 0x%02x failed", addr);
        return CX_SPINAND_ERR_SPI;
    }
    cx_spinand_cs_high();
    return CX_SPINAND_OK;
}

qosa_int32_t cx_spinand_wait_ready(qosa_uint32_t timeout_ms, qosa_uint8_t *status)
{
    qosa_uint32_t elapsed = 0;
    qosa_uint8_t  st = 0;
    qosa_int32_t  ret = CX_SPINAND_OK;

    while (1)
    {
        ret = cx_spinand_get_feature(CX_SPINAND_REG_STATUS, &st);
        if (ret != CX_SPINAND_OK)
        {
            return ret;
        }

        if ((st & CX_SPINAND_STATUS_OIP) == 0)
        {
            if (status != QOSA_NULL)
            {
                *status = st;
            }
            APP_DEBUG("spinand: ready, status=0x%02x", st);
            return CX_SPINAND_OK;
        }

        if (elapsed >= timeout_ms)
        {
            APP_DEBUG("spinand: wait ready timeout, status=0x%02x", st);
            return CX_SPINAND_ERR_TIMEOUT;
        }

        qosa_task_sleep_ms(1);
        elapsed += 1;
    }
}

qosa_int32_t cx_spinand_reset(void)
{
    qosa_uint8_t cmd = CX_SPINAND_CMD_RESET;
    APP_DEBUG("spinand: reset");
    cx_spinand_cs_low();
    if (qosa_spi_write(UNIR_TEST_SPI_PORT, &cmd, 1) != QOSA_SPI_SUCCESS)
    {
        cx_spinand_cs_high();
        APP_DEBUG("spinand: reset failed");
        return CX_SPINAND_ERR_SPI;
    }
    cx_spinand_cs_high();
    return cx_spinand_wait_ready(500, QOSA_NULL);
}

qosa_int32_t cx_spinand_read_id(qosa_uint8_t *mid, qosa_uint8_t *did1, qosa_uint8_t *did2)
{
    qosa_uint8_t tx[4] = {CX_SPINAND_CMD_READ_ID, 0x00, 0x00, 0x00};
    qosa_uint8_t rx[4] = {0};

    if (mid == QOSA_NULL || did1 == QOSA_NULL || did2 == QOSA_NULL)
    {
        APP_DEBUG("spinand: read id null param");
        return CX_SPINAND_ERR_PARAM;
    }

    APP_DEBUG("spinand: read id");
    cx_spinand_cs_low();
    if (qosa_spi_write_read(UNIR_TEST_SPI_PORT, rx, tx, sizeof(tx)) != QOSA_SPI_SUCCESS)
    {
        cx_spinand_cs_high();
        APP_DEBUG("spinand: read id failed");
        return CX_SPINAND_ERR_SPI;
    }
    cx_spinand_cs_high();

    *mid = rx[1];
    *did1 = rx[2];
    *did2 = rx[3];
    APP_DEBUG("spinand: id %02x %02x %02x", *mid, *did1, *did2);
    return CX_SPINAND_OK;
}

qosa_int32_t cx_spinand_init(void)
{
    qosa_uint32_t mode = QOSA_SPI_MODE_MASTER;
    qosa_uint32_t frame = QOSA_SPI_CLK_CPOL1_CPHA1;
    qosa_uint32_t nss = QOSA_SPI_NSS_MASTER_SOFTWARE;
    qosa_uint32_t order = QOSA_SPI_MSB_FIRST;
    qosa_uint32_t width = QOSA_SPI_WIDTH_1_BYTES;
    // qosa_uint32_t clk = QOSA_SPI_CLK_812_5KHZ;
    qosa_uint8_t  mid = 0;
    qosa_uint8_t  did1 = 0;
    qosa_uint8_t  did2 = 0;

    qosa_pin_set_func(UNIR_EC800ZCNLC_SPI1_MOSI_PIN, UNIR_EC800ZCNLC_SPI1_MOSI_PIN_FUNC);
    qosa_pin_set_func(UNIR_EC800ZCNLC_SPI1_MISO_PIN, UNIR_EC800ZCNLC_SPI1_MISO_PIN_FUNC);
    qosa_pin_set_func(UNIR_EC800ZCNLC_SPI1_CLK_PIN, UNIR_EC800ZCNLC_SPI1_CLK_PIN_FUNC);
    qosa_pin_set_func(UNIR_EC800ZCNLC_SPI1_CS_PIN, UNIR_EC800ZCNLC_SPI1_CS_PIN_FUNC);
    qosa_pin_set_func(UNIR_EC800ZCNLC_SPI1_RST_PIN, UNIR_EC800ZCNLC_SPI1_RST_PIN_FUNC);

    qosa_gpio_init(UNIR_EC800ZCNLC_SPI1_CS_GPIO_NUM, QOSA_GPIO_DIRECTION_OUTPUT, QOSA_GPIO_PULL_UP, QOSA_GPIO_LEVEL_HIGH);
    qosa_gpio_init(UNIR_EC800ZCNLC_SPI1_RST_GPIO_NUM, QOSA_GPIO_DIRECTION_OUTPUT, QOSA_GPIO_PULL_UP, QOSA_GPIO_LEVEL_HIGH);

    /* hardware reset pulse */
    qosa_gpio_set_level(UNIR_EC800ZCNLC_SPI1_RST_GPIO_NUM, QOSA_GPIO_LEVEL_HIGH);
    qosa_task_sleep_ms(1);
    qosa_gpio_set_level(UNIR_EC800ZCNLC_SPI1_RST_GPIO_NUM, QOSA_GPIO_LEVEL_LOW);
    qosa_task_sleep_ms(2);
    qosa_gpio_set_level(UNIR_EC800ZCNLC_SPI1_RST_GPIO_NUM, QOSA_GPIO_LEVEL_HIGH);
    qosa_task_sleep_ms(5);

    APP_DEBUG("spinand: spi init");
    if (qosa_spi_init(UNIR_TEST_SPI_PORT, QOSA_SPI_TRANSMIT_POLLING, QOSA_SPI_CLK_812_5KHZ) != QOSA_SPI_SUCCESS)
    {
        APP_DEBUG("spinand: spi init failed");
        return CX_SPINAND_ERR_SPI;
    }

    qosa_spi_ioctl(UNIR_TEST_SPI_PORT, QOSA_SPI_IOCTL_SET_MODE, (void *)&mode);
    qosa_spi_ioctl(UNIR_TEST_SPI_PORT, QOSA_SPI_IOCTL_SET_CLK_POLARITY_PHASE, (void *)&frame);
    qosa_spi_ioctl(UNIR_TEST_SPI_PORT, QOSA_SPI_IOCTL_SET_NSS_MODE, (void *)&nss);
    qosa_spi_ioctl(UNIR_TEST_SPI_PORT, QOSA_SPI_IOCTL_SET_BIT_ORDER, (void *)&order);
    qosa_spi_ioctl(UNIR_TEST_SPI_PORT, QOSA_SPI_IOCTL_SET_DATA_WIDTH, (void *)&width);

    // qosa_int32_t ret = cx_spinand_reset();
    // if (ret != CX_SPINAND_OK)
    // {
    //     APP_DEBUG("spinand: reset failed, return: 0x%08x", ret);
    //     return ret;
    // }

    // if (cx_spinand_read_id(&mid, &did1, &did2) != CX_SPINAND_OK)
    // {
    //     APP_DEBUG("spinand: read id after reset failed");
    //     return CX_SPINAND_ERR_SPI;
    // }

    if (mid == 0xFF && did1 == 0xFF && did2 == 0xFF)
    {
        APP_DEBUG("spinand: invalid flash id all 0xFF, check SPI pinmux/CS wiring");
        return CX_SPINAND_ERR_SPI;
    }

    // clk = QOSA_SPI_CLK_13MHZ;
    // qosa_spi_ioctl(UNIR_TEST_SPI_PORT, QOSA_SPI_IOCTL_SET_CLOCK_FREQUENCY, (void *)&clk);
    APP_DEBUG("spinand: init ok, id=%02x %02x %02x", mid, did1, did2);
    return CX_SPINAND_OK;
}

qosa_int32_t cx_spinand_read_page(qosa_uint32_t page, qosa_uint16_t column, qosa_uint8_t *buf, qosa_uint32_t len)
{
    qosa_uint8_t cmd[4];
    qosa_uint8_t status = 0;
    qosa_uint32_t total = 0;
    qosa_uint32_t header = 3 + CX_SPINAND_READ_DUMMY_BYTES;
    qosa_uint8_t *tx = QOSA_NULL;
    qosa_uint8_t *rx = QOSA_NULL;
    qosa_int32_t ret = CX_SPINAND_OK;

    if (buf == QOSA_NULL || len == 0)
    {
        APP_DEBUG("spinand: read page invalid param");
        return CX_SPINAND_ERR_PARAM;
    }

    if ((qosa_uint32_t)column + len > CX_SPINAND_PAGE_TOTAL_SIZE)
    {
        APP_DEBUG("spinand: read page out of range");
        return CX_SPINAND_ERR_PARAM;
    }

    cmd[0] = CX_SPINAND_CMD_PAGE_READ;
    cmd[1] = (qosa_uint8_t)((page >> 16) & 0xFF);
    cmd[2] = (qosa_uint8_t)((page >> 8) & 0xFF);
    cmd[3] = (qosa_uint8_t)(page & 0xFF);

    APP_DEBUG("spinand: page read to cache page=%u", page);
    cx_spinand_cs_low();
    if (qosa_spi_write(UNIR_TEST_SPI_PORT, cmd, sizeof(cmd)) != QOSA_SPI_SUCCESS)
    {
        cx_spinand_cs_high();
        APP_DEBUG("spinand: page read cmd failed");
        return CX_SPINAND_ERR_SPI;
    }
    cx_spinand_cs_high();

    ret = cx_spinand_wait_ready(1000, &status);
    if (ret != CX_SPINAND_OK)
    {
        return ret;
    }

    total = header + len;
    tx = (qosa_uint8_t *)qosa_malloc(total);
    rx = (qosa_uint8_t *)qosa_malloc(total);
    if (tx == QOSA_NULL || rx == QOSA_NULL)
    {
        if (tx != QOSA_NULL)
        {
            qosa_free(tx);
        }
        if (rx != QOSA_NULL)
        {
            qosa_free(rx);
        }
        APP_DEBUG("spinand: read cache alloc failed");
        return CX_SPINAND_ERR_PARAM;
    }

    qosa_memset(tx, 0x00, total);
    qosa_memset(rx, 0x00, total);
    tx[0] = CX_SPINAND_CMD_READ_CACHE;
    tx[1] = (qosa_uint8_t)((column >> 8) & 0xFF);
    tx[2] = (qosa_uint8_t)(column & 0xFF);

    APP_DEBUG("spinand: read cache column=%u len=%u", column, len);
    cx_spinand_cs_low();
    if (qosa_spi_write_read(UNIR_TEST_SPI_PORT, rx, tx, total) != QOSA_SPI_SUCCESS)
    {
        cx_spinand_cs_high();
        qosa_free(tx);
        qosa_free(rx);
        APP_DEBUG("spinand: read cache failed");
        return CX_SPINAND_ERR_SPI;
    }
    cx_spinand_cs_high();

    qosa_memcpy(buf, &rx[header], len);
    qosa_free(tx);
    qosa_free(rx);

    ret = cx_spinand_get_feature(CX_SPINAND_REG_STATUS, &status);
    if (ret != CX_SPINAND_OK)
    {
        return ret;
    }

    if ((status & CX_SPINAND_STATUS_ECC_MASK) == 0x30)
    {
        APP_DEBUG("spinand: ecc error, status=0x%02x", status);
        return CX_SPINAND_ERR_ECC;
    }

    APP_DEBUG("spinand: read page done");
    return CX_SPINAND_OK;
}

qosa_int32_t cx_spinand_program_page(qosa_uint32_t page, qosa_uint16_t column, const qosa_uint8_t *buf, qosa_uint32_t len)
{
    qosa_uint8_t status = 0;
    qosa_uint32_t total = 0;
    qosa_uint8_t *tx = QOSA_NULL;
    qosa_int32_t ret = CX_SPINAND_OK;

    if (buf == QOSA_NULL || len == 0)
    {
        APP_DEBUG("spinand: program page invalid param");
        return CX_SPINAND_ERR_PARAM;
    }

    if ((qosa_uint32_t)column + len > CX_SPINAND_PAGE_TOTAL_SIZE)
    {
        APP_DEBUG("spinand: program page out of range");
        return CX_SPINAND_ERR_PARAM;
    }

    ret = cx_spinand_write_enable();
    if (ret != CX_SPINAND_OK)
    {
        return ret;
    }

    total = 3 + len;
    tx = (qosa_uint8_t *)qosa_malloc(total);
    if (tx == QOSA_NULL)
    {
        APP_DEBUG("spinand: program load alloc failed");
        return CX_SPINAND_ERR_PARAM;
    }

    tx[0] = CX_SPINAND_CMD_PROGRAM_LOAD;
    tx[1] = (qosa_uint8_t)((column >> 8) & 0xFF);
    tx[2] = (qosa_uint8_t)(column & 0xFF);
    qosa_memcpy(&tx[3], buf, len);

    APP_DEBUG("spinand: program load page=%u column=%u len=%u", page, column, len);
    cx_spinand_cs_low();
    if (qosa_spi_write(UNIR_TEST_SPI_PORT, tx, total) != QOSA_SPI_SUCCESS)
    {
        cx_spinand_cs_high();
        qosa_free(tx);
        APP_DEBUG("spinand: program load failed");
        return CX_SPINAND_ERR_SPI;
    }
    cx_spinand_cs_high();
    qosa_free(tx);

    tx = (qosa_uint8_t *)qosa_malloc(4);
    if (tx == QOSA_NULL)
    {
        APP_DEBUG("spinand: program execute alloc failed");
        return CX_SPINAND_ERR_PARAM;
    }
    tx[0] = CX_SPINAND_CMD_PROGRAM_EXECUTE;
    tx[1] = (qosa_uint8_t)((page >> 16) & 0xFF);
    tx[2] = (qosa_uint8_t)((page >> 8) & 0xFF);
    tx[3] = (qosa_uint8_t)(page & 0xFF);

    APP_DEBUG("spinand: program execute page=%u", page);
    cx_spinand_cs_low();
    if (qosa_spi_write(UNIR_TEST_SPI_PORT, tx, 4) != QOSA_SPI_SUCCESS)
    {
        cx_spinand_cs_high();
        qosa_free(tx);
        APP_DEBUG("spinand: program execute failed");
        return CX_SPINAND_ERR_SPI;
    }
    cx_spinand_cs_high();
    qosa_free(tx);

    ret = cx_spinand_wait_ready(2000, &status);
    if (ret != CX_SPINAND_OK)
    {
        return ret;
    }

    if ((status & CX_SPINAND_STATUS_P_FAIL) != 0)
    {
        APP_DEBUG("spinand: program fail, status=0x%02x", status);
        return CX_SPINAND_ERR_PROGRAM;
    }

    APP_DEBUG("spinand: program page done");
    return CX_SPINAND_OK;
}

qosa_int32_t cx_spinand_block_erase(qosa_uint32_t page_in_block)
{
    qosa_uint8_t tx[4];
    qosa_uint8_t status = 0;
    qosa_int32_t ret = CX_SPINAND_OK;

    ret = cx_spinand_write_enable();
    if (ret != CX_SPINAND_OK)
    {
        return ret;
    }

    tx[0] = CX_SPINAND_CMD_BLOCK_ERASE;
    tx[1] = (qosa_uint8_t)((page_in_block >> 16) & 0xFF);
    tx[2] = (qosa_uint8_t)((page_in_block >> 8) & 0xFF);
    tx[3] = (qosa_uint8_t)(page_in_block & 0xFF);

    APP_DEBUG("spinand: block erase page=%u", page_in_block);
    cx_spinand_cs_low();
    if (qosa_spi_write(UNIR_TEST_SPI_PORT, tx, sizeof(tx)) != QOSA_SPI_SUCCESS)
    {
        cx_spinand_cs_high();
        APP_DEBUG("spinand: block erase cmd failed");
        return CX_SPINAND_ERR_SPI;
    }
    cx_spinand_cs_high();

    ret = cx_spinand_wait_ready(3000, &status);
    if (ret != CX_SPINAND_OK)
    {
        return ret;
    }

    if ((status & CX_SPINAND_STATUS_E_FAIL) != 0)
    {
        APP_DEBUG("spinand: erase fail, status=0x%02x", status);
        return CX_SPINAND_ERR_ERASE;
    }

    APP_DEBUG("spinand: block erase done");
    return CX_SPINAND_OK;
}
