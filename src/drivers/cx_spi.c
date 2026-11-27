/*****************************************************************/ /**
* @file cx_spi.c
* @brief CX tracker SPI driver (standalone)
* @author
* @date 2026-01-30
*
* @copyright Copyright (c) 2023 Quectel Wireless Solution, Co., Ltd.
* All Rights Reserved. Quectel Wireless Solution Proprietary and Confidential.
*
* @par EDIT HISTORY FOR MODULE
* <table>
* <tr><th>Date <th>Version <th>Author <th>Description
* <tr><td>2026-01-30 <td>1.0 <td>ChatGPT <td> Init
* </table>
**********************************************************************/
#include "qosa_sys.h"
#include "qosa_spi.h"
#include "qosa_gpio.h"
#include "qosa_def.h"
#include "qosa_log.h"
#include "qosa_dev_eigen.h"

#include "cx_uart.h"
#include "cx_spi.h"

/*===========================================================================
 *  Variate
 ===========================================================================*/
typedef struct
{
    qosa_uint8_t inited;
    cx_spi_cfg_t cfg;
} cx_spi_ctx_t;

static cx_spi_ctx_t g_cx_spi_ctx = {0};

/*===========================================================================
 *  Static API Functions
 ===========================================================================*/
static void cx_spi_apply_pinmux(const cx_spi_cfg_t *cfg)
{
    qosa_pin_set_func(CX_SPI1_MOSI_PIN, CX_SPI1_MOSI_PIN_FUNC);
    qosa_pin_set_func(CX_SPI1_MISO_PIN, CX_SPI1_MISO_PIN_FUNC);
    qosa_pin_set_func(CX_SPI1_CLK_PIN, CX_SPI1_CLK_PIN_FUNC);

    if (cfg->nss == QOSA_SPI_NSS_MASTER_HARDWARE && cfg->use_software_cs == 0)
    {
        qosa_pin_set_func(CX_SPI1_CS_PIN, CX_SPI1_HARDWARE_CS_PIN_FUNC);
    }
    else
    {
        qosa_pin_set_func(CX_SPI1_CS_PIN, CX_SPI1_CS_PIN_FUNC);
        qosa_gpio_init(cfg->cs_gpio, QOSA_GPIO_DIRECTION_OUTPUT, QOSA_GPIO_PULL_UP, QOSA_GPIO_LEVEL_HIGH);
        if (cfg->cs_active_level == QOSA_GPIO_LEVEL_HIGH)
        {
            qosa_gpio_set_level(cfg->cs_gpio, QOSA_GPIO_LEVEL_LOW);
        }
    }
}

static void cx_spi_apply_ioctl(const cx_spi_cfg_t *cfg)
{
    qosa_spi_ioctl(cfg->port, QOSA_SPI_IOCTL_SET_MODE, (void *)&cfg->mode);
    qosa_spi_ioctl(cfg->port, QOSA_SPI_IOCTL_SET_CLK_POLARITY_PHASE, (void *)&cfg->frame);
    qosa_spi_ioctl(cfg->port, QOSA_SPI_IOCTL_SET_NSS_MODE, (void *)&cfg->nss);
    qosa_spi_ioctl(cfg->port, QOSA_SPI_IOCTL_SET_BIT_ORDER, (void *)&cfg->bit_order);
    qosa_spi_ioctl(cfg->port, QOSA_SPI_IOCTL_SET_DATA_WIDTH, (void *)&cfg->data_width);
}

static void cx_spi_fill_default(cx_spi_cfg_t *cfg)
{
    cfg->port = CX_SPI_DEFAULT_PORT;
    cfg->tx_mode = QOSA_SPI_TRANSMIT_POLLING;
    cfg->clk = QOSA_SPI_CLK_13MHZ;
    cfg->mode = QOSA_SPI_MODE_MASTER;
    cfg->frame = QOSA_SPI_CLK_CPOL0_CPHA0;
    cfg->nss = QOSA_SPI_NSS_MASTER_HARDWARE;
    cfg->bit_order = QOSA_SPI_MSB_FIRST;
    cfg->data_width = QOSA_SPI_WIDTH_1_BYTES;
    cfg->use_software_cs = 0;
    cfg->cs_gpio = CX_SPI1_CS_GPIO_NUM;
    cfg->cs_active_level = QOSA_GPIO_LEVEL_LOW;
}

/*===========================================================================
 *  Public API Functions
 ===========================================================================*/
qosa_spi_errcode_e cx_spi_init(const cx_spi_cfg_t *cfg)
{
    qosa_spi_errcode_e ret;
    cx_spi_cfg_t local_cfg;

    if (g_cx_spi_ctx.inited)
    {
        return QOSA_SPI_SUCCESS;
    }

    cx_spi_fill_default(&local_cfg);
    if (cfg != QOSA_NULL)
    {
        local_cfg = *cfg;
    }

    cx_spi_apply_pinmux(&local_cfg);

    ret = qosa_spi_init(local_cfg.port, local_cfg.tx_mode, local_cfg.clk);
    if (ret != QOSA_SPI_SUCCESS)
    {
        mprintf("cx_spi_init failed, ret=%d", ret);
        return ret;
    }

    cx_spi_apply_ioctl(&local_cfg);

    g_cx_spi_ctx.cfg = local_cfg;
    g_cx_spi_ctx.inited = 1;

    mprintf("cx_spi_init ok, port=%d, clk=%d", local_cfg.port, local_cfg.clk);
    return QOSA_SPI_SUCCESS;
}

qosa_spi_errcode_e cx_spi_deinit(void)
{
    if (!g_cx_spi_ctx.inited)
    {
        return QOSA_SPI_SUCCESS;
    }

    qosa_spi_deinit(g_cx_spi_ctx.cfg.port);
    g_cx_spi_ctx.inited = 0;
    return QOSA_SPI_SUCCESS;
}

void cx_spi_cs_assert(void)
{
    if (!g_cx_spi_ctx.inited)
    {
        return;
    }
    if (g_cx_spi_ctx.cfg.use_software_cs == 0)
    {
        return;
    }
    qosa_gpio_set_level(g_cx_spi_ctx.cfg.cs_gpio, g_cx_spi_ctx.cfg.cs_active_level);
}

void cx_spi_cs_deassert(void)
{
    if (!g_cx_spi_ctx.inited)
    {
        return;
    }
    if (g_cx_spi_ctx.cfg.use_software_cs == 0)
    {
        return;
    }
    qosa_gpio_set_level(
        g_cx_spi_ctx.cfg.cs_gpio,
        (g_cx_spi_ctx.cfg.cs_active_level == QOSA_GPIO_LEVEL_LOW) ? QOSA_GPIO_LEVEL_HIGH : QOSA_GPIO_LEVEL_LOW
    );
}

qosa_spi_errcode_e cx_spi_write(const void *tx, qosa_uint32_t len)
{
    qosa_spi_errcode_e ret;

    if (!g_cx_spi_ctx.inited || tx == QOSA_NULL || len == 0)
    {
        return QOSA_SPI_INVALID_PARAM_ERR;
    }

    cx_spi_cs_assert();
    ret = qosa_spi_write(g_cx_spi_ctx.cfg.port, (void *)tx, len);
    cx_spi_cs_deassert();

    return ret;
}

qosa_spi_errcode_e cx_spi_read(void *rx, qosa_uint32_t len)
{
    qosa_spi_errcode_e ret;

    if (!g_cx_spi_ctx.inited || rx == QOSA_NULL || len == 0)
    {
        return QOSA_SPI_INVALID_PARAM_ERR;
    }

    cx_spi_cs_assert();
    ret = qosa_spi_read(g_cx_spi_ctx.cfg.port, rx, len);
    cx_spi_cs_deassert();

    return ret;
}

qosa_spi_errcode_e cx_spi_write_read(void *rx, const void *tx, qosa_uint32_t len)
{
    qosa_spi_errcode_e ret;

    if (!g_cx_spi_ctx.inited || rx == QOSA_NULL || tx == QOSA_NULL || len == 0)
    {
        return QOSA_SPI_INVALID_PARAM_ERR;
    }

    cx_spi_cs_assert();
    ret = qosa_spi_write_read(g_cx_spi_ctx.cfg.port, rx, (void *)tx, len);
    cx_spi_cs_deassert();

    return ret;
}

qosa_spi_errcode_e cx_spi_set_clock(qosa_uint32_t hz)
{
    if (!g_cx_spi_ctx.inited)
    {
        return QOSA_SPI_EXECUTE_ERR;
    }
    g_cx_spi_ctx.cfg.clk = (qosa_spi_clk_e)hz;
    return qosa_spi_ioctl(g_cx_spi_ctx.cfg.port, QOSA_SPI_IOCTL_SET_CLOCK_FREQUENCY, (void *)&hz);
}

qosa_spi_errcode_e cx_spi_set_mode(qosa_spi_mode_e mode)
{
    if (!g_cx_spi_ctx.inited)
    {
        return QOSA_SPI_EXECUTE_ERR;
    }
    g_cx_spi_ctx.cfg.mode = mode;
    return qosa_spi_ioctl(g_cx_spi_ctx.cfg.port, QOSA_SPI_IOCTL_SET_MODE, (void *)&mode);
}

qosa_spi_errcode_e cx_spi_set_frame(qosa_spi_frame_format_e frame)
{
    if (!g_cx_spi_ctx.inited)
    {
        return QOSA_SPI_EXECUTE_ERR;
    }
    g_cx_spi_ctx.cfg.frame = frame;
    return qosa_spi_ioctl(g_cx_spi_ctx.cfg.port, QOSA_SPI_IOCTL_SET_CLK_POLARITY_PHASE, (void *)&frame);
}

qosa_spi_errcode_e cx_spi_set_nss_mode(qosa_spi_nss_mode_e nss)
{
    if (!g_cx_spi_ctx.inited)
    {
        return QOSA_SPI_EXECUTE_ERR;
    }

    g_cx_spi_ctx.cfg.nss = nss;
    if (nss == QOSA_SPI_NSS_MASTER_SOFTWARE)
    {
        g_cx_spi_ctx.cfg.use_software_cs = 1;
    }
    cx_spi_apply_pinmux(&g_cx_spi_ctx.cfg);
    return qosa_spi_ioctl(g_cx_spi_ctx.cfg.port, QOSA_SPI_IOCTL_SET_NSS_MODE, (void *)&nss);
}

qosa_spi_errcode_e cx_spi_set_bit_order(qosa_spi_bit_order_e order)
{
    if (!g_cx_spi_ctx.inited)
    {
        return QOSA_SPI_EXECUTE_ERR;
    }
    g_cx_spi_ctx.cfg.bit_order = order;
    return qosa_spi_ioctl(g_cx_spi_ctx.cfg.port, QOSA_SPI_IOCTL_SET_BIT_ORDER, (void *)&order);
}

qosa_spi_errcode_e cx_spi_set_data_width(qosa_spi_data_width_e width)
{
    if (!g_cx_spi_ctx.inited)
    {
        return QOSA_SPI_EXECUTE_ERR;
    }
    g_cx_spi_ctx.cfg.data_width = width;
    return qosa_spi_ioctl(g_cx_spi_ctx.cfg.port, QOSA_SPI_IOCTL_SET_DATA_WIDTH, (void *)&width);
}
