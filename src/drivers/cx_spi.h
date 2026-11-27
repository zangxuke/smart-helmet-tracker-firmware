/*****************************************************************/ /**
* @file cx_spi.h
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
#ifndef __CX_SPI_H__
#define __CX_SPI_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "qosa_def.h"
#include "qosa_sys.h"
#include "qosa_spi.h"
#include "qosa_gpio.h"
#include "qosa_pinctrl.h"

/*===========================================================================
 *  Macro Definition
 ===========================================================================*/
/* Pin configuration based on hardware used SPI */
// #define CX_SPI1_MOSI_PIN             (50)
#define CX_SPI1_MOSI_PIN             (63)
#define CX_SPI1_MOSI_PIN_FUNC        (1)
// #define CX_SPI1_MISO_PIN             (51)
#define CX_SPI1_MISO_PIN             (62)
#define CX_SPI1_MISO_PIN_FUNC        (1)
// #define CX_SPI1_CLK_PIN              (53)
#define CX_SPI1_CLK_PIN              (49)
#define CX_SPI1_CLK_PIN_FUNC         (1)

/* Software CS control pin configuration */
#define CX_SPI1_CS_GPIO_NUM          QOSA_GPIO_12
// #define CX_SPI1_CS_PIN               (52)
#define CX_SPI1_CS_PIN               (64)
#define CX_SPI1_CS_PIN_FUNC          (0)

/* Hardware CS control pin configuration */
#define CX_SPI1_HARDWARE_CS_PIN_FUNC (1)

#define CX_SPI_DEFAULT_PORT          QOSA_SPI_PORT1

/*===========================================================================
 *  Struct Definition
 ===========================================================================*/
typedef struct
{
    qosa_spi_port_e           port;
    qosa_spi_transmit_mode_e  tx_mode;
    qosa_spi_clk_e            clk;
    qosa_spi_mode_e           mode;
    qosa_spi_frame_format_e   frame;
    qosa_spi_nss_mode_e       nss;
    qosa_spi_bit_order_e      bit_order;
    qosa_spi_data_width_e     data_width;

    qosa_uint8_t              use_software_cs;
    qosa_gpio_num_e           cs_gpio;
    qosa_gpio_level_e         cs_active_level;
} cx_spi_cfg_t;

/*===========================================================================
 *  Function Declaration
 ===========================================================================*/
qosa_spi_errcode_e cx_spi_init(const cx_spi_cfg_t *cfg);
qosa_spi_errcode_e cx_spi_deinit(void);

qosa_spi_errcode_e cx_spi_write(const void *tx, qosa_uint32_t len);
qosa_spi_errcode_e cx_spi_read(void *rx, qosa_uint32_t len);
qosa_spi_errcode_e cx_spi_write_read(void *rx, const void *tx, qosa_uint32_t len);

qosa_spi_errcode_e cx_spi_set_clock(qosa_uint32_t hz);
qosa_spi_errcode_e cx_spi_set_mode(qosa_spi_mode_e mode);
qosa_spi_errcode_e cx_spi_set_frame(qosa_spi_frame_format_e frame);
qosa_spi_errcode_e cx_spi_set_nss_mode(qosa_spi_nss_mode_e nss);
qosa_spi_errcode_e cx_spi_set_bit_order(qosa_spi_bit_order_e order);
qosa_spi_errcode_e cx_spi_set_data_width(qosa_spi_data_width_e width);

void cx_spi_cs_assert(void);
void cx_spi_cs_deassert(void);

#ifdef __cplusplus
} /*"C" */
#endif

#endif /* __CX_SPI_H__ */
