#ifndef CX_SPINAND_H
#define CX_SPINAND_H

#include "qosa_def.h"
#include "qosa_sys.h"

/*===========================================================================
 *  Macro Definition
 ===========================================================================*/

// Pin configuration based on hardware used SPI
// #define UNIR_EC800ZCNLC_SPI1_MOSI_PIN             (50)
#define UNIR_EC800ZCNLC_SPI1_MOSI_PIN             (63)
#define UNIR_EC800ZCNLC_SPI1_MOSI_PIN_FUNC        (1)
// #define UNIR_EC800ZCNLC_SPI1_MOSI_PIN             (51)
#define UNIR_EC800ZCNLC_SPI1_MISO_PIN             (62)
#define UNIR_EC800ZCNLC_SPI1_MISO_PIN_FUNC        (1)
// #define UNIR_EC800ZCNLC_SPI1_CLK_PIN              (53)
#define UNIR_EC800ZCNLC_SPI1_CLK_PIN              (49)
#define UNIR_EC800ZCNLC_SPI1_CLK_PIN_FUNC         (1)

// Software CS control pin configuration
// #define UNIR_EC800ZCNLC_SPI1_CS_GPIO_NUM          QOSA_GPIO_12
#define UNIR_EC800ZCNLC_SPI1_CS_GPIO_NUM          QOSA_GPIO_12
// #define UNIR_EC800ZCNLC_SPI1_CS_PIN               (52)
#define UNIR_EC800ZCNLC_SPI1_CS_PIN               (64)
#define UNIR_EC800ZCNLC_SPI1_CS_PIN_FUNC          (0)

#define UNIR_EC800ZCNLC_SPI1_RST_PIN              (50)
#define UNIR_EC800ZCNLC_SPI1_RST_PIN_FUNC         (0)
#define UNIR_EC800ZCNLC_SPI1_RST_GPIO_NUM         QOSA_GPIO_37

// Hardware CS control pin configuration
#define UNIR_EC800ZCNLC_SPI1_HARDWARE_CS_PIN_FUNC (1)

// Used SPI interface configuration
#define UNIR_TEST_SPI_PORT                        QOSA_SPI_PORT1

// W25N02KVZEIR SPI NAND basic geometry
#define CX_SPINAND_PAGE_SIZE                      (2048)
#define CX_SPINAND_OOB_SIZE                       (64)
#define CX_SPINAND_PAGE_TOTAL_SIZE                (CX_SPINAND_PAGE_SIZE + CX_SPINAND_OOB_SIZE)
#define CX_SPINAND_PAGES_PER_BLOCK                (64)

// Read cache dummy bytes (adjust per chip datasheet if needed)
#define CX_SPINAND_READ_DUMMY_BYTES               (0)

// W25N02KVZEIR SPI NAND commands
#define CX_SPINAND_CMD_RESET                 0xFF
#define CX_SPINAND_CMD_READ_ID               0x9F
#define CX_SPINAND_CMD_GET_FEATURE           0x0F
#define CX_SPINAND_CMD_SET_FEATURE           0x1F
#define CX_SPINAND_CMD_WRITE_ENABLE          0x06
#define CX_SPINAND_CMD_WRITE_DISABLE         0x04
#define CX_SPINAND_CMD_BLOCK_ERASE           0xD8
#define CX_SPINAND_CMD_PROGRAM_LOAD          0x02
#define CX_SPINAND_CMD_PROGRAM_EXECUTE       0x10
#define CX_SPINAND_CMD_PAGE_READ             0x13
#define CX_SPINAND_CMD_READ_CACHE            0x03

// Feature register addresses
#define CX_SPINAND_REG_PROTECT               0xA0
#define CX_SPINAND_REG_CONFIG                0xB0
#define CX_SPINAND_REG_STATUS                0xC0

// Status register bits
#define CX_SPINAND_STATUS_OIP                0x01
#define CX_SPINAND_STATUS_WEL                0x02
#define CX_SPINAND_STATUS_E_FAIL             0x04
#define CX_SPINAND_STATUS_P_FAIL             0x08
#define CX_SPINAND_STATUS_ECC_MASK           0x30

// Driver return codes
#define CX_SPINAND_OK                        0
#define CX_SPINAND_ERR_PARAM                -1
#define CX_SPINAND_ERR_SPI                  -2
#define CX_SPINAND_ERR_TIMEOUT              -3
#define CX_SPINAND_ERR_ECC                  -4
#define CX_SPINAND_ERR_PROGRAM              -5
#define CX_SPINAND_ERR_ERASE                -6

/*===========================================================================
  *  Enum
  ===========================================================================*/
/**
  * @enum  qosa_spi_demo_case_e
  * @brief spi test case.
  */
typedef enum
{
    QOSA_SPI_DEMO_LOOPBACK = 0,       /*!< Loopback test (MOSI/MISO short circuit test) */
    QOSA_SPI_DEMO_MODE,               /*!< SPI mode switching test */
    QOSA_SPI_DEMO_CLK,                /*!< Rate switching test */
    QOSA_SPI_DEMO_CLK_POLARITY_PHASE, /*!< Polarity phase test */
    QOSA_SPI_DEMO_NSS_MODE,           /*!< CS mode switching test */
    QOSA_SPI_DEMO_BIT_ORDER,          /*!< Bit order switching test */
    QOSA_SPI_DEMO_DATA_WIDTH,         /*!< Bit width switching test */
    QOSA_SPI_DEMO_BIG_PACKAGE,        /*!< Large data send test */
    QOSA_SPI_DEMO_MAX,
} qosa_spi_demo_case_e;

/*===========================================================================
 *  Function Declaration
 ===========================================================================*/
#define CX_SPINAND_POWER_DOWN() qosa_gpio_set_level(UNIR_EC800ZCNLC_SPI1_RST_GPIO_NUM, QOSA_GPIO_LEVEL_LOW)
#define CX_SPINAND_POWER_UP()   qosa_gpio_set_level(UNIR_EC800ZCNLC_SPI1_RST_GPIO_NUM, QOSA_GPIO_LEVEL_HIGH)

void cx_spi_case_switch(qosa_spi_demo_case_e caseNo);
void cx_spi_task_init(void);

// W25N02KVZEIR SPI NAND driver API
qosa_int32_t cx_spinand_init(void);
qosa_int32_t cx_spinand_reset(void);
qosa_int32_t cx_spinand_read_id(qosa_uint8_t *mid, qosa_uint8_t *did1, qosa_uint8_t *did2);
qosa_int32_t cx_spinand_get_feature(qosa_uint8_t addr, qosa_uint8_t *val);
qosa_int32_t cx_spinand_set_feature(qosa_uint8_t addr, qosa_uint8_t val);
qosa_int32_t cx_spinand_wait_ready(qosa_uint32_t timeout_ms, qosa_uint8_t *status);
qosa_int32_t cx_spinand_write_page(qosa_uint32_t page, qosa_uint16_t column, const qosa_uint8_t *buf, qosa_uint32_t len);
qosa_int32_t cx_spinand_read_page(qosa_uint32_t page, qosa_uint16_t column, qosa_uint8_t *buf, qosa_uint32_t len);
qosa_int32_t cx_spinand_program_page(qosa_uint32_t page, qosa_uint16_t column, const qosa_uint8_t *buf, qosa_uint32_t len);
qosa_int32_t cx_spinand_block_erase(qosa_uint32_t page_in_block);

#endif
