#ifndef W25N01GV_H
#define W25N01GV_H

#include "qosa_def.h"
#include "qosa_sys.h"

// Pin configuration based on current platform SPI usage
#define UNIR_EC800ZCNLC_SPI1_MOSI_PIN             (63)
#define UNIR_EC800ZCNLC_SPI1_MOSI_PIN_FUNC        (1)
#define UNIR_EC800ZCNLC_SPI1_MISO_PIN             (62)
#define UNIR_EC800ZCNLC_SPI1_MISO_PIN_FUNC        (1)
#define UNIR_EC800ZCNLC_SPI1_CLK_PIN              (49)
#define UNIR_EC800ZCNLC_SPI1_CLK_PIN_FUNC         (1)

// Software CS control pin configuration
#define UNIR_EC800ZCNLC_SPI1_CS_GPIO_NUM          QOSA_GPIO_12
#define UNIR_EC800ZCNLC_SPI1_CS_PIN               (64)
#define UNIR_EC800ZCNLC_SPI1_CS_PIN_FUNC          (0)

#define UNIR_EC800ZCNLC_SPI1_RST_PIN              (50)
#define UNIR_EC800ZCNLC_SPI1_RST_PIN_FUNC         (0)
#define UNIR_EC800ZCNLC_SPI1_RST_GPIO_NUM         QOSA_GPIO_37

// Hardware CS control pin configuration
#define UNIR_EC800ZCNLC_SPI1_HARDWARE_CS_PIN_FUNC (1)

// Used SPI interface configuration
#define UNIR_TEST_SPI_PORT                        QOSA_SPI_PORT1

#define BLOCK_SIZE                  (128*1024)
#define PAGE_SIZE                   (2048)
#define PAGE_OF_BLOCK_NUM           (64)
#define W25N01G_BLOCK_NUM           (1024)
#define PAGA_MAX_NUM                (PAGE_OF_BLOCK_NUM * W25N01G_BLOCK_NUM)

//×´Ì¬¼Ä´æÆ÷µØÖ·
#define W25X_ProtectionRegister     0xA0
#define W25X_configurationRegister  0xB0
#define W25X_StatusRegister         0xC0


//Ö¸Áî¼¯
#define W25X_JedecDeviceID          0x9F
#define W25X_PageProgram            0x84
#define W25X_ProgramExecute         0x10
#define W25X_WriteEnbleLatch        0x06
#define W25X_WriteDisbleLatch       0x04
#define W25X_ReadStatusRegister     0x0F
#define W25X_WriteStatusRegister    0x1F
#define W25X_PageDataRead           0x13
#define W25X_ReadData               0x03
#define W25X_BlockEarse             0xD8


//#define RWbufsize       512


extern void w25n01gv_init(void);
extern bool W25_power_enble(void);
extern int W25_ReadID(void);
extern void w25n01gv_test(void);
extern bool W25_EraseBlock(uint16_t PageAddr);
extern bool w25n01gv_write_reg(uint8_t reg,uint8_t data);
extern uint8_t w25n01gv_read_reg(uint8_t reg);
extern bool W25_WriteData(uint8_t* pBuffer,uint16_t BytesAddr, uint16_t PageAddr,uint16_t NumByteToWrite);
extern bool W25_ReadData(uint8_t* pBuffer,uint16_t BytesAddr, uint16_t PageAddr,uint16_t NumByteToRead);
extern void W25_power_up(void);
extern void W25_power_down(void);

#endif
