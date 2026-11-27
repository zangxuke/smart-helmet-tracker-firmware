#ifndef __CX_NAND_AUDIO_H__
#define __CX_NAND_AUDIO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "qosa_def.h"
#include "w25n01gv.h"

/*===========================================================================
 *  NAND 录音存储格式定义
 *  每个录音文件 = 1 页头(2048B) + N 页数据(2048B/页)
 *  头部结构 40 字节, 占用起始页的第 0~39 字节, 剩余空间保留
 *  录音数据从起始页的下一页开始顺序写入
 ===========================================================================*/

#define CX_NAND_AUD_MAGIC               0x4155444E  /* "AUDN" */
#define CX_NAND_AUD_VERSION             0x0001

/* 录音状态 */
#define CX_NAND_AUD_STATUS_EMPTY        0
#define CX_NAND_AUD_STATUS_RECORDING    1
#define CX_NAND_AUD_STATUS_COMPLETE     2
#define CX_NAND_AUD_STATUS_UPLOADING    3
#define CX_NAND_AUD_STATUS_UPLOADED     4

/* 音频格式 */
#define CX_NAND_AUD_FMT_AMRNB           1  /* 当前录音存储格式: AMR-NB MR475 (ToC+裸帧, 13B/帧) */
#define CX_NAND_AUD_FMT_PCM             2  /* 历史格式: 早期固件 PCM 录音 */

/* 存储起始 block (block 0 保留) */
#define CX_NAND_AUD_START_BLOCK         1
/* 预擦除 block 数量 (30 分钟 AMR-NB ≈ 1800KB, 需 14 blocks) */
#define CX_NAND_AUD_PRE_ERASE_BLOCKS   16

/* NAND 页参数 */
#define CX_NAND_AUD_PAGE_SIZE           PAGE_SIZE          /* 2048 */
#define CX_NAND_AUD_PAGE_PER_BLOCK      PAGE_OF_BLOCK_NUM   /* 64 */

#pragma pack(push, 1)
typedef struct {
    uint32_t magic;            /* 0x4155444E "AUDN" */
    uint16_t version;          /* 结构体版本 */
    uint16_t hdr_len;          /* 头部长度 */
    uint32_t timestamp;        /* 录音起始时间戳 (Unix) */
    uint16_t file_id;          /* 录音文件 ID (递增) */
    uint16_t start_page;       /* 录音数据起始页号 (header 之后的第 1 页) */
    uint16_t page_count;       /* 录音数据占用的总页数 */
    uint16_t reserved1;
    uint32_t total_len;        /* 录音数据总字节数 */
    uint8_t  status;           /* 录音状态 */
    uint8_t  fmt;              /* 音频格式: 1=AMR-NB, 2=PCM */
    uint16_t sample_rate;      /* 采样率: AMR-NB(MR475) 录音为 8000 */
    uint8_t  reserved2[12];
} cx_nand_aud_hdr_t;  /* 40 bytes */
#pragma pack(pop)

/*===========================================================================
 *  对外接口
 ===========================================================================*/

/* 音频 HAL 互斥信号量 (与 TTS 共享) */
extern qosa_sem_t g_audio_hal_mutex;

/* 初始化 NAND 录音存储模块 */
int cx_nand_aud_init(void);

/* 开始录音: 擦除 block、初始化 header、打开音频流 */
int cx_nand_aud_start_record(void);

/* 停止录音: 关闭音频流、写剩余数据、写 header */
int cx_nand_aud_stop_record(void);

/* 写一页录音数据到 NAND (由音频回调调用) */
int cx_nand_aud_write_data(uint8_t *data, uint16_t len);

/* 从 NAND 读取录音并分片 MQTT 上传 */
int cx_nand_aud_upload(void);
void cx_nand_aud_abort_upload(void);   /* 置标志立即中止进行中的上传 (任意任务上下文可调) */
void cx_nand_aud_clear_all(void);      /* 擦除录音环形区全部 block 并复位写指针 */

/* 判断是否正在录音 */
bool cx_nand_aud_is_recording(void);

/* 按 systemset.aud_mic_gain 写 ES8311 reg0x16 (MIC PGA 增益), 可被协议层即时调用 */
void cx_nand_aud_set_mic_gain(void);

/* NAND 录音区读写自检 (擦 block1 -> 写 pattern -> 读回校验), 通过串口命令触发 */
void cx_nand_aud_selftest(void);

#ifdef __cplusplus
}
#endif

#endif /* __CX_NAND_AUDIO_H__ */
