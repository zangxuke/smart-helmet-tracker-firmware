#include <string.h>
#include <time.h>

#include "qosa_sys.h"
#include "qosa_def.h"
#include "qosa_rtc.h"
#include "qosa_dev.h"
#include "qcm_audio.h"
#include "qosa_iic.h"
#include "cx_board_audio_pins.h"
#include "w25n01gv.h"

#include "cx_uart.h"
#include "cx_nand_audio.h"
#include "cx_audio.h"
#include "cx_tts.h"
#include "cx_quence_msg.h"
#include "user_mqtt.h"
#include "cx_system.h"
#include "cx_amr_enc.h"

/* 录音流采样率: SDK 采集必须 16kHz (官方 audio_demos 即 16000; 实测改 8000 后
   qcm_aud_stream_open 返回 0 但回调零事件, 采集管线静默失败, 2026-10-29)。
   AMR-NB 需 8kHz PCM, 由 cx_amr_enc 胶水层做 2:1 抽取 (两点平均) 后编码 */
#define CX_NAND_AUD_STREAM_SAMPRATE 16000
#define CX_NAND_AUD_SAMPRATE 8000   /* AMR-NB 存储采样率, 写入文件头 */

/* 录音时长上限: 5 分钟, 按系统 tick 计时 (CONFIG_QOSA_SYS_TICK_PER_SECOND=1000, 1 tick=1ms)。
   原实现按循环次数 600 次计时, 但每次循环含 NAND 写入耗时 (~294ms), 实际录了 ~176 秒,
   故改为 tick 精确计时 (2026-10-19)。原上限 30 分钟, 现调整为 5 分钟 (2026-10-20)。
   AMR MR475 = 13B/20ms = 650B/s, 5min ≈ 195KB ≈ 96 页 (原 PCM 9.6MB) */
#define CX_NAND_AUD_MAX_RECORD_MS (5u * 60u * 1000u)

/* 单个录音文件最大占用 block 数 (环形区容量规划用):
   按原 PCM 30min 规划取 448 blocks, AMR 后为冗余上限, 保留不动 (无害, 仅环形区回绕阈值)。
   环形区 = block 1..1023 (驱动 W25N01G_BLOCK_NUM=1024, 页号 uint16/2字节行地址硬上限)。
   录音结束即自动上传, NAND 仅作暂存区, 录满后回绕覆盖最旧数据 (2026-10-19) */
#define CX_NAND_AUD_FILE_MAX_BLOCKS  448

/* Flash 余量紧张, 关闭本模块调试日志; 调试时改为 1
   【实验B】注意: 全开 APP_DEBUG 会超出 APP 分区容量, 仅保留关键节点无条件打印 */
#if 0
    #define APP_DEBUG(fmt, ...) mprintf("[NAUD]" fmt "\r\n", ##__VA_ARGS__)
#else
    #define APP_DEBUG(FORMAT,...)
#endif

/* A/B 隔离开关 (2026-10-29 排查"open=0 但回调零事件 hl0"):
   1 = 跳过 AMR 编码, 乒乓缓冲原始 PCM 直写 NAND (header.fmt=PCM),
   用于确认无回调是否由 AMR 编码层 (堆占用/初始化) 引入。正常 AMR 链路置 0
   【当前状态】2026-10-30: gsm-codec-lib-r6/libtwamr 完整移植并在 Linux 经
   twamr-encode-r 验证 (8kHz s16be PCM → AMR 正常), AMR 链路正式启用, 置 0 */
#define CX_NAND_AUD_RAW_PCM 0

/* 堆水位打印: 定位 SDK 音频服务因内存不足静默失败 (open 返回 0 但采集任务未起) */
static void cx_nand_aud_dbg_heap(const char *tag)
{
    qosa_ram_info_t ri = {0};
    (void)qosa_dev_get_memory_size(&ri);
    mprintf("[NAUD] heap %s free=%u max=%u\r\n", tag, ri.free_ram_size, ri.max_free_ram_size);
}

/*===========================================================================
 *  内部变量
 ===========================================================================*/

/* 录音控制上下文 */
static struct {
    bool          recording;          /* 是否正在录音 */
    uint16_t      header_page;        /* header 所在页号 */
    uint16_t      data_start_page;   /* 数据起始页号 */
    uint16_t      cur_page;           /* 当前写入页号 */
    uint16_t      page_count;         /* 已写入数据页数 */
    uint32_t      total_len;          /* 已写入总字节数 */
    uint16_t      file_id;            /* 当前文件 ID */
    uint16_t      buf_offset;         /* 页缓冲区当前偏移 */
    uint8_t      *page_buf;           /* 2KB 页缓冲区 */
    cx_nand_aud_hdr_t hdr;            /* 当前录音的 header */
    qosa_aud_handle_t aud_handle;     /* 音频流句柄 */
    volatile bool     stop_req;       /* 任务侧轮询的停止请求标志 */
    volatile uint8_t  overrun;        /* FIFO 溢出计数标志 */
    volatile uint32_t cb_captured;    /* 回调累计收到的字节数 */
} g_nand_aud_ctx;

/* 下一个可用 block (对齐到 block 边界), 初值在 init 中赋值以归入 .bss */
static uint16_t g_next_start_block;

/* 上传去重与中断控制 (2026-10-20):
   s_last_up_ts   记录最近一次"全部包发送成功"的文件 timestamp, 联网重连补传时
                  同一文件不会重发第二遍;
   s_upload_abort 串口 $$audabort 置位, 上传循环在下一次 publish 前检查并中止 */
static uint32_t s_last_up_ts = 0;
static volatile bool s_upload_abort = false;

/* 音频 HAL 互斥信号量 (与 TTS 共享) */
qosa_sem_t g_audio_hal_mutex = QOSA_NULL;

/*===========================================================================
 *  内部函数
 ===========================================================================*/

/* 乒乓 RAM 缓冲 (参考 cx_tracker_app_new_g2/cx_aud_record_task.c 双缓冲策略):
   回调只做 memcpy 填缓冲, 满一个切换另一个; 编码与 NAND 落盘全部在任务上下文完成 */
#define CX_NAND_AUD_PB_SIZE  16384  /* PCM 16k/16bit/mono: 512ms 填满一个。
    演进: 4KB 单事件读不完→FIFO 滞留溢出; 8KB 在编码 RTF≈1.03 背压时仍会
    中途 space==0 break, 未消费完的 HIGH_LEVEL 事件不会重发 (水位持续高于
    阈值无新"越限"沿), 流假死 1 秒即被冻结检测 reopen (2026-10-30 实测 5.2s
    周期); 16KB ≥ 2 倍典型事件 (7.6KB), 只要有一个缓冲未塞满即可整吞事件 */
static uint8_t           s_pb[2][CX_NAND_AUD_PB_SIZE];
static volatile uint16_t s_pb_len[2];  /* 各缓冲已填字节数 */
static volatile uint8_t  s_pb_wr;      /* 回调当前填充的缓冲索引 */
static volatile uint8_t  s_pb_full;    /* 位标志: 该缓冲已满待任务排空 */

/* 调试计数 (2026-10-29 定位"open 成功但零回调"): 区分回调未触发 vs 触发但读空 */
static volatile uint32_t s_dbg_evt_hl;   /* FIFO_HIGH_LEVEL 事件次数 */
static volatile uint32_t s_dbg_evt_or;   /* FIFO_OVERRUN 事件次数 */
static volatile uint32_t s_dbg_evt_oth;  /* 其他 event_id 次数 */
static volatile uint32_t s_dbg_rd0;      /* stream_read 返回 <=0 次数 */

/* 录音回调: 仅读流 + 填乒乓缓冲, 不碰 NAND、不打印 */
static void cx_nand_aud_record_cb(void *arg) {
    qosa_aud_cb_param_t *event = arg;

    switch (event->event_id) {
    case QOSA_AUD_EVT_FIFO_HIGH_LEVEL: {
        s_dbg_evt_hl++;
        /* 【溢出根因修复 2026-10-19】原实现每事件只读一次且 clamp 到缓冲剩余
           空间, event->size 大于缓冲时残余数据滞留 FIFO; 若 SDK 不再重触发事件,
           FIFO 持续积累至 286720B 溢出 (~9 秒) → 被迫重开。官方 audio_demos
           把 OVERRUN 视为"消费方不再读取"的结束信号, 佐证持续排空可避免溢出。
           现改为循环读取, 直到读完 SDK 报告的 event->size 或缓冲满/读空。
           单次读取量始终 ≤ event->size, 不会让 stream_read 阻塞等待, 回调安全。
           仍保留 clamp 边界检查: 防止越界写踩坏内存 → 看门狗复位 */
        qosa_uint32_t remain = event->size;
        while (remain > 0) {
            uint8_t  idx   = s_pb_wr;
            uint16_t space = CX_NAND_AUD_PB_SIZE - s_pb_len[idx];
            if (space == 0) {
                break;  /* 两个缓冲都满且未排空, 残余数据留在 FIFO 等下一事件 */
            }
            qosa_uint32_t want = (remain > (qosa_uint32_t)space) ? (qosa_uint32_t)space : remain;
            qosa_int32_t ret = qcm_aud_stream_read(event->handle,
                                                   &s_pb[idx][s_pb_len[idx]], want);
            if (ret <= 0) {
                s_dbg_rd0++;
                break;  /* FIFO 已无数据 */
            }
            s_pb_len[idx] += (uint16_t)ret;
            g_nand_aud_ctx.cb_captured += (uint32_t)ret;
            remain -= (qosa_uint32_t)ret;
            if (s_pb_len[idx] >= CX_NAND_AUD_PB_SIZE) {
                s_pb_full |= (uint8_t)(1u << idx);
                s_pb_wr = (uint8_t)(idx ^ 1);   /* 切换乒乓 */
            }
        }
        break;
    }
    case QOSA_AUD_EVT_RECORD_FIFO_OVERRUN:
        s_dbg_evt_or++;
        g_nand_aud_ctx.overrun = 1;
        break;
    default:
        s_dbg_evt_oth++;
        break;
    }
}

/* 编码耗时统计 (1 tick = 1ms): 累计 cx_amr_enc_feed 总耗时, stop 行打印 e<ms>。
   判读: e < 实际录音时长 → 编码跟上实时; e > 录音时长 → 跟不上 (乒乓积压→
   回调读不进→FIFO 滞留→误判冻结 reopen 风暴), 需继续提速或加大缓冲 */
static uint32_t s_enc_ms;

/* 任务侧排空已满的乒乓缓冲 → AMR 编码 → 写入 NAND (任务上下文, 可安全做 Flash 操作) */
static void cx_nand_aud_drain_pb(void)
{
    uint8_t f = s_pb_full;
    uint8_t idx;
    for (idx = 0; idx < 2; idx++) {
        if (f & (uint8_t)(1u << idx)) {
            uint16_t len = s_pb_len[idx];
            if (len > 0) {
#if CX_NAND_AUD_RAW_PCM
                cx_nand_aud_write_data(s_pb[idx], len);
#else
                uint32_t t0 = qosa_get_system_tick_cnt();
                cx_amr_enc_feed(s_pb[idx], len);
                s_enc_ms += qosa_get_system_tick_cnt() - t0;
#endif
            }
            s_pb_len[idx] = 0;
            s_pb_full &= (uint8_t)~(1u << idx);
        }
    }
}

/* 获取指定 block 的起始页号 */
static uint16_t block_to_page(uint16_t block)
{
    return block * CX_NAND_AUD_PAGE_PER_BLOCK;
}

/* 获取指定页号所在的 block */
static uint16_t page_to_block(uint16_t page)
{
    return page / CX_NAND_AUD_PAGE_PER_BLOCK;
}

/* 写 header 到 NAND */
static int cx_nand_aud_write_header(void)
{
    /* 【实验B】2KB 局部数组改为 static: cx_audio_task 栈仅 4096,
       排除栈溢出干扰 (录音期间不会并发二次调用, static 安全) */
    static uint8_t hdr_buf[CX_NAND_AUD_PAGE_SIZE];
    memset(hdr_buf, 0xFF, sizeof(hdr_buf));
    memcpy(hdr_buf, &g_nand_aud_ctx.hdr, sizeof(cx_nand_aud_hdr_t));

    if (!W25_WriteData(hdr_buf, 0, g_nand_aud_ctx.header_page, CX_NAND_AUD_PAGE_SIZE)) {
        APP_DEBUG("write header failed, page=%u", g_nand_aud_ctx.header_page);
        return -1;
    }
    APP_DEBUG("hdr ok, fid=%u, pages=%u, len=%u, st=%u",
              g_nand_aud_ctx.hdr.file_id, g_nand_aud_ctx.hdr.page_count,
              g_nand_aud_ctx.hdr.total_len, g_nand_aud_ctx.hdr.status);
    return 0;
}

/* 擦除预定的 block 区域 */
static int cx_nand_aud_erase_blocks(uint16_t start_block, uint8_t block_count)
{
    int i;
    for (i = 0; i < block_count; i++) {
        uint16_t page = block_to_page(start_block + i);
        if (!W25_EraseBlock(page)) {
            APP_DEBUG("erase block %u failed (page=%u)", start_block + i, page);
            return -1;
        }
    }
    APP_DEBUG("erased %u blocks from block %u", block_count, start_block);
    return 0;
}

/*===========================================================================
 *  对外接口实现
 ===========================================================================*/

int cx_nand_aud_init(void)
{
    memset(&g_nand_aud_ctx, 0, sizeof(g_nand_aud_ctx));
    g_nand_aud_ctx.page_buf = QOSA_NULL;
    g_next_start_block = CX_NAND_AUD_START_BLOCK;

    /* 创建音频 HAL 互斥信号量 */
    if (g_audio_hal_mutex == QOSA_NULL) {
        if (qosa_sem_create(&g_audio_hal_mutex, 1) != QOSA_OK) {
            APP_DEBUG("create audio hal mutex failed");
            return -1;
        }
    }
    APP_DEBUG("nand audio init ok, mutex=%p", g_audio_hal_mutex);
    return 0;
}

/* ES8311 MIC PGA 增益: reg 0x16 bits[2:0] = 0~7 档, 每档 6dB, bit5 保持原厂置位。
   档位由 MQTT 指令 "mic_gain" 配置, 持久化于 systemset.aud_mic_gain (默认4=+24dB)。
   录音流打开后需重写一次, 防止 SDK 闭源 codec 驱动开流时复位 ADC 通路 */
void cx_nand_aud_set_mic_gain(void)
{
    qosa_uint8_t v = 0x20 | (systemset.aud_mic_gain & 0x07);
    qosa_i2c_write(CX_BOARD_AUDIO_CODEC_I2C_PORT, CX_TTS_ES8311_I2C_ADDR, 0x16, &v, 1);
}

int cx_nand_aud_start_record(void)
{
    uint16_t start_block;
    uint16_t header_page;

    if (g_nand_aud_ctx.recording) {
        APP_DEBUG("already recording");
        return -1;
    }

    /* 提前置录音标志(在等锁之前): audio task 收到消息起即视为录音中,
       使"录音开始"播报窗口内的按键走停止分支而非再次开始,
       防止重复播报与重复录音消息堆积 */
    g_nand_aud_ctx.stop_req = false;
    g_nand_aud_ctx.recording = true;

    /* 确保 NAND 已上电并完整初始化 (开机测试块结尾会 power_down) */
    w25n01gv_init();
    qosa_task_sleep_ms(10);
    /* 清除块保护 (上电/复位后默认 0x7C 全片写保护) */
    (void)w25n01gv_write_reg(W25X_ProtectionRegister, 0x00);
    qosa_task_sleep_ms(5);

    /* 获取音频 HAL 互斥锁 */
    if (g_audio_hal_mutex != QOSA_NULL) {
        qosa_sem_wait(g_audio_hal_mutex, QOSA_WAIT_FOREVER);
    }

    /* 播报/等锁窗口内用户已按停止: 取消本次录音 */
    if (g_nand_aud_ctx.stop_req) {
        if (g_audio_hal_mutex != QOSA_NULL) qosa_sem_release(g_audio_hal_mutex);
        g_nand_aud_ctx.recording = false;
        return -1;
    }

    /* 分配页缓冲区 */
    g_nand_aud_ctx.page_buf = (uint8_t *)qosa_malloc(CX_NAND_AUD_PAGE_SIZE);
    if (g_nand_aud_ctx.page_buf == QOSA_NULL) {
        APP_DEBUG("malloc page buf failed");
        g_nand_aud_ctx.recording = false;
        if (g_audio_hal_mutex != QOSA_NULL) qosa_sem_release(g_audio_hal_mutex);
        return -1;
    }
    memset(g_nand_aud_ctx.page_buf, 0, CX_NAND_AUD_PAGE_SIZE);

    /* 计算起始 block, 对齐到 block 边界。
       环形覆盖: 剩余连续空间放不下最大文件 (448 blocks) 时回绕到区首覆盖最旧数据,
       避免文件写到一半时 cur_page (uint16) 越过 65535 页硬上限回绕 */
    start_block = g_next_start_block;
    if ((uint32_t)start_block + CX_NAND_AUD_FILE_MAX_BLOCKS > W25N01G_BLOCK_NUM) {
        start_block = CX_NAND_AUD_START_BLOCK;
    }
    header_page = block_to_page(start_block);
    g_nand_aud_ctx.header_page = header_page;
    g_nand_aud_ctx.data_start_page = header_page + 1;
    g_nand_aud_ctx.cur_page = g_nand_aud_ctx.data_start_page;
    g_nand_aud_ctx.page_count = 0;
    g_nand_aud_ctx.total_len = 0;
    g_nand_aud_ctx.buf_offset = 0;
    g_nand_aud_ctx.file_id++;

    /* 擦除所需 block (header block + 数据 blocks) */
    if (cx_nand_aud_erase_blocks(start_block, CX_NAND_AUD_PRE_ERASE_BLOCKS) != 0) {
        APP_DEBUG("erase blocks failed");
        qosa_free(g_nand_aud_ctx.page_buf);
        g_nand_aud_ctx.page_buf = QOSA_NULL;
        g_nand_aud_ctx.recording = false;
        if (g_audio_hal_mutex != QOSA_NULL) qosa_sem_release(g_audio_hal_mutex);
        return -1;
    }

    /* 初始化 header */
    memset(&g_nand_aud_ctx.hdr, 0, sizeof(cx_nand_aud_hdr_t));
    g_nand_aud_ctx.hdr.magic = CX_NAND_AUD_MAGIC;
    g_nand_aud_ctx.hdr.version = CX_NAND_AUD_VERSION;
    g_nand_aud_ctx.hdr.hdr_len = sizeof(cx_nand_aud_hdr_t);
    g_nand_aud_ctx.hdr.timestamp = (uint32_t)time(NULL);
    g_nand_aud_ctx.hdr.file_id = g_nand_aud_ctx.file_id;
    g_nand_aud_ctx.hdr.start_page = g_nand_aud_ctx.data_start_page;
    g_nand_aud_ctx.hdr.page_count = 0;
    g_nand_aud_ctx.hdr.total_len = 0;
    g_nand_aud_ctx.hdr.status = CX_NAND_AUD_STATUS_RECORDING;
#if CX_NAND_AUD_RAW_PCM
    g_nand_aud_ctx.hdr.fmt = CX_NAND_AUD_FMT_PCM;     /* A/B 隔离: 裸 PCM 直存 */
#else
    g_nand_aud_ctx.hdr.fmt = CX_NAND_AUD_FMT_AMRNB;   /* 2026-10-29: AMR-NB MR475 编码存储 */
#endif
#if CX_NAND_AUD_RAW_PCM
    g_nand_aud_ctx.hdr.sample_rate = CX_NAND_AUD_STREAM_SAMPRATE; /* 裸 PCM 按采集率存 */
#else
    g_nand_aud_ctx.hdr.sample_rate = CX_NAND_AUD_SAMPRATE;        /* AMR-NB 8k */
#endif

    /* 注意: header 仅在停止时写一次。NAND 页不可重复编程 (位只能 1->0),
       若在开始也写 RECORDING、停止再写 COMPLETE, 读回值 = 两者按位与 (2&1=0),
       导致上传校验 status 失败 (实测 st=0)。录制中掉电则 header 保持擦除态
       (magic=0xFF), 该段数据自然作废, 下次录音会覆盖同区域 */

    /* 打开音频录制流
       SDK 录音流仍输出 PCM (AMRNB 仅用于播放), 由 cx_amr_enc 在任务侧实时编码为 AMR-NB MR475 */
    qosa_aud_stream_cfg_t stream_cfg = {0};
    stream_cfg.is_record = QOSA_TRUE;
    stream_cfg.samprate = CX_NAND_AUD_STREAM_SAMPRATE;
    stream_cfg.channels = 1;
    stream_cfg.sync_mode = QOSA_FALSE;
    stream_cfg.format = QOSA_AUD_FMT_PCM;
    stream_cfg.callback = (qosa_aud_callback_t)cx_nand_aud_record_cb;

    s_dbg_evt_hl = 0;
    s_dbg_evt_or = 0;
    s_dbg_evt_oth = 0;
    s_dbg_rd0 = 0;
    cx_nand_aud_dbg_heap("pre_open");
    qosa_int32_t ret = qcm_aud_stream_open(&stream_cfg, &g_nand_aud_ctx.aud_handle);
    mprintf("[NAUD] open=%d\r\n", ret);
    cx_nand_aud_dbg_heap("post_open");
    if (ret != 0) {
        APP_DEBUG("aud_stream_open failed, ret=%d", ret);
        qosa_free(g_nand_aud_ctx.page_buf);
        g_nand_aud_ctx.page_buf = QOSA_NULL;
        g_nand_aud_ctx.recording = false;
        if (g_audio_hal_mutex != QOSA_NULL) qosa_sem_release(g_audio_hal_mutex);
        return -1;
    }
    cx_nand_aud_set_mic_gain();

#if CX_NAND_AUD_RAW_PCM
    mprintf("[NAUD] RAW_PCM mode: amr enc skipped\r\n");
#else
    /* 初始化 AMR 编码器 (MR475): 排空路径 PCM→cx_amr_enc_feed→13B 帧→write_data 落 NAND */
    if (cx_amr_enc_init(cx_nand_aud_write_data) != 0) {
        mprintf("[NAUD] amr enc init FAILED\r\n");
        qcm_aud_stream_close(g_nand_aud_ctx.aud_handle, 1);
        g_nand_aud_ctx.aud_handle = QOSA_NULL;
        qosa_free(g_nand_aud_ctx.page_buf);
        g_nand_aud_ctx.page_buf = QOSA_NULL;
        g_nand_aud_ctx.recording = false;
        if (g_audio_hal_mutex != QOSA_NULL) qosa_sem_release(g_audio_hal_mutex);
        return -1;
    }
    cx_nand_aud_dbg_heap("post_amrinit");
#endif

    /* 初始化乒乓缓冲与控制标志 */
    s_pb_wr = 0;
    s_pb_len[0] = 0;
    s_pb_len[1] = 0;
    s_pb_full = 0;
    s_enc_ms = 0;
    g_nand_aud_ctx.cb_captured = 0;
    g_nand_aud_ctx.overrun = 0;

    /* 双缓冲轮询消费: 每 100ms 排空已满的乒乓缓冲写 NAND (任务上下文安全),
       最长 CX_NAND_AUD_MAX_RECORD_MS (5 分钟) 自动停止 (tick 计时), 每 2 秒打印累计字节数用于判读数据通路。
       【溢出根因假设 2026-10-19】此前每段 ~9 秒必触发 FIFO_OVERRUN, 疑为回调
       单次读取 clamp 后残余数据滞留 FIFO 所致 (官方 audio_demos 把 OVERRUN
       定义为"消费方停止读取"的信号)。回调已改为循环读完 event->size, 若假设
       成立则 60 秒内不再出现 [NAUD] reopen, 丢失率归零。
       【重开逻辑降级为兜底】若循环读仍不能避免溢出: overrun 置位后 100ms 内
       关流重开, 另以 1 秒无新数据兜底检测无事件的静默冻结, 重开继续录同一文件。
       【方案A 已否决】qcm_aud_record_file 实测不支持 AMRNB (落盘文件头为
       RIFF/WAV), 且 3 秒即报 RECORD_ERR + FIFO_OVERRUN, 死得更快 (2026-10-19)。
       【启动宽限】实测 open 后回调首包数据约需 1.2 秒 (codec 预热+FIFO 达
       high-level 才回调), 故每次 open 后 2 秒内不做冻结检测, 否则会把正常
       启动的流误杀形成 1 秒周期重开风暴 (2026-10-14 实测)。连续 5 次重开
       仍无数据则熔断退出, 防止重开风暴 */
    {
        uint16_t loops = 0;
        uint32_t last_cap = 0;
        uint16_t last_cap_loop = 0;
        uint16_t grace_until = 20;  /* open 后 2 秒启动宽限 */
        uint8_t empty_reopens = 0;  /* 连续无数据的重开次数 */
        uint32_t start_tick = qosa_get_system_tick_cnt();  /* 1 tick = 1ms */
        /* 时长上限按 tick 计时; loops 仅用于宽限/冻结检测 (uint16 回绕差值比较仍有效) */
        while (!g_nand_aud_ctx.stop_req &&
               (uint32_t)(qosa_get_system_tick_cnt() - start_tick) < CX_NAND_AUD_MAX_RECORD_MS) {
            qosa_task_sleep_ms(100);
            loops++;
            cx_nand_aud_drain_pb();
            /* cap 累计打印已移除 (FLASH 溢出裁剪 2026-10-19, 采集速率可由 stop 行的 c 值判读) */
            if (g_nand_aud_ctx.cb_captured != last_cap) {
                last_cap = g_nand_aud_ctx.cb_captured;
                last_cap_loop = loops;
                empty_reopens = 0;
            } else if (loops >= grace_until &&
                       (g_nand_aud_ctx.overrun ||   /* SDK 已报溢出: 100ms 内立即重开 */
                        /* 兜底: 无事件的静默冻结。2026-10-30 增加消费侧空闲条件:
                           乒乓缓冲尚有数据 = 编码背压 (消费不过来), 不是流冻结,
                           此时重开会丢弃 FIFO 内 ~8.7s 音频, 必须等待排空;
                           真冻结时缓冲很快排空, 检测仍然生效 */
                        (s_pb_full == 0 && s_pb_len[0] == 0 && s_pb_len[1] == 0 &&
                         (uint16_t)(loops - last_cap_loop) >= 10))) {
                if (empty_reopens >= 5) {
                    mprintf("[NAUD] reopen dead hl%u or%u ot%u rd0%u\r\n",
                            s_dbg_evt_hl, s_dbg_evt_or, s_dbg_evt_oth, s_dbg_rd0);
                    break;
                }
                empty_reopens++;
                last_cap_loop = loops;
                g_nand_aud_ctx.overrun = 0;
                if (g_nand_aud_ctx.aud_handle != QOSA_NULL) {
                    qcm_aud_stream_close(g_nand_aud_ctx.aud_handle, 1);
                    g_nand_aud_ctx.aud_handle = QOSA_NULL;
                    qosa_task_sleep_ms(20);
                }
                mprintf("[NAUD] reopen\r\n");
                if (qcm_aud_stream_open(&stream_cfg, &g_nand_aud_ctx.aud_handle) != 0) {
                    break;
                }
                cx_nand_aud_set_mic_gain();
                grace_until = (uint16_t)(loops + 20);
            }
        }
    }

    /* 自动停止 (5 分钟上限或重开熔断): 补播"关闭录音"播报。
       手动停止时按键任务已投递同一条消息, 此处不重复;
       TTS 任务会阻塞等待音频 HAL 互斥锁, 待本函数收尾释放锁后才发声, 无并发风险 */
    if (!g_nand_aud_ctx.stop_req) {
        SendMsg2AudioForTTSKey(AUDIO_TTS_AUD_SWITCH_OFF, 0);
    }

    /* 关闭音频流 (此后回调不再触发)；重开失败 break 时句柄可能为 NULL */
    if (g_nand_aud_ctx.aud_handle != QOSA_NULL) {
        qcm_aud_stream_close(g_nand_aud_ctx.aud_handle, 1);
        g_nand_aud_ctx.aud_handle = NULL;
    }
    qosa_task_sleep_ms(100);

    /* 排空未满的乒乓缓冲残余 PCM → 编码 */
    {
        uint8_t idx;
        for (idx = 0; idx < 2; idx++) {
            if (s_pb_len[idx] > 0) {
#if CX_NAND_AUD_RAW_PCM
                cx_nand_aud_write_data(s_pb[idx], s_pb_len[idx]);
#else
                uint32_t t0 = qosa_get_system_tick_cnt();
                cx_amr_enc_feed(s_pb[idx], s_pb_len[idx]);
                s_enc_ms += qosa_get_system_tick_cnt() - t0;
#endif
                s_pb_len[idx] = 0;
            }
        }
        s_pb_full = 0;
    }

#if !CX_NAND_AUD_RAW_PCM
    /* 残余样本 (<160) 补零编码为尾帧, 随后释放编码器 */
    cx_amr_enc_flush();
    cx_amr_enc_deinit();
#endif

    /* 写剩余页缓冲区数据 */
    if (g_nand_aud_ctx.buf_offset > 0) {
        /* 填充剩余空间为 0xFF */
        memset(g_nand_aud_ctx.page_buf + g_nand_aud_ctx.buf_offset,
               0xFF, CX_NAND_AUD_PAGE_SIZE - g_nand_aud_ctx.buf_offset);
        if (!W25_WriteData(g_nand_aud_ctx.page_buf, 0,
                           g_nand_aud_ctx.cur_page, CX_NAND_AUD_PAGE_SIZE)) {
            APP_DEBUG("write last page failed, page=%u", g_nand_aud_ctx.cur_page);
        } else {
            g_nand_aud_ctx.page_count++;
            g_nand_aud_ctx.total_len += g_nand_aud_ctx.buf_offset;
            g_nand_aud_ctx.cur_page++;
        }
    }

    /* 更新 header: status=COMPLETE */
    g_nand_aud_ctx.hdr.page_count = g_nand_aud_ctx.page_count;
    g_nand_aud_ctx.hdr.total_len = g_nand_aud_ctx.total_len;
    g_nand_aud_ctx.hdr.status = CX_NAND_AUD_STATUS_COMPLETE;
    cx_nand_aud_write_header();

    /* 录音结束即触发上传 (对齐 g2: 停止后投递 SEND_OLD_AUD),
       由独立 cx_aud_upload_task 消费, 不阻塞本任务 */
    SendMsg2MqttForAudData();

    /* 更新下一个起始 block (对齐到 block 边界);
       超出环形区 (block 1..1023) 则回绕, 录满后覆盖最旧数据 (已即时上传, 覆盖安全) */
    g_next_start_block = page_to_block(g_nand_aud_ctx.cur_page) + 1;
    if (g_next_start_block >= W25N01G_BLOCK_NUM) {
        g_next_start_block = CX_NAND_AUD_START_BLOCK;  /* 回绕 */
    }

    /* 释放页缓冲区 */
    if (g_nand_aud_ctx.page_buf != QOSA_NULL) {
        qosa_free(g_nand_aud_ctx.page_buf);
        g_nand_aud_ctx.page_buf = QOSA_NULL;
    }

    g_nand_aud_ctx.recording = false;

    /* 释放音频 HAL 互斥锁 */
    if (g_audio_hal_mutex != QOSA_NULL) {
        qosa_sem_release(g_audio_hal_mutex);
    }

    /* 关键节点无条件打印 (APP_DEBUG 已关闭): c=回调累计字节 p=页数 o=1 表示 FIFO 溢出,
       e=AMR 编码累计耗时 ms (与录音总时长比较判读编码是否跟上实时) */
    mprintf("[NAUD] stop f%u c%u p%u o%u hl%u rd0%u e%u\r\n",
            g_nand_aud_ctx.hdr.file_id, g_nand_aud_ctx.cb_captured,
            g_nand_aud_ctx.hdr.page_count, g_nand_aud_ctx.overrun,
            s_dbg_evt_hl, s_dbg_rd0, s_enc_ms);
    return 0;
}

int cx_nand_aud_write_data(uint8_t *data, uint16_t len)
{
    uint16_t remain = len;
    uint16_t offset = 0;

    if (!g_nand_aud_ctx.recording || g_nand_aud_ctx.page_buf == QOSA_NULL) {
        return -1;
    }

    while (remain > 0) {
        uint16_t space = CX_NAND_AUD_PAGE_SIZE - g_nand_aud_ctx.buf_offset;
        uint16_t copy_len = (remain > space) ? space : remain;

        memcpy(g_nand_aud_ctx.page_buf + g_nand_aud_ctx.buf_offset,
               data + offset, copy_len);
        g_nand_aud_ctx.buf_offset += copy_len;
        offset += copy_len;
        remain -= copy_len;

        /* 缓冲区满, 写入 NAND */
        if (g_nand_aud_ctx.buf_offset >= CX_NAND_AUD_PAGE_SIZE) {
            if (!W25_WriteData(g_nand_aud_ctx.page_buf, 0,
                               g_nand_aud_ctx.cur_page, CX_NAND_AUD_PAGE_SIZE)) {
                APP_DEBUG("write page failed, page=%u", g_nand_aud_ctx.cur_page);
                return -1;
            }
            g_nand_aud_ctx.page_count++;
            g_nand_aud_ctx.total_len += CX_NAND_AUD_PAGE_SIZE;
            g_nand_aud_ctx.cur_page++;
            g_nand_aud_ctx.buf_offset = 0;

            /* 检查是否超出预擦除范围: 仅当 cur_page 恰好落在新 block 首页时才按需擦除该 block。
               【重开风暴根因 2026-10-19】原条件在越过预擦除边界 (block 17) 后恒成立,
               导致每写一页都重复擦除正在写入的 block:
               1. 每页多付 W25_EraseBlock 的 ~40ms 固定延时, 排空循环从 ~100ms 拖慢到
                  ~500ms, 乒乓缓冲 (16KB, 0.5s 即满) 来不及排空 → 回调读不完 FIFO →
                  SDK 不再触发事件 → 被"1 秒无新数据"静默冻结兜底误判为流冻结,
                  每 ~4 秒重开一次 (实测 reopen 周期 4.076s, 每周期仅收 49152B, 丢 62%);
               2. 更严重: 刚写入 block 内的页被下一次擦除清掉, 边界之后的录音数据全部损坏。
               实测佐证: 前 63 秒 (预擦除区内) 采集速率恒为满速 32KB/s、零 reopen 零溢出,
               说明循环排空本身有效, 风暴起点恰在 cap=2095104 (1023 页 = block 16 末尾)。 */
            uint16_t cur_block = page_to_block(g_nand_aud_ctx.cur_page);
            uint16_t start_block = page_to_block(g_nand_aud_ctx.header_page);
            if ((g_nand_aud_ctx.cur_page % CX_NAND_AUD_PAGE_PER_BLOCK) == 0 &&
                cur_block >= start_block + CX_NAND_AUD_PRE_ERASE_BLOCKS) {
                /* 擦除下一个 block */
                if (!W25_EraseBlock(block_to_page(cur_block))) {
                    APP_DEBUG("erase next block %u failed", cur_block);
                }
            }
        }
    }
    return 0;
}

int cx_nand_aud_stop_record(void)
{
    /* 幂等: 停止已请求过 (收尾尚未完成) 时重复调用不再受理,
       防止按键抖动在 ~200ms 收尾窗口内触发多次"录音结束"播报 */
    if (!g_nand_aud_ctx.recording || g_nand_aud_ctx.stop_req) {
        APP_DEBUG("not recording");
        return -1;
    }
    /* 仅置标志, 由 start_record 内的轮询任务在 100ms 内感知并完成收尾 */
    g_nand_aud_ctx.stop_req = true;
    return 0;
}

/* 上传缓冲: 13B 帧头 + 6 页音频 (12301B)。
   大包对齐 g2 思路 (13KB/包): 取 13KB 内最大整页数 6页=12288B,
   保证"整页读取+页号步进"不产生跨页重复数据 (13312 非 2KB 整数倍)。
   publish 路径 payload 指针直接进 qcm_mqtt 堆拷贝, 不受 AMC_PUB_LENGTH_MAX 约束 */
#define CX_NAND_AUD_UP_HDR_LEN   13
#define CX_NAND_AUD_UP_DATA_LEN  (6 * CX_NAND_AUD_PAGE_SIZE)   /* 12288B/包 */
static uint8_t s_up_buf[CX_NAND_AUD_UP_HDR_LEN + CX_NAND_AUD_UP_DATA_LEN];

int cx_nand_aud_upload(void)
{
    cx_nand_aud_hdr_t hdr;
    uint32_t total_len;

    /* 确保 NAND 已上电并完整初始化 (开机测试块结尾会 power_down) */
    w25n01gv_init();
    qosa_task_sleep_ms(10);
    /* 清除块保护 (上电/复位后默认 0x7C 全片写保护) */
    (void)w25n01gv_write_reg(W25X_ProtectionRegister, 0x00);
    qosa_task_sleep_ms(5);

    /* 读取 header */
    uint8_t hdr_read[CX_NAND_AUD_PAGE_SIZE];
    memset(hdr_read, 0xFF, sizeof(hdr_read));
    if (!W25_ReadData(hdr_read, 0, g_nand_aud_ctx.header_page, CX_NAND_AUD_PAGE_SIZE)) {
        APP_DEBUG("read header failed, page=%u", g_nand_aud_ctx.header_page);
        return -1;
    }
    memcpy(&hdr, hdr_read, sizeof(cx_nand_aud_hdr_t));

    if (hdr.magic != CX_NAND_AUD_MAGIC) {
        mprintf("[NAUD] up:magic=%x\r\n", hdr.magic);
        return -1;
    }
    if (hdr.status != CX_NAND_AUD_STATUS_COMPLETE) {
        mprintf("[NAUD] up:st=%u\r\n", hdr.status);
        return -1;
    }
    total_len = hdr.total_len;
    /* 上传开始打印已并入 "up done" 行 (FLASH 溢出裁剪 2026-10-19) */

    /* 本文件已完整上传过 (timestamp 相同) 则跳过: 重连补传钩子每次都触发,
       靠此去重避免 A/B 等已成功文件被反复重发 */
    if (hdr.timestamp == s_last_up_ts) {
        mprintf("[NAUD] up:skip\r\n");
        return 0;
    }
    s_upload_abort = false;

    /* 空录音无需上传 (不回写 header: NAND 页不可重复编程) */
    if (total_len == 0 || hdr.page_count == 0) {
        return 0;
    }

    /* 每包合并 6 页 (12KB) 数据, 按帧格式 (13B 帧头 + 数据) 上传到 /11/<SN>/amr,
       大包减少 QoS1 往返次数 (30min PCM 约 4900 包) */
    {
        uint32_t offset = 0;
        uint16_t page = hdr.start_page;
        uint8_t  send_cnt = 0;
        uint16_t pkt_cnt = 0;
        int ret = 0;

        while (offset < total_len) {
            uint32_t remain = total_len - offset;
            int dlen = (remain > CX_NAND_AUD_UP_DATA_LEN) ?
                       CX_NAND_AUD_UP_DATA_LEN : (int)remain;
            uint16_t pages = (uint16_t)((dlen + CX_NAND_AUD_PAGE_SIZE - 1) /
                                        CX_NAND_AUD_PAGE_SIZE);
            uint16_t i;

            for (i = 0; i < pages; i++) {
                if (!W25_ReadData(s_up_buf + CX_NAND_AUD_UP_HDR_LEN +
                                  i * CX_NAND_AUD_PAGE_SIZE,
                                  0, page + i, CX_NAND_AUD_PAGE_SIZE)) {
                    ret = -1;
                    break;
                }
            }
            if (ret) break;

            memset(s_up_buf, 0, CX_NAND_AUD_UP_HDR_LEN);
            memcpy(&s_up_buf[0], &hdr.timestamp, 4);  /* [0-3] 文件时间戳 */
            memcpy(&s_up_buf[4], &dlen, 4);           /* [4-7] 本包数据长度 */
            s_up_buf[8] = send_cnt++;                 /* [8] 包序号低字节 */
            s_up_buf[9] = (offset == 0) ? 0xf0 :      /* [9] 首包 */
                          ((offset + (uint32_t)dlen >= total_len) ? 0x0f : 0x00); /* 末包 */
            s_up_buf[10] = 1;                         /* [10] 历史数据 */

            if (s_upload_abort) {
                mprintf("[NAUD] up:abort@%u\r\n", pkt_cnt);
                ret = -2;
                break;
            }

            if (MqttPubUserAmrAudioData(s_up_buf, dlen + CX_NAND_AUD_UP_HDR_LEN) != 0) {
                mprintf("[NAUD] up:pubfail@%u\r\n", pkt_cnt);
                ret = -1;
                break;
            }
            offset += (uint32_t)dlen;
            page += pages;
            pkt_cnt++;

            /* 流控: publish 内部同步等待 PUBACK, 在途最多 1 包, 无缓冲堆积;
               仅每 25 包 (约 300KB) 让出 100ms 避免饿死其它任务 */
            if ((pkt_cnt % 25) == 0) qosa_task_sleep_ms(100);
        }

        /* 整段录音上传结束提示 (含失败退出), 逐包不再打印 */
        mprintf("[NAUD] up done f%u pkts%u r%d\r\n", hdr.file_id, pkt_cnt, ret);

        /* 全部包发送成功: 记录时间戳, 后续重连补传自动跳过此文件 */
        if (ret == 0) {
            s_last_up_ts = hdr.timestamp;
        }

        /* 不回写 header (NAND 页不可重复编程): 失败时页上仍是 COMPLETE,
           下次触发自动重传; 成功后该文件不再被读取 (上传只认最新 header) */
        return ret;
    }
}

bool cx_nand_aud_is_recording(void)
{
    return g_nand_aud_ctx.recording;
}

void cx_nand_aud_abort_upload(void)
{
    s_upload_abort = true;
}

void cx_nand_aud_clear_all(void)
{
    uint16_t b;
    uint16_t cleared = 0;

    /* 录音进行中不清: 会摧毁正在写入的文件与写指针 */
    if (cx_nand_aud_is_recording()) {
        mprintf("[NAUD] clr:rec skip\r\n");
        return;
    }

    w25n01gv_init();
    qosa_task_sleep_ms(10);
    (void)w25n01gv_write_reg(W25X_ProtectionRegister, 0x00);
    qosa_task_sleep_ms(5);

    /* 逐块擦除整个录音环形区 (每块 ~40ms, 共 ~40s, 在上传任务上下文执行) */
    for (b = CX_NAND_AUD_START_BLOCK; b < W25N01G_BLOCK_NUM; b++) {
        if (!W25_EraseBlock(block_to_page(b))) {
            APP_DEBUG("clr erase block %u failed", b);
        }
        cleared++;
        if ((cleared % 128) == 0) {
            mprintf("[NAUD] clr:%u\r\n", cleared);
        }
    }

    g_next_start_block = CX_NAND_AUD_START_BLOCK;
    g_nand_aud_ctx.header_page = 0xFFFF;  /* 无有效文件, 后续上传读头失败自然返回 */
    s_last_up_ts = 0;
    mprintf("[NAUD] clr done blk%u\r\n", cleared);
}

/*===========================================================================
 *  NAND 读写自检
 *  在录音区起始 block (block 1) 做: 擦除 -> 写 pattern -> 读回逐字节校验
 *  不依赖麦克风/MQTT, 仅验证 W25_EraseBlock/W25_WriteData/W25_ReadData 通路
 *  【Flash 余量紧张】NAND 读写已于 2026-10-13 验证通过, 自检体暂时屏蔽;
 *  需复测 $$nandtest 时将下方 #if 0 改为 #if 1 即可恢复
 ===========================================================================*/
void cx_nand_aud_selftest(void)
{
#if 0
    uint8_t *wbuf, *rbuf;
    uint16_t page0 = CX_NAND_AUD_START_BLOCK * CX_NAND_AUD_PAGE_PER_BLOCK; /* block1 首页 */
    uint16_t i, pass = 0, fail = 0;

    mprintf("[NAND_ST] start, test block=%u page=%u\r\n", CX_NAND_AUD_START_BLOCK, page0);

    /* 开机测试块结尾会 W25_power_down() 拉低 RST;
       仅拉高 RST 不足以恢复, 需完整重初始化 (pinmux+SPI+RST 复位时序) */
    w25n01gv_init();
    qosa_task_sleep_ms(10);

    /* 清除块保护: 该芯片上电/复位后保护寄存器默认 0x7C (全片写保护), 必须显式解除 */
    (void)w25n01gv_write_reg(W25X_ProtectionRegister, 0x00);
    qosa_task_sleep_ms(5);

    /* 诊断: 读 JEDEC ID, 应为 0xEF 0xAA 0x21; 全 00 或全 FF 说明 SPI 不通 */
    mprintf("[NAND_ST] id check: 0x%06x (exp 0xEFAA21)\r\n", (uint32_t)W25_ReadID());

    wbuf = (uint8_t *)qosa_malloc(CX_NAND_AUD_PAGE_SIZE);
    rbuf = (uint8_t *)qosa_malloc(CX_NAND_AUD_PAGE_SIZE);
    if (wbuf == QOSA_NULL || rbuf == QOSA_NULL) {
        mprintf("[NAND_ST] malloc fail\r\n");
        if (wbuf) qosa_free(wbuf);
        if (rbuf) qosa_free(rbuf);
        return;
    }

    mprintf("[NAND_ST] malloc ok\r\n");

    /* 擦除前打印状态/保护寄存器, 定位写保护或上次操作残留错误 */
    mprintf("[NAND_ST] status=0x%02x protect=0x%02x\r\n",
            w25n01gv_read_reg(W25X_StatusRegister),
            w25n01gv_read_reg(W25X_ProtectionRegister));

    /* 1. 擦除整个 block */
    mprintf("[NAND_ST] erase start page=%u\r\n", page0);
    if (!W25_EraseBlock(page0)) {
        mprintf("[NAND_ST] ERASE FAIL\r\n");
        qosa_free(wbuf); qosa_free(rbuf);
        return;
    }
    mprintf("[NAND_ST] erase ok\r\n");

    /* 2. 擦除后读回应全 0xFF */
    memset(rbuf, 0, CX_NAND_AUD_PAGE_SIZE);
    if (!W25_ReadData(rbuf, 0, page0, CX_NAND_AUD_PAGE_SIZE)) {
        mprintf("[NAND_ST] READ FAIL (after erase)\r\n");
        qosa_free(wbuf); qosa_free(rbuf);
        return;
    }
    for (i = 0; i < CX_NAND_AUD_PAGE_SIZE; i++) {
        if (rbuf[i] != 0xFF) { fail++; if (fail <= 4) mprintf("[NAND_ST] erase@%u=0x%02x not FF\r\n", i, rbuf[i]); }
    }
    mprintf("[NAND_ST] erased blank check: %s (bad=%u)\r\n", fail ? "FAIL" : "PASS", fail);

    /* 3. 写递增 pattern 到 3 页 */
    for (uint16_t pg = 0; pg < 3; pg++) {
        for (i = 0; i < CX_NAND_AUD_PAGE_SIZE; i++) {
            wbuf[i] = (uint8_t)((i + pg * 0x5A) & 0xFF);
        }
        if (!W25_WriteData(wbuf, 0, page0 + pg, CX_NAND_AUD_PAGE_SIZE)) {
            mprintf("[NAND_ST] WRITE FAIL page=%u\r\n", page0 + pg);
            qosa_free(wbuf); qosa_free(rbuf);
            return;
        }
    }
    mprintf("[NAND_ST] write 3 pages ok\r\n");

    /* 4. 逐页读回校验 */
    for (uint16_t pg = 0; pg < 3; pg++) {
        memset(rbuf, 0, CX_NAND_AUD_PAGE_SIZE);
        if (!W25_ReadData(rbuf, 0, page0 + pg, CX_NAND_AUD_PAGE_SIZE)) {
            mprintf("[NAND_ST] READ FAIL page=%u\r\n", page0 + pg);
            fail++;
            continue;
        }
        pass = 0;
        for (i = 0; i < CX_NAND_AUD_PAGE_SIZE; i++) {
            if (rbuf[i] == (uint8_t)((i + pg * 0x5A) & 0xFF)) pass++;
            else if (fail < 4) { mprintf("[NAND_ST] pg%u@%u got 0x%02x exp 0x%02x\r\n", pg, i, rbuf[i], (uint8_t)((i + pg*0x5A)&0xFF)); fail++; }
        }
        mprintf("[NAND_ST] page %u verify: %u/%u match\r\n", page0 + pg, pass, CX_NAND_AUD_PAGE_SIZE);
    }

    mprintf("[NAND_ST] done, fail=%u -> %s\r\n", fail, fail ? "FAIL" : "PASS");
    qosa_free(wbuf);
    qosa_free(rbuf);
#else
    mprintf("[NAND_ST] off\r\n");
#endif
}
