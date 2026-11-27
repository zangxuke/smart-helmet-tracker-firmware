/*
 * cx_amr_enc.c - PCM(16k/16bit/mono) -> AMR-NB MR475 编码胶水层
 *
 * 编码器: libtwamr (gsm-codec-lib-r6, 3GPP TS 26.073 参考代码整理版),
 * 与 Linux 上验证通过的 twamr-encode-r 使用同一 API 序列:
 *   amr_encoder_create(dtx,vad2) -> amr_encode_frame(MR475) -> amr_frame_to_ietf
 *
 * 数据流 (对齐 twamr-encode-r 的 robe/s16be 输入):
 *   SDK 录音流 16kHz s16le 字节流
 *     -> 按小端还原为 int16 样本
 *     -> 2:1 抽取 (相邻两点平均, 兼作简易抗混叠) 得 8kHz 样本
 *     -> 送入编码器
 *   说明: 编码器入参是 int16_t 样本而非字节流, "换为大端(s16be)" 仅在字节→样本
 *   还原时体现 —— 与 Linux 链路 "s16le 字节 → 字节序翻转为 s16be → robe_get_pcm_block
 *   按大端读回 (dp[0]<<8|dp[1])" 得到完全相同的样本值, 故此处直接按小端还原即等价,
 *   无需中间字节翻转步骤。
 *   每累积 160 样本 (20ms@8k) 编码一帧, amr_frame_to_ietf 输出 RFC 4867 IF1
 *   存储帧 (1B ToC=0x04 + 12B 载荷 = 13B)。dtx=0: 帧型恒为 TX_SPEECH_GOOD,
 *   输出恒 13B。仅在录音任务上下文调用, 无锁。
 */

#include "cx_amr_enc.h"
#include "tw_amr.h"
#include <stdlib.h>

#define CX_AMR_FRAME_SAMPLES   160   /* 20ms @ 8kHz */
#define CX_AMR_FRAME_BYTES     13    /* MR475 speech: ToC + 12B payload */

static struct amr_encoder_state *s_enc;
static struct amr_param_frame   s_frame;
static cx_amr_enc_out_cb        s_cb;
static int16_t         s_acc[CX_AMR_FRAME_SAMPLES]; /* PCM 样本累积缓冲 */
static uint16_t        s_cnt;                       /* 已累积样本数 */
static uint8_t         s_out[CX_AMR_FRAME_BYTES];
static uint8_t         s_carry;                     /* 奇数字节残留 (低字节) */
static uint8_t         s_has_carry;
static int16_t         s_dec_hold;                  /* 16k→8k 抽取: 相邻对的第一个样本 */
static uint8_t         s_dec_phase;                 /* 0=待收第一个点, 1=待收第二个点 */

static void cx_amr_enc_encode_frame(void)
{
    unsigned n;

    if (s_enc == QOSA_NULL || s_cb == QOSA_NULL) {
        return;
    }
    amr_encode_frame(s_enc, MR475, s_acc, &s_frame);
    n = amr_frame_to_ietf(&s_frame, s_out);
    if (n == CX_AMR_FRAME_BYTES) {
        s_cb(s_out, (uint16_t)n);
    }
    /* dtx=0 时不会走到 SID/NO_DATA 分支; 若 n!=13 该帧丢弃 (防御) */
}

int cx_amr_enc_init(cx_amr_enc_out_cb cb)
{
    if (s_enc != QOSA_NULL) {
        cx_amr_enc_deinit();
    }
    s_enc = amr_encoder_create(0, 0); /* dtx=0, vad1: 恒定 MR475 语音帧 */
    if (s_enc == QOSA_NULL) {
        return -1;
    }
    s_cb        = cb;
    s_cnt       = 0;
    s_carry     = 0;
    s_has_carry = 0;
    s_dec_hold  = 0;
    s_dec_phase = 0;
    return 0;
}

void cx_amr_enc_feed(const uint8_t *pcm, uint16_t len)
{
    uint16_t i;

    if (s_enc == QOSA_NULL || pcm == QOSA_NULL) {
        return;
    }

    for (i = 0; i < len; ) {
        int16_t smp;

        if (s_has_carry) {
            /* 上次残留低字节 + 本次首字节组成一个小端样本 */
            smp = (int16_t)((uint16_t)s_carry | ((uint16_t)pcm[i] << 8));
            s_has_carry = 0;
            i++;
        } else {
            if (i + 1 >= len) {
                s_carry     = pcm[i];
                s_has_carry = 1;
                break;
            }
            smp = (int16_t)((uint16_t)pcm[i] | ((uint16_t)pcm[i + 1] << 8));
            i += 2;
        }

        /* 2:1 抽取 16k→8k: 两点平均 */
        if (s_dec_phase == 0) {
            s_dec_hold  = smp;
            s_dec_phase = 1;
            continue;
        }
        s_dec_phase = 0;
        s_acc[s_cnt++] = (int16_t)(((int32_t)s_dec_hold + (int32_t)smp) >> 1);
        if (s_cnt >= CX_AMR_FRAME_SAMPLES) {
            cx_amr_enc_encode_frame();
            s_cnt = 0;
        }
    }
}

void cx_amr_enc_flush(void)
{
    if (s_enc == QOSA_NULL) {
        return;
    }
    if (s_dec_phase) {
        s_acc[s_cnt++] = s_dec_hold; /* 尾部不足一对, 单点直接输出 */
        s_dec_phase = 0;
    }
    if (s_has_carry) {
        s_acc[s_cnt++] = (int16_t)s_carry; /* 高字节按 0 补齐 */
        s_has_carry = 0;
    }
    if (s_cnt > 0) {
        while (s_cnt < CX_AMR_FRAME_SAMPLES) {
            s_acc[s_cnt++] = 0; /* 补零尾帧 */
        }
        cx_amr_enc_encode_frame();
        s_cnt = 0;
    }
}

void cx_amr_enc_deinit(void)
{
    if (s_enc != QOSA_NULL) {
        free(s_enc);
        s_enc = QOSA_NULL;
    }
    s_cb        = QOSA_NULL;
    s_cnt       = 0;
    s_carry     = 0;
    s_has_carry = 0;
    s_dec_hold  = 0;
    s_dec_phase = 0;
}
