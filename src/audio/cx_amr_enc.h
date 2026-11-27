#ifndef __CX_AMR_ENC_H__
#define __CX_AMR_ENC_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "qosa_def.h"

/* AMR-NB MR475 编码胶水层:
   输入 16kHz/16bit/mono PCM 字节流 (SDK 录音流仅支持 16k), 内部 2:1 抽取到 8kHz,
   每累积 160 样本(20ms) 编码一帧,
   输出 IF2 格式 13 字节帧 (1B ToC=0x04 + 12B 载荷), 经回调写出。
   仅在录音任务上下文调用 (与乒乓缓冲排空同线程), 内部无锁。 */

/* 帧输出回调: data/len 为完整 AMR 帧流片段 (len 为 13 的整数倍)。
   签名与 cx_nand_aud_write_data 一致, 可直接传入。 */
typedef int (*cx_amr_enc_out_cb)(uint8_t *data, uint16_t len);

/* 初始化编码器与回调。返回 0 成功, -1 失败 */
int cx_amr_enc_init(cx_amr_enc_out_cb cb);

/* 馈入 PCM (int16 小端字节流)。len 为字节数, 奇数尾字节自动并入下次 */
void cx_amr_enc_feed(const uint8_t *pcm, uint16_t len);

/* 残余样本 (<160) 补零编码为最后一帧并输出, 复位累积状态 */
void cx_amr_enc_flush(void);

/* 释放编码器实例 */
void cx_amr_enc_deinit(void);

#ifdef __cplusplus
}
#endif

#endif /* __CX_AMR_ENC_H__ */
