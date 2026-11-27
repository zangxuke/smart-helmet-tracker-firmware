
#include <stdio.h>
#include <stdlib.h>

#include "qosa_sys.h"
#ifdef QOSA_LPM_SUPPORT
#include "qosa_lpm.h"
#endif

#include "cx_uart.h"

#include "cx_v7_dfu.h"
#include "cx_uwb_ota.h"
#include "cx_v7_dfu_uart.h"
#include "cx_v7_ftp_fota.h"
#include "cx_uwb_control.h"

#include "cx_auto_config.h"
#include "cx_protocol_json.h"

// 升级期间禁止休眠
#ifdef QOSA_LPM_SUPPORT
static qosa_handle s_uwb_lpm_handle = QOSA_NULL;
#endif

static void cx_uwb_disable_sleep(void)
{
#ifdef QOSA_LPM_SUPPORT
    if (s_uwb_lpm_handle == QOSA_NULL) {
        qosa_lpm_app_vote_new_handle("cx_uwb", &s_uwb_lpm_handle);
    }
    qosa_lpm_app_vote_disable(s_uwb_lpm_handle);
#endif
}

// 升级结束后恢复休眠
static void cx_uwb_enable_sleep(void)
{
#ifdef QOSA_LPM_SUPPORT
    if (s_uwb_lpm_handle != QOSA_NULL) {
        qosa_lpm_app_vote_enable(s_uwb_lpm_handle);
    }
#endif
}

// 进度回调函数
static void dfu_progress_callback(uint32_t done, uint32_t total) {
    int percent = (total > 0) ? (int)((done * 100) / total) : 0;
    mprintf("\rUploading: %lu/%lu bytes (%d%%)", done, total, percent);

}

// 打印设备信息
static void print_device_info(const dfu_device_info_t* info) {
    if (!info) return;

    mprintf("Device Information:\n");
    mprintf("  Bootloader:\n");
    mprintf("    Git ID:   0x%08X\n", info->boot_git_id);
    mprintf("    CRC32:    0x%08X\n", info->boot_crc32);
    mprintf("    Size:     %u bytes\n", info->boot_size);
    mprintf("    Version:  %u\n", info->boot_version);
    mprintf("    Name:     %s\n", info->boot_name);

    mprintf("  Application:\n");
    mprintf("    Git ID:   0x%08X\n", info->app_git_id);
    mprintf("    CRC32:    0x%08X\n", info->app_crc32);
    mprintf("    Size:     %u bytes\n", info->app_size);
    mprintf("    Version:  %u\n", info->app_version);
    mprintf("    Name:     %s\n", info->app_name);
    mprintf("\n");
}

dfu_context_t dfu_ctx;

int cx_ota_main(void) {
    uint8_t *fw_buf = NULL;
    uint32_t fw_len = 0;

    mprintf("V7 Module DFU Updater\n");
    mprintf("=====================\n\n");

    /* 升级期间独占 EXT 串口, 让 UWB 控制任务停止读写 */
    cx_g_uwb_ota_busy = 1;

    // 检查全局上下文变量的地址
    mprintf("[DEBUG] DFU context address: %p\n", (void*)&dfu_ctx);
    mprintf("[DEBUG] DFU context size: %lu bytes\n", sizeof(dfu_context_t));

    // 1. 下载固件到 RAM 缓冲 (内部 LFS 放不下 130KB+ 固件)
    //    下载失败由 cx_ftp_download_mem 内部按 type:"UWB" 上报, 这里不重复上报
    if (cx_ftp_download_mem(&fw_buf, &fw_len) != 0 || fw_buf == NULL) {
        mprintf("Error: Firmware download failed\n");
        cx_g_uwb_ota_busy = 0;
        return 1;
    }

    // 2. 初始化DFU引擎 (RAM 固件源)
    if (!dfu_init_mem(&dfu_ctx, fw_buf, fw_len)) {
        mprintf("Error: Failed to initialize DFU engine\n");
        qosa_free(fw_buf);
        cx_g_uwb_ota_busy = 0;
        return 1;
    }

    mprintf("DFU engine initialized\n");
    mprintf("Firmware in RAM: %lu bytes\n", (unsigned long)fw_len);



    // 设置进度回调
    dfu_set_progress_callback(&dfu_ctx, dfu_progress_callback);

    // 3. 开始升级流程
    dfu_ctx.current_state = DFU_STATE_OPEN_FILE;
    mprintf("Starting firmware update process...\n\n");

    cx_send_uwb_fota_error(FOTA_START);
    cx_uwb_disable_sleep();

    // 3.5 V7 默认在定位业务模式, 必须先切到 OTA host 模式再开始 DFU
    dfu_enter_ota_mode();

    // 4. 主循环
    while (1) {
        dfu_process(&dfu_ctx);

        dfu_state_t state = dfu_get_state(&dfu_ctx);
        switch (state) {
            case DFU_STATE_PARSE_HEADER:
                mprintf("Parsing firmware header...\n");
                break;

            case DFU_STATE_GET_INFO:
                mprintf("Getting device information...\n");
                break;

            case DFU_STATE_START_UPDATE:
                mprintf("Starting firmware update...\n");
                break;

            case DFU_STATE_UPLOADING:
                // 进度显示在回调函数中处理
                break;

            case DFU_STATE_WAIT_APPLY:
                mprintf("\nApplying firmware...\n");
                break;

            case DFU_STATE_VERIFY:
                mprintf("Verifying update...\n");
                break;

            case DFU_STATE_SUCCESS:
                mprintf("\n\nFirmware update SUCCESSFUL!\n");

                // 打印最终的设备信息
                mprintf("\nFinal Device Status:\n");
                print_device_info(&dfu_ctx.dev_info);

                /* 上报升级成功 (type:"UWB", value:"Success") */
                cx_send_uwb_fota_error(FOTA_FTP_OK);

                cx_uwb_enable_sleep();
                qosa_free(fw_buf);
                cx_g_uwb_ota_busy = 0;
                /* 升级后模块可能仍停在 OTA host 模式, 且 cx_g_uwb_version 还是旧缓存;
                   触发一次重新上下电+初始化, 让模块回到业务模式并立即重查 VER,
                   保证随后 "u"/"5a5b" 上报能拿到升级后的 uwb_ver */
                cx_uwb_request_reinit();
                return 0;

            case DFU_STATE_ERROR:
                mprintf("\n\nFirmware update FAILED: %s\n", dfu_get_error(&dfu_ctx));

                cx_uwb_enable_sleep();
                qosa_free(fw_buf);
                cx_g_uwb_ota_busy = 0;
                return 1;

            default:
                break;
        }

        // 短延时，避免CPU占用过高
        dfu_hal_delay_ms(10);
    }
}
