
/*================================================================
  Copyright (c) 2021, Quectel Wireless Solutions Co., Ltd. All rights reserved.
  Quectel Wireless Solutions Proprietary and Confidential.
=================================================================*/

/* 本文件策略参考官方 qos_applications/apps/ftp_fota_demos 实现:
 * 单次下载流程(无重试状态机), 每次操作独立创建/销毁 qurl 句柄,
 * URL 不内嵌账号密码, 设置 IDLE_TIMEOUT_MS 等 FTP 超时选项,
 * 本地暂存包与空间检查对齐 demo (根文件系统 "/").
 * 服务器连接配置(地址/端口/用户名/密码/文件路径)保持不变,
 * 仍支持通过协议下发 fotainfo 覆盖默认值. */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "qosa_sys.h"
#include "qosa_def.h"

#include "qosa_datacall.h"
#include "qcm_file_api.h"
#include "qosa_power.h"
#include "qosa_dev.h"
#include "qosa_fota.h"
#include "qurl_api.h"

#include "cx_uart.h"
#include "cx_fota_ftp.h"

#define QOS_LOG_TAG LOG_TAG_DEMO

FOTAINFO fotainfo;

/* ---------------- 服务器连接配置(保持不变) ---------------- */
static const char default_ftp_addr[] = "47.105.145.101:8021";   /* FTP服务器 IP:端口号 */
static const char default_ftp_user[] = "test";                  /* FTP服务器用户名 */
static const char default_ftp_pwd[]  = "test";                  /* FTP服务器用户密码 */
static const char default_ftp_file[] = "kruskal/output.pack";   /* 服务器文件路径/文件名 */

/* 本地FOTA暂存包名, 对齐官方 ftp_fota_demo (不带 UFS: 前缀, 避免64KB UFS空间不足问题)
 * 注: qosa_fota_init 形参为 char *, 此处不能加 const */
static char local_pkg_name[]   = "unir_fota_package.bin";

#define CX_FOTA_SIM_ID            0       /* sid */
#define CX_FOTA_PDP_CID           1       /* cid */
#define CX_FOTA_IDLE_TIMEOUT_SEC  90      /* 空闲超时(秒), 对齐demo */
#define CX_FOTA_URL_MAX_LEN       320

typedef struct {
    qurl_core_t qurl;
    char        hostname[128];            /* FTP服务器 IP地址(不含端口) */
    char        username[128];            /* FTP服务器用户名 */
    char        password[128];            /* FTP服务器用户密码 */
    char        url[CX_FOTA_URL_MAX_LEN]; /* ftp://host:port/path/file (不含凭据) */
    int         server_port;              /* FTP服务器端口 */
    int         timeout;                  /* 空闲超时(秒) */
    int         pdp_cid;                  /* 数据拨号 cid */
} cx_ftp_context_t;

typedef struct {
    qosa_fota_t  *fota_ptr;               /* FOTA句柄 */
    uint32_t      current_dl_offset;      /* 当前下载偏移 */
    qosa_int64_t  current_dl_len;         /* 目标下载总长度 */
    int           error_code;             /* 传输回调错误码 */
} cx_fota_ftp_info_t;

static void cx_fota_ftp_copy_cfg_string(char *dst, size_t dst_len, const uint8_t *src, const char *fallback)
{
    const char *use = fallback;
    if (src != QOSA_NULL && src[0] != '\0')
    {
        use = (const char *)src;
    }
    if (dst != QOSA_NULL && dst_len > 0)
    {
        snprintf(dst, dst_len, "%s", (use == QOSA_NULL) ? "" : use);
    }
}

static int cx_fota_ftp_parse_port(const char *addr_with_port, int default_port, char *host_out, size_t host_len)
{
    int port = default_port;
    if (host_out != QOSA_NULL && host_len > 0)
    {
        host_out[0] = '\0';
    }
    if (addr_with_port == QOSA_NULL || addr_with_port[0] == '\0')
    {
        return port;
    }

    const char *colon = strchr(addr_with_port, ':');
    if (colon != NULL)
    {
        size_t copy_len = (size_t)(colon - addr_with_port);
        if (host_out != QOSA_NULL && host_len > 0)
        {
            if (copy_len >= host_len)
            {
                copy_len = host_len - 1;
            }
            memcpy(host_out, addr_with_port, copy_len);
            host_out[copy_len] = '\0';
        }
        if (*(colon + 1) != '\0')
        {
            port = atoi(colon + 1);
        }
    }
    else
    {
        if (host_out != QOSA_NULL && host_len > 0)
        {
            snprintf(host_out, host_len, "%s", addr_with_port);
        }
    }
    return (port > 0) ? port : default_port;
}

/**
 * @brief 激活网络PDP上下文 (对齐demo: 单次尝试, 30s超时)
 */
int cx_fota_net_active(uint8_t sim_id, int pdp_id)
{
    qosa_datacall_errno_e ret = QOSA_DATACALL_OK;
    qosa_datacall_ip_info_t info = {0};
    qosa_datacall_conn_t conn;

    conn = qosa_datacall_conn_new(sim_id, pdp_id, QOSA_DATACALL_CONN_TCPIP);
    if (conn == 0)
    {
        mprintf("[FTP_FOTA] datacall conn new failed\r\n");
        return -1;
    }

    ret = qosa_datacall_get_ip_info(conn, &info);
    if (ret == QOSA_DATACALL_ERR_NO_ACTIVE)
    {
        ret = qosa_datacall_start(conn, 30);
        if (ret != QOSA_DATACALL_OK)
        {
            mprintf("[FTP_FOTA] active pdp failed ret=%d\r\n", ret);
            return -1;
        }
    }
    else if (ret != QOSA_DATACALL_OK)
    {
        mprintf("[FTP_FOTA] get ip info failed ret=%d\r\n", ret);
        return -1;
    }
    return 0;
}

/**
 * @brief 创建FTP客户端上下文, 服务器配置取 fotainfo(协议下发), 为空则用默认值
 */
static cx_ftp_context_t *cx_ftp_client_new(void)
{
    cx_ftp_context_t *ctx = (cx_ftp_context_t *)qosa_malloc(sizeof(cx_ftp_context_t));
    char server_addr[128] = {0};
    char file_full_path[128] = {0};

    if (ctx == QOSA_NULL)
    {
        mprintf("[FTP_FOTA] ftp ctx mem err\r\n");
        return QOSA_NULL;
    }
    qosa_memset(ctx, 0x00, sizeof(cx_ftp_context_t));

    ctx->timeout = CX_FOTA_IDLE_TIMEOUT_SEC;
    ctx->pdp_cid = CX_FOTA_PDP_CID;

    cx_fota_ftp_copy_cfg_string(ctx->username, sizeof(ctx->username), fotainfo.FTP_USER_NAME, default_ftp_user);
    cx_fota_ftp_copy_cfg_string(ctx->password, sizeof(ctx->password), fotainfo.FTP_PASSWORD, default_ftp_pwd);
    cx_fota_ftp_copy_cfg_string(file_full_path, sizeof(file_full_path), fotainfo.FTP_FILENAME, default_ftp_file);

    cx_fota_ftp_copy_cfg_string(server_addr, sizeof(server_addr), fotainfo.FTP_SVR_ADDR, default_ftp_addr);
    ctx->server_port = cx_fota_ftp_parse_port(server_addr, 8021, ctx->hostname, sizeof(ctx->hostname));
    if (ctx->hostname[0] == '\0')
    {
        mprintf("[FTP_FOTA] invalid ftp server address\r\n");
        qosa_free(ctx);
        return QOSA_NULL;
    }

    /* URL不内嵌账号密码(对齐demo), 用户名/密码通过QURL_OPT_USERNAME/PASSWORD设置 */
    snprintf(ctx->url, sizeof(ctx->url), "ftp://%s:%d/%s",
             ctx->hostname, ctx->server_port, file_full_path);
    mprintf("[FTP_FOTA] FTP URL: %s\r\n", ctx->url);

    return ctx;
}

/**
 * @brief 查询类请求的占位写回调 (对齐demo unir_ftp_request_reply)
 */
static qosa_size_t cx_ftp_request_reply(void *ptr, qosa_size_t size, void *stream)
{
    (void)ptr;
    (void)stream;
    return size;
}

/**
 * @brief 获取FTP服务器上目标文件大小 (独立创建/销毁qurl句柄, NOBODY=1)
 */
static int cx_ftp_get_file_size(cx_ftp_context_t *ctx, double *nSize)
{
    qurl_ecode_e res = QURL_OK;
    qurl_core_t qurl = QOSA_NULL;
    long filesize = 0;

    if (ctx == QOSA_NULL || nSize == QOSA_NULL)
    {
        return -1;
    }

    qurl_core_create(&ctx->qurl);
    qurl = ctx->qurl;
    if (qurl == QOSA_NULL)
    {
        return -1;
    }

    qurl_core_setopt(qurl, QURL_OPT_PORT, ctx->server_port);
    qurl_core_setopt(qurl, QURL_OPT_USERNAME, ctx->username);
    qurl_core_setopt(qurl, QURL_OPT_PASSWORD, ctx->password);
    qurl_core_setopt(qurl, QURL_OPT_BOUND_THREAD_CTRL, 0L);
    qurl_core_setopt(qurl, QURL_OPT_URL, ctx->url);
    qurl_core_setopt(qurl, QURL_OPT_WRITE_CB, cx_ftp_request_reply);
    qurl_core_setopt(qurl, QURL_OPT_WRITE_CB_ARG, QOSA_NULL);
    qurl_core_setopt(qurl, QURL_OPT_TIMEOUT_MS, 0L);
    qurl_core_setopt(qurl, QURL_OPT_IDLE_TIMEOUT_MS, (ctx->timeout) * 1000);
    qurl_core_setopt(qurl, QURL_OPT_NETWORK_ID, ctx->pdp_cid);
    qurl_core_setopt(qurl, QURL_OPT_NOBODY, 1L);

    res = qurl_core_perform(qurl);
    if (res == QURL_OK)
    {
        res = qurl_core_getinfo(qurl, QURL_INFO_RESP_CONTENT_LENGTH, &filesize);
        if ((res == QURL_OK) && (filesize >= 0))
        {
            *nSize = (double)filesize;
        }
        else
        {
            res = QURL_ECODE_FAILURE;
        }
    }

    qurl_core_delete(qurl);
    ctx->qurl = QOSA_NULL;
    return (res == QURL_OK) ? 0 : -1;
}

/**
 * @brief FTP数据传输写回调, 将收到的数据块写入FOTA暂存区 (对齐demo transmitter_cb)
 */
static qosa_size_t cx_fota_ftp_transmitter_cb(void *ptr, qosa_size_t size, void *stream)
{
    cx_fota_ftp_info_t *info_msg = (cx_fota_ftp_info_t *)stream;
    qosa_int64_t remain;

    if (ptr == QOSA_NULL)
    {
        info_msg->error_code = -1;
        return 0;
    }

    /* 按目标总长度截断最后一块, 避免越界写入 */
    if (info_msg->current_dl_len != 0xFFFFFFFF)
    {
        remain = info_msg->current_dl_len - (qosa_int64_t)info_msg->current_dl_offset;
        if (remain <= 0)
        {
            info_msg->error_code = -2;
            return 0;
        }
        if ((qosa_int64_t)size > remain)
        {
            size = (qosa_size_t)remain;
        }
    }

    if (qosa_fota_write_packet_data(info_msg->fota_ptr, (qosa_uint8_t *)ptr, size) != QOSA_FOTA_OK)
    {
        return 0;
    }

    info_msg->current_dl_offset += size;
    info_msg->error_code = 0;
    return size;
}

/**
 * @brief 从FTP服务器下载文件 (独立创建/销毁qurl句柄, 支持起始偏移续传参数)
 */
static int cx_ftp_get_file(cx_ftp_context_t *ctx, cx_fota_ftp_info_t *info, unsigned int start_pos)
{
    qurl_ecode_e res = QURL_OK;
    qurl_core_t qurl = QOSA_NULL;

    if (ctx == QOSA_NULL || info == QOSA_NULL)
    {
        return -1;
    }

    qurl_core_create(&ctx->qurl);
    qurl = ctx->qurl;
    if (qurl == QOSA_NULL)
    {
        return -1;
    }

    qurl_core_setopt(qurl, QURL_OPT_PORT, ctx->server_port);
    qurl_core_setopt(qurl, QURL_OPT_USERNAME, ctx->username);
    qurl_core_setopt(qurl, QURL_OPT_PASSWORD, ctx->password);
    qurl_core_setopt(qurl, QURL_OPT_BOUND_THREAD_CTRL, 0L);
    qurl_core_setopt(qurl, QURL_OPT_URL, ctx->url);
    qurl_core_setopt(qurl, QURL_OPT_WRITE_CB, cx_fota_ftp_transmitter_cb);
    qurl_core_setopt(qurl, QURL_OPT_WRITE_CB_ARG, info);
    qurl_core_setopt(qurl, QURL_OPT_TIMEOUT_MS, 0L);
    qurl_core_setopt(qurl, QURL_OPT_IDLE_TIMEOUT_MS, (ctx->timeout) * 1000);
    qurl_core_setopt(qurl, QURL_OPT_NETWORK_ID, ctx->pdp_cid);

    if (start_pos != 0)
    {
        qurl_core_setopt(qurl, QURL_OPT_RESUME_FROM, start_pos);
    }

    res = qurl_core_perform(qurl);
    mprintf("[FTP_FOTA] download perform res=0x%x\r\n", res);

    qurl_core_delete(qurl);
    ctx->qurl = QOSA_NULL;
    return (res == QURL_OK) ? 0 : -1;
}

void cx_fota_ftp_app(void)
{
    static uint8_t s_fota_running = 0;
    int err = 0;
    double file_size = 0;
    // qosa_int64_t free_size = 0;  /* 空间检查已禁用 */
    qosa_fota_errno_e fota_result = QOSA_FOTA_OK;
    cx_ftp_context_t *ctx = QOSA_NULL;
    cx_fota_ftp_info_t fota_ftp_info = {0};

    if (s_fota_running)
    {
        mprintf("[FTP_FOTA] Task already running, ignore.\r\n");
        return;
    }
    s_fota_running = 1;

    mprintf("\r\n[FTP_FOTA] >>> Task Started (demo policy) <<<\r\n");

    /* 关闭FOTA包签名校验 */
    qosa_set_fota_verify_config(QOSA_FOTA_VERIFY_DISABLE);

    /* 激活网络PDP */
    err = cx_fota_net_active(CX_FOTA_SIM_ID, CX_FOTA_PDP_CID);
    if (err != 0)
    {
        mprintf("[FTP_FOTA] network active failed\r\n");
        goto exit;
    }

    /* 初始化FOTA模块 */
    fota_ftp_info.current_dl_len = 0xFFFFFFFF;
    fota_ftp_info.fota_ptr = qosa_fota_init(local_pkg_name, QOSA_TRUE);
    if (fota_ftp_info.fota_ptr == QOSA_NULL)
    {
        mprintf("[FTP_FOTA] qosa_fota_init failed\r\n");
        err = -1;
        goto exit;
    }
    qosa_fota_set_update_urc_num(fota_ftp_info.fota_ptr, 10);

    qurl_global_init();

    /* 创建FTP客户端上下文 */
    ctx = cx_ftp_client_new();
    if (ctx == QOSA_NULL)
    {
        mprintf("[FTP_FOTA] ftp ctx init failed\r\n");
        err = -1;
        goto exit;
    }

    /* 获取服务器文件大小 */
    err = cx_ftp_get_file_size(ctx, &file_size);
    mprintf("[FTP_FOTA] file size err=%d, size=%d\r\n", err, (int)file_size);
    if (err != 0)
    {
        goto exit;
    }

    /* 空间检查已禁用: 差分包经 qosa_fota_write_packet_data() 直写 FOTA 暂存分区,
     * 不占用根文件系统空间, demo 遗留的 "/" 剩余空间检查会误杀正常升级 (Z26.10.26-1) */
    fota_ftp_info.current_dl_len = (qosa_int64_t)file_size;
    // free_size = qcm_file_get_size(QCM_FS_GET_SIZE_FREE, "/");
    // if (free_size < (fota_ftp_info.current_dl_len - (qosa_int64_t)fota_ftp_info.current_dl_offset))
    // {
    //     mprintf("[FTP_FOTA] no space: free=%ld, need=%ld\r\n",
    //             (long)free_size, (long)(fota_ftp_info.current_dl_len - fota_ftp_info.current_dl_offset));
    //     err = -1;
    //     goto exit;
    // }

    /* 下载升级包 (单次执行, 失败不重试, 对齐demo) */
    err = cx_ftp_get_file(ctx, &fota_ftp_info, fota_ftp_info.current_dl_offset);
    if (err != 0)
    {
        mprintf("[FTP_FOTA] ftp download failed, cb error_code=%d\r\n", fota_ftp_info.error_code);
        goto exit;
    }

exit:
    if (err == 0)
    {
        /* 下载成功, 镜像校验 */
        fota_result = qosa_fota_verify_image(fota_ftp_info.fota_ptr);
        if (fota_result != QOSA_FOTA_OK)
        {
            mprintf("[FTP_FOTA] verify failed, result=%d\r\n", fota_result);
        }
        else
        {
            mprintf("[FTP_FOTA] verify ok, set flag and reset to upgrade\r\n");
            qosa_fota_flag_set();
            qosa_power_reset(QOSA_RESET_FOTA);
        }
    }
    else
    {
        mprintf("[FTP_FOTA] FOTA process failed, abort (no retry)\r\n");
    }

    if (fota_ftp_info.fota_ptr != QOSA_NULL)
    {
        qosa_fota_deinit(fota_ftp_info.fota_ptr);
    }
    if (ctx != QOSA_NULL)
    {
        qosa_free(ctx);
    }

    mprintf("[FTP_FOTA] ********** Task Finished **********\r\n");
    s_fota_running = 0;
}
