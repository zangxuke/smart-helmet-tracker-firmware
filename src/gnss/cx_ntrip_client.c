// MIT License
//
// Copyright (c) 2021 Yuming Meng
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.


#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>

#include "qosa_sys.h"

#include "qosa_dev.h"
#include "qosa_datacall.h"
#include "qosa_log.h"
#include "qcm_mqtt.h"
#include "qcm_mqtt_config.h"
#include "qcm_vtls_cfg.h"
#include "qosa_log.h"
#include "qosa_sockets.h"
#include "qosa_ip_addr.h"



#include "ntrip_util.h"
#include "cx_ntrip_client.h"
#include "cx_socket.h"
#include "cx_protocol_json.h"
#include "cx_uart.h"

#include "cx_ql_https_ntrip.h"

static char *ip = "ntrip.example.com";   /* 实际 CORS/RTK 服务地址已脱敏 */
static int port = 8002;//2102;
static char *user = "abup011";//"feyman-user";
static char *passwd = "YOUR_NTRIP_PASSWORD";
static char *mountpoint = "RTCM33_GRCE";//"Obs_yx";
unsigned int cx_rtcm_data_cnt = 0;

int cx_ntrip_init_connect(void) 
{
    int ret;
    ret = cx_ntrip_client_init(ip, port, user, passwd, mountpoint);
    if(ret == -1)
        return -1;
    return cx_ntrip_client_run();
}

int cx_https_ntrip_init_connect(void) 
{
    int ret;
    ret = http_ntrip_get_info();
    if(ret == 1)
    {
        http_ntrip_post_upload_gga((char *)g_gga_buffer);
        ret = http_ntrip_post_test();
        if(ret == 1)
        {
            ret = cx_ntrip_client_init_ext(
                cx_g_ntrip_info.ip, cx_g_ntrip_info.port, cx_g_ntrip_info.name, cx_g_ntrip_info.password, cx_g_ntrip_info.mount);
            if(ret == -1)
                return -1;
        }else
        {
            return -1;
        }
    }else
    {
        return -1;
    }
    return cx_ntrip_client_run();
}


unsigned char rtk_buffer[2048];

int cx_ntrip_gnss_data_process(void)
{
    int ret = -1;
    if(ntrip_connect_flag == 1)
    {
        ret = cx_rec_socket_client_data(rtk_buffer,2048);
        if(ret > 0)
        {
            cx_rtcm_data_cnt++;
            cx_gnss1_send(rtk_buffer,ret);
        }
    }
    return ret;
}

int http_ntrip_get_info(void)
{
    // TODO: 原功能是获取HTTP NTRIP服务器信息
    // 新SDK中如果不需要此功能，返回0表示失败
    cx_uart_log("http_ntrip_get_info: not implemented in new SDK");
    return 0;
}

bool http_ntrip_post_upload_gga(char *gga_buffer)
{
    // TODO: 原功能是通过HTTP POST上传GGA数据到NTRIP服务器
    // 新SDK中如果不需要此功能，返回false表示失败
    (void)gga_buffer; // 避免未使用参数警告
    return false;
}

int http_ntrip_post_test(void)
{
    // TODO: 原功能是测试HTTP NTRIP POST连接
    // 新SDK中如果不需要此功能，返回0表示失败
    return 0;
}