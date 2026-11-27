/*================================================================
  Copyright (c) 2020 Quectel Wireless Solution, Co., Ltd.  All Rights Reserved.
  Quectel Wireless Solution Proprietary and Confidential.
=================================================================*/
/*=================================================================

                        EDIT HISTORY FOR MODULE

This section contains comments describing changes made to the module.
Notice that changes are listed in reverse chronological order.

WHEN              WHO         WHAT, WHERE, WHY
------------     -------     -------------------------------------------------------------------------------

=================================================================*/
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <fcntl.h>
#include <unistd.h>
#include <stdarg.h>
#include <string.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "qosa_sys.h"

#include "cx_system.h"
#include "cx_uart.h"
#include "cx_net_data_task.h"
#include "cx_quence_msg.h"
#include "cx_main.h"


#include "ntrip_util.h"
#include "cx_ntrip_client.h"
#include "cx_socket.h"
#include "user_mqtt.h"
#include "cx_datacall.h"
#include "cx_ql_https_ntrip.h"

// External function declarations for missing functions
extern int cx_qlcmcc_init_connect(void);
extern int cx_ql_sdk_gnss_data_process(int ql_sdk_init_flag);
extern void cx_qlcmcc_sdk_socket_stop(void);

/*===========================================================================
 *Definition
  ===========================================================================*/

#define CX_NTRIP_TASK_PRIO           12
#define CX_NTRIP_TASK_STACK_SIZE     8*1024  // Optimized from 15KB to 8KB
#define CX_NTRIP_TASK_EVENT_CNT      8

qosa_task_t cx_ntrip_task_handle = QOSA_NULL;
qosa_msgq_t cx_ntrip_queue = QOSA_NULL;
int ntrip_init_flag = 0;
int ql_sdk_init_flag = 0;


static void cx_ntrip_pthread(void *arg)
{
    int cx_gnss_lock =1;
    int cx_gga_data_len = 128;
    cx_uart_log("cx_ntrip_pthread");
    cx_https_ntrip_client_certfication_init();
    while(1)
    {
        /* RTK 未开启或处于静默态时本任务无事可做; 原先无条件 200ms 轮询会把
           LPM 的 delay_time 反复顶掉, 这里改为 5s 巡检一次 */
        if(((systemset.rtk_mode == GNSS_NORMAL) || (cx_g_silent_flag != 0)) &&
           (ntrip_init_flag == 0) && (ql_sdk_init_flag == 0))
        {
            qosa_task_sleep_ms(5000);
            continue;
        }
        qosa_task_sleep_ms(200);
        
        if(g_network_status == 0)
        {
            continue;
        }
        
        if(systemset.rtk_mode == GNSS_NTRIP_RTCM)
        {
            if(ntrip_init_flag == 0)
            {
                mprintf("start init ntrip\r\n");
                if(cx_ntrip_init_connect() != -1)
                    ntrip_init_flag = 1;
                else
                    ntrip_init_flag = 0;
                
                qosa_task_sleep_sec(1);
            }else
            {
                int ret;
                ret = cx_ntrip_gnss_data_process();
                if(ret == -1)
                {
                    ntrip_init_flag = 0;
                    cx_ntrip_client_stop();
                }
            }
        }else if(systemset.rtk_mode == GNSS_QL_SDK_RTCM)
        {
            // get gnss data 
            // mprintf("cmcc_connect_flag :%d\r\n",ntrip_init_flag);
            if(ql_sdk_init_flag == 0)
            {
                if((cx_gnss_lock == 1) && (cx_gga_data_len > 0))
                {
                    mprintf("start init smcc sdk\r\n");
                    if(cx_qlcmcc_init_connect() != -1)
                        ql_sdk_init_flag = 1;
                    else
                        ql_sdk_init_flag = 0;
                }
            }else
            {
                int ret;
                ret = cx_ql_sdk_gnss_data_process(ql_sdk_init_flag);
                if(ret == -1)
                {
                    ql_sdk_init_flag = 0;
                    cx_qlcmcc_sdk_socket_stop();
                }
            }
        }else if(systemset.rtk_mode == GNSS_HTTPS_NTRIP_RTCM)
        {
            if(ntrip_init_flag == 0)
            {
                mprintf("start init HTTPS ntrip\r\n");
              
                if(cx_https_ntrip_init_connect() != -1)
                    ntrip_init_flag = 1;
                else
                    ntrip_init_flag = 0;
                
                qosa_task_sleep_sec(1);
            }else
            {
                int ret;
                ret = cx_ntrip_gnss_data_process();
                if(ret == -1)
                {
                    ntrip_init_flag = 0;
                    cx_ntrip_client_stop();
                }
            }
        }else
        {
            if(ntrip_init_flag)
            {
                ntrip_init_flag = 0;
                cx_ntrip_client_stop();
            }
            if(ql_sdk_init_flag)
            {
                ql_sdk_init_flag = 0;
                cx_qlcmcc_sdk_socket_stop();
            }
        }
    }
    qosa_task_delete(cx_ntrip_task_handle);
}

void ql_cmcc_sdk_rtk_func(void)
{
    char now_str[64];
    struct tm now;
    struct timeval tv;
    gettimeofday(&tv,NULL);
    localtime_r(&tv.tv_sec,&now);
    strftime(now_str,32,"%Y/%m%d-%H:%M:%S",&now);
    printf("test:%s\r\n",now_str);
    printf("%s:%d\r\n", strerror(errno),atoi( "1" ));
}
int cx_ntrip_task_init(void)
{
    int err = QOSA_OK;
    err = qosa_msgq_create(&cx_ntrip_queue, sizeof(cx_event_t), 10);  // Optimized from 20 to 10
    if (err != QOSA_OK) 
    {
        mprintf("qosa_msgq_create failed!!!!");
        return err;
    }
    err = qosa_task_create(&cx_ntrip_task_handle, 
                        CX_NTRIP_TASK_STACK_SIZE,
                        CX_NTRIP_TASK_PRIO, 
                        "cx_ntrip_pthread", 
                        cx_ntrip_pthread, 
                        QOSA_NULL);

    if(err != QOSA_OK)
    {
        cx_uart_log("cx_ntrip_pthread");
        return err;
    }
    ql_cmcc_sdk_rtk_func();
    return err;
}


int cx_qlcmcc_init_connect(void)
{
    // TODO: 原功能是初�?�化CMCC SDK连接
    // 新SDK�?如果不需要�?�功能，返回-1表示�?实现
    cx_uart_log("cx_qlcmcc_init_connect: not implemented in new SDK");
    return -1;
}

int cx_ql_sdk_gnss_data_process(int ql_sdk_init_flag)
{
    // TODO: 原功能是处理QL SDK的GNSS数据
    // 新SDK�?如果不需要�?�功能，返回-1表示�?实现
    (void)ql_sdk_init_flag; // 避免�?使用参数警告
    return -1;
}

void cx_qlcmcc_sdk_socket_stop(void)
{
    // TODO: 原功能是停�??CMCC SDK的Socket连接
    // 新SDK�?如果不需要�?�功能，�?以留�?
    cx_uart_log("cx_qlcmcc_sdk_socket_stop: not implemented in new SDK");
}

int cx_https_ntrip_client_certfication_init(void)
{
    // TODO: 原功能是初�?�化HTTPS NTRIP客户�?证书
    // 新SDK�?如果不需要�?�功能，返回0
    return 0;
}

#include "qosa_rtc.h"
#include <string.h>

int _gettimeofday(struct timeval *tv, void *tz)
{
    // 使用新SDK的RTC API
    if (tv == NULL)
    {
        return -1;
    }
    
    
    qosa_time_t time_seconds = qosa_get_system_time_seconds();
    
    qosa_time_t time_microseconds = qosa_get_system_time_microseconds();
    
    tv->tv_sec = (time_t)time_seconds;
    tv->tv_usec = (suseconds_t)(time_microseconds % 1000000);
    
    (void)tz; // 避免�?使用参数警告
    
    return 0;
}

#include "ql_os.h"

// void *__wrap_calloc(size_t n, size_t size)
// {
//     size_t total_size = n * size;
//     void *ptr = NULL;
    
// #ifdef TYPE_EC718M
//     ptr = pvPortMalloc_CUST(total_size, (unsigned int)__GET_RETURN_ADDRESS());
// #else
//     ptr = pvPortMalloc_EC(total_size, (unsigned int)__GET_RETURN_ADDRESS());
// #endif
    
//     if (ptr)
//     {
//         memset(ptr, 0, total_size);
//     }
    
//     return ptr;
// }
