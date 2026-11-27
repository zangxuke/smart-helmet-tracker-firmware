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


#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>
#include "qosa_sys.h"

#include "cx_system.h"
#include "cx_uart.h"
#include "cx_nmea_task.h"
#include "cx_quence_msg.h"

#include "ntrip_util.h"
#include "cx_ntrip_client.h"
#include "cx_socket.h"
#include "cx_ntrip_task.h"
// #include "cx_epi.h"

#include "cx_ql_https_ntrip.h"

// External function declarations for missing functions
extern void cx_gga_write_process(const char *recv_buff, int len);
extern void cx_qlcmcc_gga_send_gga(const unsigned char *gga_buffer, int gga_len);

/*===========================================================================
 *Definition
  ===========================================================================*/

#define CX_NMEA_TASK_PRIO           12
#define CX_NMEA_TASK_STACK_SIZE     4*1024  // Optimized from 15KB to 8KB
#define CX_NMEA_TASK_EVENT_CNT      8

qosa_task_t cx_nmea_task_handle = QOSA_NULL;
qosa_msgq_t cx_nmea_queue = QOSA_NULL;
char g_cx_nmea_gga[256] = "\0";  // Optimized from 256 to 128
char g_cx_nmea_hdt[256] = "\0";  // Optimized from 256 to 128
char g_cx_nmea_rmc[256] = "\0";  // Optimized from 256 to 128

char g_gga_buffer[256] = "\0";   // Optimized from 256 to 128



static void cx_nmea_pthread(void *arg)
{
    cx_event_t event = {0};
    unsigned int _time_old = 0x00000001;
    unsigned int _time = 0x00000001;

    // test

    cx_uart_log("cx_nmea_pthread");
    qosa_task_sleep_ms(3000);


    while(1)
    {
        qosa_msgq_wait(cx_nmea_queue, (qosa_uint8_t *)&event, sizeof(cx_event_t), QOSA_WAIT_FOREVER);
        switch(event.id)
        {
            case MSG_IOT_TASK_NMEA_GGA:
                {
                    char ptempbuffer[256];
                    char *recv_buff = (char*)event.param1;
                    unsigned int len = event.param2;
                    char *pstr;
                    char *pstrhdt;
                    char *pstrrmc;

                    if (recv_buff == NULL)
                        break;



                    pstr = strstr((const char *)recv_buff,(const char *)"$GNGGA");
                    if(pstr == NULL)
                    {
                        pstr = strstr((const char *)recv_buff,(const char *)"$GPGGA");
                        if(pstr == NULL)
                        {
                            pstr = strstr((const char *)recv_buff,(const char *)"$BDGGA");
                            if(pstr == NULL)
                            {
                                pstr = strstr((const char *)recv_buff,(const char *)"$GBGGA");
                            }
                        }
                    }
                    pstrhdt = strstr((const char *)recv_buff,(const char *)"$GNHDT");
                    if(pstrhdt == NULL)
                    {
                        pstrhdt = strstr((const char *)recv_buff,(const char *)"$GPHDT");
                        if(pstrhdt == NULL)
                        {
                            pstrhdt = strstr((const char *)recv_buff,(const char *)"$BDHDT");
                            if(pstrhdt == NULL)
                            {
                                pstrhdt = strstr((const char *)recv_buff,(const char *)"$GBHDT");
                            }
                        }
                    }
                    if(pstrhdt != NULL)
                    {
                        sscanf((const char*)(pstrhdt+1), "%[^$]$", &ptempbuffer[1]);
                        mprintf("NMEA len=%d(%s)\r\n", len, ptempbuffer);
                        sprintf(g_cx_nmea_hdt,"%s",ptempbuffer);
                    }
                    pstrrmc = strstr((const char *)recv_buff,(const char *)"$GNRMC");
                    if(pstrrmc == NULL)
                    {
                        pstrrmc = strstr((const char *)recv_buff,(const char *)"$GPRMC");
                        if(pstrrmc == NULL)
                        {
                            pstrrmc = strstr((const char *)recv_buff,(const char *)"$BDRMC");
                            if(pstrrmc == NULL)
                            {
                                pstrrmc = strstr((const char *)recv_buff,(const char *)"$GBRMC");
                            }
                        }
                    }
                    if(pstrrmc != NULL)
                    {
                        sscanf((const char*)(pstrrmc+1), "%[^$]$", &ptempbuffer[1]);
                        mprintf("NMEA len=%d(%s)\r\n", len, ptempbuffer);
                        sprintf(g_cx_nmea_rmc,"%s",ptempbuffer);
                    }

                    if(pstr!= NULL)
                    {
                        int gga_len = 0;
                        ptempbuffer[0] = '$';
                        sscanf((const char*)(pstr+1), "%[^$]$", &ptempbuffer[1]);
                        mprintf("NMEA len=%d(%s)\r\n", len, ptempbuffer);
                        sprintf(g_gga_buffer,"%s",ptempbuffer);
                        gga_len = strlen(g_gga_buffer);
                        //cx_uart_log("gga data is(%d) :%s",len,p);
                        if(systemset.rtk_mode == GNSS_NTRIP_RTCM)
                        {
                            if(ntrip_init_flag)
                            {
                                _time = (unsigned int )time(NULL);
                                if(_time != _time_old)
                                {
                                    _time_old = _time;
                                    cx_send_socket_client_data((unsigned char*)g_gga_buffer,gga_len);
                                }
                            }
                        }
                        if(gga_len < 256)
                        {
                            memset(g_cx_nmea_gga,0,256);
                            memcpy(g_cx_nmea_gga,g_gga_buffer,gga_len);
                        }
                    }

                    qosa_free(recv_buff);
                }
                break;

            default:
                break;
         }
        qosa_task_sleep_ms(1);
    }
    qosa_task_delete(cx_nmea_task_handle);
}

int cx_nmea_task_init(void)
{
    int err = QOSA_OK;
    err = qosa_msgq_create(&cx_nmea_queue, sizeof(cx_event_t), 10);  // Optimized from 20 to 10
    if (err != QOSA_OK)
    {
        mprintf("qosa_msgq_create failed!!!!");
        return err;
    }
    err = qosa_task_create(&cx_nmea_task_handle,
                        CX_NMEA_TASK_STACK_SIZE,
                        CX_NMEA_TASK_PRIO,
                        "cx_nmea_pthread",
                        cx_nmea_pthread,
                        QOSA_NULL);

    if(err != QOSA_OK)
    {
        cx_uart_log("cx_nmea_pthread");
        return err;
    }

    return err;
}





void cx_qlcmcc_gga_send_gga(const unsigned char *gga_buffer, int gga_len)
{
    // TODO: 原功能是通过CMCC SDK发送GGA数据
    (void)gga_buffer;
    (void)gga_len;
}
