#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "qosa_sys.h"
#include "qosa_log.h"
#include "qosa_sockets.h"
#include "qosa_ip_addr.h"
//#include "qosa_ssl.h"

#include "cx_uart.h"
#include "cx_flash.h"
#include "cx_system.h"
#include "cx_datacall.h"
//#include "http_parser.h"  // 未使用，暂时注释
#include "cx_md5.h"
#include "cx_ql_https_ntrip.h"
#include "cJSON.h"


#define QL_DBG_INFO mprintf
#define QL_HTTP_LOG  mprintf

#define PROFILE_IDX 1

https_ntrip_s cx_g_ntrip_info;

#define ROOT_CRT_PATH   "UFS:root.crt"



const char *ca_https_ntrip_cert = {
"-----BEGIN CERTIFICATE-----\r\n"
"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\r\n"
"-----END CERTIFICATE-----"
    };


void cx_md5_clc(char *bufer,int len,char * out)
{
    cx_md5_context md5;
    aliot_md5_init( &md5);
    aliot_md5_starts( &md5 );
    aliot_md5_update( &md5, (const unsigned char *)bufer, len );
    aliot_md5_finish( &md5, (unsigned char*)out );
    aliot_md5_free(  &md5  );
}
void cx_header_data(char * out)
{
    unsigned int _time;
    _time = (unsigned int )time(NULL);
    unsigned int data_t;
    int i;
    char sn_str[64];
    char id_str[64];
    char secret_str[128];
    char time_str[64];
    char md5_data[256];
    char md5_out[32];
    char md5_out_str[33];
    char *https_id = "1892120461576376320";
    char *https_sec = "e566a92d4f2847cfa8065b07e11391791b20e091f96d4139b00d62f932f921fb";
    
    sprintf(sn_str,"sn: %s",systemset.SN);
    sprintf(id_str,"secretId: %s",https_id);
    sprintf(secret_str,"secretKey: %s",https_sec);
    sprintf(time_str,"timeStamp: %d000",_time);
    sprintf(md5_data,"%s%d000%s%s",
        https_id,_time,systemset.SN,https_sec);
    cx_md5_clc(md5_data,strlen(md5_data),md5_out);
    for(i = 0; i < 16; i++)
    {
        data_t = (unsigned int)md5_out[i];
        sprintf(&md5_out_str[i*2],"%02X", data_t);
    }
    mprintf("------->sign:%s\r\n",md5_out_str);
    sprintf(md5_data,"sign: %s",md5_out_str);

    sprintf(out,"Content-Type: application/json\r\n%s\r\n%s\r\n%s\r\n%s\r\n%s\r\nCx-Token: 1d5e51f4",sn_str,id_str,secret_str,time_str,md5_data);
}


/*
{
"code":200,
"msg":"SUCCESS",
"message":"SUCCESS",
"data":
    {
        "accountName":"cedr21767",
        "accountPassword":"fyx58496",
        "corsIp":"203.0.113.10",
        "corsPoint":"RTCM33_GRCEJ",
        "corsPort":"8001"
    }
}

*/
int cx_ntrip_json_parse(char *Payload,int len)
{
    cJSON *node;
    cJSON *node1;
    cJSON *node_get;
    char* json_node;
    char* json_char;
    char test[]="NULL";

    int num;

    int ret = -1;
    mprintf("Payload:%s\n", Payload);
    node = cJSON_Parse(Payload);
    if(node != NULL)
    {
        node_get = cJSON_GetObjectItem(node,"code");

        if(node_get != NULL)
        {
            num = node_get->valueint;
            mprintf("code:%d\n", num);
        }
        node_get = cJSON_GetObjectItem(node,"msg");
        if(node_get != NULL)
        {
            json_char = node_get->valuestring;
            mprintf("msg:%s\n", json_char);
        }else
        {
            json_char = test;
        }
        // update app version
        if(strcmp(json_char, "SUCCESS") == 0)
        { // second json code
            ret = 1;
            node_get = cJSON_GetObjectItem(node,"data");
            if(node_get != NULL)
            {
                json_node = cJSON_Print(node_get);
                mprintf("data:%s\n", json_node);
                node1 = cJSON_Parse(json_node);
                if(node1 != NULL)
                {// three json code
                    node_get = cJSON_GetObjectItem(node1,"accountName");
                    if(node_get != NULL)
                    {
                        json_char = node_get->valuestring;
                        mprintf("accountName:%s\n", json_char);
                        sprintf(cx_g_ntrip_info.name,"%s",json_char);
                    }
                    node_get = cJSON_GetObjectItem(node1,"accountPassword");
                    if(node_get != NULL)
                    {
                        json_char = node_get->valuestring;
                        mprintf("accountPassword:%s\n", json_char);
                        sprintf(cx_g_ntrip_info.password,"%s",json_char);
                    }
                    node_get = cJSON_GetObjectItem(node1,"corsIp");
                    if(node_get != NULL)
                    {
                        json_char = node_get->valuestring;
                        mprintf("corsIp:%s\n", json_char);
                        sprintf(cx_g_ntrip_info.ip,"%s",json_char);
                    }
                    node_get = cJSON_GetObjectItem(node1,"corsPoint");
                    if(node_get != NULL)
                    {
                        json_char = node_get->valuestring;
                        mprintf("corsPoint:%s\n", json_char);
                        sprintf(cx_g_ntrip_info.mount,"%s",json_char);
                    }
                    node_get = cJSON_GetObjectItem(node1,"corsPort");
                    if(node_get != NULL)
                    {
                        json_char = node_get->valuestring;
                        mprintf("corsPort:%s\n", json_char);
                        cx_g_ntrip_info.port = atoi(json_char);
                        mprintf("corsPort:%d\n", cx_g_ntrip_info.port);
                    }
                    cJSON_Delete(node1);
                }
                free(json_node);
            }
        }
        
        cJSON_Delete(node);
    }
    return ret;
}


/*
{
    "code": 200,        //响应码 200=成功 其他=失败
    "msg": "SUCCESS",   //错误描述
    "data": {
        "sn": "T0000000000000",  //设备SN号
        "tenantId": 1,  //店铺ID
        "expiredTime": "2024-07-24 03:00:00",  //到期时间
        "mallUrl": "https://cors.example.com/?tenantId=12"  //续费商城(已脱敏)
    }
}


*/
int cx_ntrip_info_json_parse(char *Payload,int len)
{
    cJSON *node;
    cJSON *node1;
    cJSON *node_get;
    char* json_node;
    char* json_char;
    char test[]="NULL";

    int num;

    int ret = -1;
    mprintf("Payload:%s\n", Payload);
    node = cJSON_Parse(Payload);
    if(node != NULL)
    {
        node_get = cJSON_GetObjectItem(node,"code");

        if(node_get != NULL)
        {
            num = node_get->valueint;
            mprintf("code:%d\n", num);
        }
        node_get = cJSON_GetObjectItem(node,"msg");
        if(node_get != NULL)
        {
            json_char = node_get->valuestring;
            mprintf("msg:%s\n", json_char);
        }else
        {
            json_char = test;
        }
        // update app version
        if(strcmp(json_char, "SUCCESS") == 0)
        { // second json code
            ret = 1;
            node_get = cJSON_GetObjectItem(node,"data");
            if(node_get != NULL)
            {
                json_node = cJSON_Print(node_get);
                mprintf("data:%s\n", json_node);
                node1 = cJSON_Parse(json_node);
                if(node1 != NULL)
                {// three json code
                    node_get = cJSON_GetObjectItem(node1,"sn");
                    if(node_get != NULL)
                    {
                        json_char = node_get->valuestring;
                        mprintf("sn:%s\n", json_char);
                        
                    }
                    cJSON_Delete(node1);
                }
                free(json_node);
            }
        }
        
        cJSON_Delete(node);
    }
    return ret;
}

