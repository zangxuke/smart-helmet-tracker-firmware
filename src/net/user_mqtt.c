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

#include "qosa_sys.h"
#include "qosa_network.h"
#include "qosa_sim.h"

#include "qosa_log.h"
#include "qosa_datacall.h"
#include "qosa_dev.h"
#include "qcm_mqtt.h"

#include "user_mqtt.h"
#include "cx_system.h"
#include "cx_uart.h"
#include "cx_flash.h"
#include "cx_datacall.h"
#include "cx_bt_zdzt.h"

#include "cx_mqtt_task.h"
#include "cx_auto_config.h"
#include "cJSON.h"
#include "cx_protocol_json.h"
#include "cx_quence_msg.h"
/* cx_lte_report_done(): 静默态上报成功后提前收窗关射频 */
#include "cx_main.h"




#ifdef USER_MQTT_DEBUG
    #define user_mqtt_info(format, ...)  mprintf( "%s() %d " format "\r\n", __FUNCTION__, __LINE__,##__VA_ARGS__)
    #define user_mqtt_error(format, ...) mprintf( "[error]%s() %d " format "\r\n", /*__FILE__,*/ __FUNCTION__, __LINE__, ##__VA_ARGS__)
#else
    #define user_mqtt_info(format, ...)
    #define user_mqtt_error(format, ...)
#endif


#define SSL_ENABLE 0

char mqtt_msg_read_buf[MQTT_MSG_READ_BUF_SIZE];             // 锟斤拷锟侥碉拷锟斤拷息 锟斤拷锟斤拷
char mqtt_msg_write_buf[MQTT_MSG_WRITE_BUF_SIZE];           // 锟斤拷要锟斤拷锟斤拷锟斤拷锟斤拷息 锟斤拷锟斤拷
char mqtt_msg_pub[AMC_PUB_LENGTH_MAX];                      // 锟斤拷要锟斤拷锟斤拷锟斤拷锟斤拷息
char mqtt_bt_msg_pub[BT_DATA_BUF_SIZE];

int mqtt_bt_msg_len = 0;

char topic_for_reg[32];             //register topic, publish
char topic_pub_gps_ol[32];             //register topic, publish
char topic_pub_gps_update[32];      //gps update topic, publish
char topic_pub_aud_upload[32];      //audio upload topic, publish
char topic_pub_bt_data[32];         // bluetooth data topic, publish

char topic_sub_gps_setting[32];    //gps settring, subscribe
char topic_pub_alarm[32];    //alarm, subscribe

// not used for cx devices
char topic_for_upb[32];            //系统锟斤拷锟斤拷锟斤拷锟斤拷
char topic_for_red[32];            //锟截革拷锟斤拷锟斤拷



char global_imei[32];
char global_imsi[32];
char global_iccid[32];
char global_mode[32];

char g_will_topic[64];
char g_will_message[128];


user_mqtt_info_t user_mqtt_yeinfo; //业锟今部凤拷锟竭硷拷锟斤拷锟斤拷


int cx_profile_idx = 1;    //cid
uint8_t cx_nSim = 0;     //sid
extern int bt_msg_number;


#if CX_USE_CRT_BUFFER
char *cx_root_ca_crt_buffer= "-----BEGIN CERTIFICATE-----\r\n\
MIIEhDCCAuwCCQDuE1BpeAeMwzANBgkqhkiG9w0BAQsFADCBgjELMAkGA1UEBhMC\r\n\
Q04xCzAJBgNVBAgMAkFIMQswCQYDVQQHDAJIRjEQMA4GA1UECgwHUVVFQ1RFTDEL\r\n\
MAkGA1UECwwCU1QxFjAUBgNVBAMMDTExMi4zMS44NC4xNjQxIjAgBgkqhkiG9w0B\r\n\
CQEWE2VkZGllLnpoYW5nQHF1ZWN0ZWwwIBcNMjIwMTI1MDcyMzI3WhgPMjEyMjAx\r\n\
MDEwNzIzMjdaMIGCMQswCQYDVQQGEwJDTjELMAkGA1UECAwCQUgxCzAJBgNVBAcM\r\n\
AkhGMRAwDgYDVQQKDAdRVUVDVEVMMQswCQYDVQQLDAJTVDEWMBQGA1UEAwwNMTEy\r\n\
LjMxLjg0LjE2NDEiMCAGCSqGSIb3DQEJARYTZWRkaWUuemhhbmdAcXVlY3RlbDCC\r\n\
AaIwDQYJKoZIhvcNAQEBBQADggGPADCCAYoCggGBAMt3cjY0eLEDqv8Y7FomA+7N\r\n\
G5ztAbR7+P/WxjPlodqRDZ5HQORkfAr44gAZcWsKoo4DHTInwr9JBbBnETBMnL8+\r\n\
13h1PRp5CfwXKFvjppWYvBZfeTwhWQYbSMKINoS+d1Zl11jg/+ZbSd7Fi0bYq8ip\r\n\
Hbt30H+NANQZP1XQdsCf5/kvn+vXiP4EgJc56JQ9L6ALIF2Q6F3G/PTaYItg463N\r\n\
lv/S+eRi1VMDSs8Qc+DTlVwlgZZJdSlC8Yjr5pVqoyXm8ENKfSTrdhrLiKSWJTz9\r\n\
JUr04E7SJ+CoBAnLYNPHR2y0CFS/15aCa1JbK27ZJ/0cvBvzpWdkcgrDtKIcxNYM\r\n\
9QFPpehb1N4pgqi0NPhCkc/BasfmXUaTwM4ghhi4tQRptKMdTN/kdyC+V5a8Hyhb\r\n\
Nvw5qeJlLJKpgZ9X3HQzuKstKMkxLNuDIzK9TvO7zLowr+0BetUdllq+fDjXQM0M\r\n\
+9P3Xv2VmDwGRkmZ0IjYpDjm+qqGTFVLzzVwEqVD6wIDAQABMA0GCSqGSIb3DQEB\r\n\
CwUAA4IBgQAuNVwkBhd5nyWMmV/ESNxy59Sz+5FcesGclKjs4YocgcKbLD2bS+LN\r\n\
lKk6zenES7Cq6+l3NMAxxh/QhgHUCThAfREzfPXbmiicrUfaudN4YFivpoFwKIAs\r\n\
NczsL9S3FPbzAB4nLDATacc2BK0//aKMOU2t3KLNNomKbzlR+EW3wd0F1GoZ9SY6\r\n\
sCQeLa8Wp1KarOmbvgoFL/DAiTSqjjsU/Lq24dOCCctmG+qXRZxQa4npHD4xJwQJ\r\n\
qzA0JLu4n+DgoJftm1KpvB0wuzTn6M9+wnk5rv/fGc2t4Zra8B4prEReZZVfy65d\r\n\
cb8pBdb20Yrmznj+6DR50X/o/8Qzoyj9XpxtjwF23ql0XPYCI7kB03Ms9euP0btc\r\n\
HFacHapm0qBKx+vWy0V2Qf482OWSbewqaRbud44sErNoKqpqm02yN8PpsCywpFUj\r\n\
UC5G5DzxzYspMzQv/yidti0scMSKFObseZmNGlRYymCWhXnxmoCFjLpw5RnJSB2+\r\n\
cZ/1KFFHHZI=\r\n\
-----END CERTIFICATE-----";

char *cx_client_crt_buffer= "-----BEGIN CERTIFICATE-----\r\n\
MIIEhDCCAuwCCQDuE1BpeAeMwzANBgkqhkiG9w0BAQsFADCBgjELMAkGA1UEBhMC\r\n\
Q04xCzAJBgNVBAgMAkFIMQswCQYDVQQHDAJIRjEQMA4GA1UECgwHUVVFQ1RFTDEL\r\n\
MAkGA1UECwwCU1QxFjAUBgNVBAMMDTExMi4zMS44NC4xNjQxIjAgBgkqhkiG9w0B\r\n\
CQEWE2VkZGllLnpoYW5nQHF1ZWN0ZWwwIBcNMjIwMTI1MDcyMzI3WhgPMjEyMjAx\r\n\
MDEwNzIzMjdaMIGCMQswCQYDVQQGEwJDTjELMAkGA1UECAwCQUgxCzAJBgNVBAcM\r\n\
AkhGMRAwDgYDVQQKDAdRVUVDVEVMMQswCQYDVQQLDAJTVDEWMBQGA1UEAwwNMTEy\r\n\
LjMxLjg0LjE2NDEiMCAGCSqGSIb3DQEJARYTZWRkaWUuemhhbmdAcXVlY3RlbDCC\r\n\
AaIwDQYJKoZIhvcNAQEBBQADggGPADCCAYoCggGBAMt3cjY0eLEDqv8Y7FomA+7N\r\n\
G5ztAbR7+P/WxjPlodqRDZ5HQORkfAr44gAZcWsKoo4DHTInwr9JBbBnETBMnL8+\r\n\
13h1PRp5CfwXKFvjppWYvBZfeTwhWQYbSMKINoS+d1Zl11jg/+ZbSd7Fi0bYq8ip\r\n\
Hbt30H+NANQZP1XQdsCf5/kvn+vXiP4EgJc56JQ9L6ALIF2Q6F3G/PTaYItg463N\r\n\
lv/S+eRi1VMDSs8Qc+DTlVwlgZZJdSlC8Yjr5pVqoyXm8ENKfSTrdhrLiKSWJTz9\r\n\
JUr04E7SJ+CoBAnLYNPHR2y0CFS/15aCa1JbK27ZJ/0cvBvzpWdkcgrDtKIcxNYM\r\n\
9QFPpehb1N4pgqi0NPhCkc/BasfmXUaTwM4ghhi4tQRptKMdTN/kdyC+V5a8Hyhb\r\n\
Nvw5qeJlLJKpgZ9X3HQzuKstKMkxLNuDIzK9TvO7zLowr+0BetUdllq+fDjXQM0M\r\n\
+9P3Xv2VmDwGRkmZ0IjYpDjm+qqGTFVLzzVwEqVD6wIDAQABMA0GCSqGSIb3DQEB\r\n\
CwUAA4IBgQAuNVwkBhd5nyWMmV/ESNxy59Sz+5FcesGclKjs4YocgcKbLD2bS+LN\r\n\
lKk6zenES7Cq6+l3NMAxxh/QhgHUCThAfREzfPXbmiicrUfaudN4YFivpoFwKIAs\r\n\
NczsL9S3FPbzAB4nLDATacc2BK0//aKMOU2t3KLNNomKbzlR+EW3wd0F1GoZ9SY6\r\n\
sCQeLa8Wp1KarOmbvgoFL/DAiTSqjjsU/Lq24dOCCctmG+qXRZxQa4npHD4xJwQJ\r\n\
qzA0JLu4n+DgoJftm1KpvB0wuzTn6M9+wnk5rv/fGc2t4Zra8B4prEReZZVfy65d\r\n\
cb8pBdb20Yrmznj+6DR50X/o/8Qzoyj9XpxtjwF23ql0XPYCI7kB03Ms9euP0btc\r\n\
HFacHapm0qBKx+vWy0V2Qf482OWSbewqaRbud44sErNoKqpqm02yN8PpsCywpFUj\r\n\
UC5G5DzxzYspMzQv/yidti0scMSKFObseZmNGlRYymCWhXnxmoCFjLpw5RnJSB2+\r\n\
cZ/1KFFHHZI=\r\n\
-----END CERTIFICATE-----";

char *cx_client_key_buffer= "-----BEGIN RSA PRIVATE KEY-----\r\n\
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\r\n\
-----END RSA PRIVATE KEY-----";
#endif


/*
struct mqtt_ssl_config_t cx_quectel_ssl_cfg = {
.ssl_ctx_id = 1,
#if CX_USE_CRT_BUFFER
.verify_level = MQTT_SSL_VERIFY_SERVER_CLIENT,
.client_cert_type= QL_SSL_CLIENT_CERT_BUFFER,
.cacert_buffer = cx_root_ca_crt_buffer,
.client_cert_path = cx_client_crt_buffer,
.client_key_path = cx_client_key_buffer,
#else
.verify_level = MQTT_SSL_VERIFY_NONE,
.cacert_path = NULL,
.client_cert_path = NULL,
.client_key_path = NULL,
#endif            
.client_key_pwd = NULL,
.ssl_version = QL_SSL_VERSION_ALL,
.sni_enable = 0,
.ssl_negotiate_timeout = QL_SSL_NEGOTIATE_TIME_DEF,
.ignore_invalid_certsign = 0,
.ignore_multi_certchain_verify = 0,
.ignore_certitem = MBEDTLS_X509_BADCERT_NOT_TRUSTED|MBEDTLS_X509_BADCERT_EXPIRED|MBEDTLS_X509_BADCERT_FUTURE,
};*/
// 旧SDK的SSL配置结构体，新SDK使用 qcm_ssl_config_t
// 如果需要ssl 参考如下结构体进行配置
/* struct qcm_ssl_config_t
{
    qcm_ssl_version_type_e      ssl_version;
    qcm_ssl_transport_type_e    transport;
    int                         *ciphersuites;
    qcm_ssl_authmode_e          auth_mode;
    qosa_bool_t                 sni_enable;
    char                        *ca_cert_path[SSL_MAX_CA_CERT_CNT];
}*/



static int  cx_mqtt_connected = 0;
static int  cx_mqtt_tcp_opened = 0;  // TCP连接成功标志

// MQTT回调函数 - 新SDK事件回调
static void cx_mqtt_event_cb(qcm_mqtt_client_event_e event_id, void *evt_param, void *user_param)
{
    user_mqtt_info("MQTT event: %d", event_id);
    
    switch(event_id)
    {
        case QCM_MQTT_CLIENT_OPEN_EVENT:
        {
            // TCP连接事件
            qcm_mqtt_common_resp_t *resp_ptr = (qcm_mqtt_common_resp_t *)evt_param;
            if(resp_ptr)
            {
                if(resp_ptr->result == QCM_MQTT_RES_OK)
                {
                    user_mqtt_info("MQTT TCP Connected Successfully");
                    cx_mqtt_tcp_opened = 1;
                    qosa_sem_release(cx_mqtt_sem);  // 通知TCP连接成功
                }
                else
                {
                    user_mqtt_error("MQTT TCP Connect Failed: %d", resp_ptr->result);
                    cx_mqtt_tcp_opened = 0;
                    qosa_sem_release(cx_mqtt_sem);  // 通知TCP连接失败
                }
                //qosa_free(resp_ptr);
            }
            break;
        }
        case QCM_MQTT_CLIENT_CONNECT_EVENT:
        {
            // MQTT协议连接事件（成功或失败通过result判断）
            qcm_mqtt_common_resp_t *conn_resp_ptr = (qcm_mqtt_common_resp_t *)evt_param;
            if(conn_resp_ptr)
            {
                if(conn_resp_ptr->result == QCM_MQTT_RES_OK)
                {
                    user_mqtt_info("MQTT Connected Successfully, protocol_code: %d", conn_resp_ptr->pocotrol_code);
                    cx_mqtt_connected = 1;
                }
                else
                {
                    user_mqtt_error("MQTT Connect Failed: %d", conn_resp_ptr->result);
                    cx_mqtt_connected = 0;
                }
                qosa_sem_release(cx_mqtt_sem);
                qosa_free(conn_resp_ptr);
            }
            break;
        }
        case QCM_MQTT_CLIENT_DISCONNECT_EVENT:
        {
            // MQTT协议断开事件
            qcm_mqtt_common_resp_t *disc_resp_ptr = (qcm_mqtt_common_resp_t *)evt_param;
            if(disc_resp_ptr)
            {
                user_mqtt_error("MQTT Disconnected, result: %d", disc_resp_ptr->result);
                cx_mqtt_connected = 0;
                /* 复位连接状态, 供 MQTT 重连定时器识别断链后重新建链 */
                user_mqtt_clint_sta = USER_MQTT_GPRS_INIT;
                //qosa_free(disc_resp_ptr);
            }
            break;
        }
        case QCM_MQTT_CLIENT_SUBSCRIBE_EVENT:
        {
            // 订阅事件
            qcm_mqtt_common_resp_t *sub_resp_ptr = (qcm_mqtt_common_resp_t *)evt_param;
            if(sub_resp_ptr)
            {
                if(sub_resp_ptr->result == QCM_MQTT_RES_OK)
                {
                    user_mqtt_info("MQTT Subscribe Success, msg_id: %d", sub_resp_ptr->msg_id);
                }
                else
                {
                    user_mqtt_error("MQTT Subscribe Failed, msg_id: %d, result: %d", sub_resp_ptr->msg_id, sub_resp_ptr->result);
                }
            }
            break;
        }
        case QCM_MQTT_CLIENT_SUBACK_EVENT:
        {
            // 订阅应答事件（SUBACK）
            qcm_mqtt_common_resp_t *suback_resp_ptr = (qcm_mqtt_common_resp_t *)evt_param;
            if(suback_resp_ptr)
            {
                if(suback_resp_ptr->result == QCM_MQTT_RES_OK)
                {
                    user_mqtt_info("MQTT SUBACK Success, msg_id: %d", suback_resp_ptr->msg_id);
                }
                else
                {
                    user_mqtt_error("MQTT SUBACK Failed, msg_id: %d, result: %d", suback_resp_ptr->msg_id, suback_resp_ptr->result);
                }
            }
            // 无论参数是否为空，都释放信号量，避免等待卡死
            qosa_sem_release(cx_mqtt_sem);
            break;
        }
        case QCM_MQTT_CLIENT_UNSUBSCRIBE_EVENT:
        {
            // 取消订阅事件
            qcm_mqtt_common_resp_t *unsub_resp_ptr = (qcm_mqtt_common_resp_t *)evt_param;
            if(unsub_resp_ptr)
            {
                if(unsub_resp_ptr->result == QCM_MQTT_RES_OK)
                {
                    user_mqtt_info("MQTT Unsubscribe Success, msg_id: %d", unsub_resp_ptr->msg_id);
                }
                qosa_sem_release(cx_mqtt_sem);
                //qosa_free(unsub_resp_ptr);
            }
            break;
        }
        case QCM_MQTT_CLIENT_UNSUBACK_EVENT:
        {
            // 取消订阅应答事件（UNSUBACK）
            qcm_mqtt_common_resp_t *unsuback_resp_ptr = (qcm_mqtt_common_resp_t *)evt_param;
            if(unsuback_resp_ptr)
            {
                if(unsuback_resp_ptr->result == QCM_MQTT_RES_OK)
                {
                    user_mqtt_info("MQTT UNSUBACK Success, msg_id: %d", unsuback_resp_ptr->msg_id);
                }
                else
                {
                    user_mqtt_error("MQTT UNSUBACK Failed, msg_id: %d, result: %d", unsuback_resp_ptr->msg_id, unsuback_resp_ptr->result);
                }
            }
            qosa_sem_release(cx_mqtt_sem);
            break;
        }
        case QCM_MQTT_CLIENT_PUBLISH_EVENT:
        {
            // 发布事件
            qcm_mqtt_common_resp_t *pub_resp_ptr = (qcm_mqtt_common_resp_t *)evt_param;
            if(pub_resp_ptr)
            {
                if(pub_resp_ptr->result == QCM_MQTT_RES_OK)
                {
                    user_mqtt_info("MQTT Publish Success, msg_id: %d", pub_resp_ptr->msg_id);
                }
                else
                {
                    user_mqtt_error("MQTT Publish Failed, msg_id: %d, result: %d", pub_resp_ptr->msg_id, pub_resp_ptr->result);
                }
                qosa_sem_release(cx_mqtt_sem);
                //qosa_free(pub_resp_ptr);
            }
            break;
        }
        case QCM_MQTT_CLIENT_NEW_MESSAGE_EVENT:
        {
            // 接收消息事件
            // 注意：evt_param 实际类型是 qcm_mqtt_common_resp_t*，其 data 指向 qcm_mqtt_new_msg_notify_t
            qcm_mqtt_common_resp_t *resp_ptr = (qcm_mqtt_common_resp_t *)evt_param;
            if (resp_ptr == QOSA_NULL)
            {
                user_mqtt_error("NEW_MESSAGE evt_param is NULL");
                break;
            }

            qcm_mqtt_new_msg_notify_t *new_msg_ptr = (qcm_mqtt_new_msg_notify_t *)resp_ptr->data;
            if (new_msg_ptr == QOSA_NULL)
            {
                user_mqtt_error("NEW_MESSAGE resp_ptr->data is NULL");
                qosa_free(resp_ptr);
                break;
            }

            user_mqtt_info("NEW_MESSAGE notify: client_id=%d store_id=%d wait_cnt=%u", (int)resp_ptr->client_id,
                           (int)new_msg_ptr->store_id, (unsigned int)qcm_mqtt_client_wait_read_cnt(resp_ptr->client_id));

            qcm_mqtt_recv_pub_t recv_pub;
            memset(&recv_pub, 0, sizeof(recv_pub));

            qcm_mqtt_eercode_e ret = qcm_mqtt_client_read_subcribe_message(resp_ptr->client_id, new_msg_ptr->store_id, &recv_pub);
            if (ret != QCM_MQTT_RES_OK)
            {
                user_mqtt_error("read_subcribe_message failed: %d", (int)ret);
            }
            else
            {
                user_mqtt_info("Received topic: %.*s", recv_pub.topic.data_len, recv_pub.topic.data_ptr);
                user_mqtt_info("Received payload(%d): %.*s", recv_pub.payload.data_len, recv_pub.payload.data_len, recv_pub.payload.data_ptr);

                // 注意：payload.data_ptr 可能不是以null结尾的字符串
                char *payload_str = qosa_malloc(recv_pub.payload.data_len + 1);
                if (payload_str)
                {
                    memcpy(payload_str, recv_pub.payload.data_ptr, recv_pub.payload.data_len);
                    payload_str[recv_pub.payload.data_len] = '\0';
                    cx_mqtt_sub_cmd_decode(payload_str, (unsigned short)recv_pub.payload.data_len);
                    qosa_free(payload_str);
                }
                else
                {
                    user_mqtt_error("malloc payload_str failed, len = %u", (unsigned int)recv_pub.payload.data_len);
                }

                qcm_mqtt_free_data(&recv_pub.topic);
                qcm_mqtt_free_data(&recv_pub.payload);
            }

            // 释放 SDK 分配的通知结构体
            if (resp_ptr->data != QOSA_NULL) {
                qosa_free(resp_ptr->data);
            }
            qosa_free(resp_ptr);

            break;
        }
        case QCM_MQTT_CLIENT_CLOSE_EVENT:
        {
            // TCP关闭事件
            qcm_mqtt_common_resp_t *common_resp_ptr = (qcm_mqtt_common_resp_t *)evt_param;
            if(common_resp_ptr)
            {
                cx_uart_log("MQTT TCP Closed, result: %d", common_resp_ptr->result);
                cx_mqtt_connected = 0;
                /* 复位连接状态, 供 MQTT 重连定时器识别断链后重新建链 */
                user_mqtt_clint_sta = USER_MQTT_GPRS_INIT;
                //qosa_free(common_resp_ptr);
            }
            break;
        }
        case QCM_MQTT_CLIENT_STATE_EVENT:
        {
            // 状态事件（通常用于报告关闭原因）
            qcm_mqtt_close_cause_t *mqtt_msg = (qcm_mqtt_close_cause_t *)evt_param;
            if(mqtt_msg)
            {
                // SendMsg2AudioForTTSKey(AUDIO_TTS_CLOSE);
                cx_uart_log("MQTT State Event, close_cause: %d", mqtt_msg->close_cause);
                cx_mqtt_connected = 0;
                /* 复位连接状态, 供 MQTT 重连定时器识别断链后重新建链 */
                user_mqtt_clint_sta = USER_MQTT_GPRS_INIT;
                //qosa_free(mqtt_msg);
            }
            break;
        }
        default:
            user_mqtt_info("MQTT Unknown Event: %d", event_id);
            break;
    }
}

qosa_uint8_t cx_mqtt_client_id = 0;

USER_MQTT_CLINT_STA_T    user_mqtt_clint_sta = USER_MQTT_GPRS_INIT;            //

int user_mqtt_connect_flag = 0;



static char my_tolower(char c)  
{  
    if ((c >= 'A') && (c <= 'Z'))
    {
        return c + ('a' - 'A');
    }else if(c == '\r' || c == '\n')
        return 0;
    return c;  
}

void cx_mqtt_deint(void)
{
    qcm_mqtt_eercode_e ret;
    if(user_mqtt_clint_sta == USER_MQTT_CLINT_OK)
    {
        user_mqtt_info("MQTT Disconnecting");
        if(cx_mqtt_connected == 1)
        {
            // ret = qcm_mqtt_client_disconnect(cx_mqtt_client_id);
            //1230版本API断开连接需要传递配置参数

            qcm_mqtt_disc_config_t disc_config;
            memset(&disc_config, 0, sizeof(disc_config));
            ret = qcm_mqtt_client_disconnect(cx_mqtt_client_id, &disc_config);

            if(ret == QCM_MQTT_RES_OK)
            {
                user_mqtt_info("=====wait disconnect result");
                qosa_sem_wait(cx_mqtt_sem, QOSA_WAIT_FOREVER);
            }
        }
        
        ret = qcm_mqtt_client_close(cx_mqtt_client_id);
        if(ret == QCM_MQTT_RES_OK)
            user_mqtt_info("MQTT Closed by client");
        else
            user_mqtt_info("MQTT Close failed by client");

        user_mqtt_clint_sta = USER_MQTT_GPRS_INIT;
        user_mqtt_connect_flag = 0;
        cx_mqtt_connected = 0;
        cx_mqtt_tcp_opened = 0;
        SendMsg2MainForMqttStart(); //启动mqtt
    }
}


/* 非阻塞复位 MQTT 会话: 供重连定时器在 SIM 掉卡/换卡时清除"假在线"状态.
   与 cx_mqtt_deint() 的区别是不发断开请求、不等待任何事件, 不会把调用者卡住;
   仅在状态为 CLINT_OK(连接流程已退出) 时被调用, 不存在与连接流程的并发 */
void cx_mqtt_reset_session(void)
{
    USER_MQTT_CLINT_STA_T sta_old = user_mqtt_clint_sta;

    /* 先改状态再关 client: 其它线程的发布失败路径会因此跳过
       cx_mqtt_deint() 里的 QOSA_WAIT_FOREVER 等待 */
    user_mqtt_clint_sta = USER_MQTT_GPRS_INIT;
    user_mqtt_connect_flag = 0;
    cx_mqtt_connected = 0;
    cx_mqtt_tcp_opened = 0;

    if(cx_mqtt_client_id != 0)
    {
        qcm_mqtt_client_close(cx_mqtt_client_id);
        cx_mqtt_client_id = 0;
    }
    user_mqtt_info("MQTT session reset, old state:%d", (int)sta_old);
}

/*!
 * @brief MQTT
 * \n
 *
 * @param NULL
 * @return NULL
 * \n
 * @see
 */
void user_mqtt_topic_for_red_init(void)
{
    qosa_uint8_t i;
    char temp[32];
    for(i=0;i< strlen(systemset.SN);i++)
    {
        temp[i]= my_tolower(systemset.SN[i]);
    }
    temp[i]=0;
    memset(topic_for_red, 0, sizeof(topic_for_red));
    strcat(topic_for_red, "/");
    strcat(topic_for_red, MQTT_PK_FLAG);
    strcat(topic_for_red, "/");
    strcat(topic_for_red, temp);
    strcat(topic_for_red, "/set_res");
}

/*!
 * @brief MQTT
 * \n
 *
 * @param NULL
 * @return NULL
 * \n
 * @see
 */
void user_mqtt_topic_for_reg_init(void)
{
    qosa_uint8_t i;
    char temp[32];
    for(i=0;i< strlen(systemset.SN);i++)
    {
        temp[i]= my_tolower(systemset.SN[i]);
    }
    temp[i]=0;
    memset(topic_for_reg, 0, sizeof(topic_for_reg));
    strcat(topic_for_reg, "/");
    strcat(topic_for_reg, MQTT_PK_FLAG);
    strcat(topic_for_reg, "/");
    strcat(topic_for_reg, temp);
    strcat(topic_for_reg, "/register");

}

void user_mqtt_topic_pub_gps_update_init(void)
{
    qosa_uint8_t i;
    char temp[20];
    for(i = 0; i < strlen(systemset.SN);i++)
    {
        temp[i] = my_tolower(systemset.SN[i]);
    }
    temp[i] = 0;
    memset(topic_pub_gps_update, 0, sizeof(topic_pub_gps_update));
    strcat(topic_pub_gps_update, "/");
    strcat(topic_pub_gps_update, MQTT_PK_FLAG);
    strcat(topic_pub_gps_update, "/");
    strcat(topic_pub_gps_update, temp);
    strcat(topic_pub_gps_update, "/update");
}

/* 音频上传 topic 初始化: /<PK>/<sn>/amr */
void user_mqtt_topic_aud_upload_init(void)
{
    qosa_uint8_t i;
    char temp[20]={0};
    for(i=0;i< strlen(systemset.SN);i++)
    {
        temp[i]= my_tolower(systemset.SN[i]);
    }
    temp[i]=0;
    memset(topic_pub_aud_upload, 0, sizeof(topic_pub_aud_upload));
    strcat(topic_pub_aud_upload, "/");
    strcat(topic_pub_aud_upload, MQTT_PK_FLAG);
    strcat(topic_pub_aud_upload, "/");
    strcat(topic_pub_aud_upload, temp);
    strcat(topic_pub_aud_upload, "/amr");
}

void user_mqtt_topic_pub_bt_data_init(void)
{
    qosa_uint8_t i;
    char temp[20] = {0};

    for(i = 0; i < strlen(systemset.SN); i++)
    {
        temp[i] = my_tolower(systemset.SN[i]);
    }
    temp[i] = 0;

    memset(topic_pub_bt_data, 0, sizeof(topic_pub_bt_data));
    strcat(topic_pub_bt_data, "/");
    strcat(topic_pub_bt_data, MQTT_PK_FLAG);
    strcat(topic_pub_bt_data, "/");
    strcat(topic_pub_bt_data, temp);
    strcat(topic_pub_bt_data, "/bt");
}


void user_mqtt_topic_sub_gps_setting_init(void)
{
    qosa_uint8_t i;
    char temp[20]={0};
    for(i=0;i< strlen(systemset.SN);i++)
    {
        temp[i]= my_tolower(systemset.SN[i]);
    }
    temp[i]=0;
    memset(topic_sub_gps_setting, 0, sizeof(topic_sub_gps_setting));
    strcat(topic_sub_gps_setting, "/");
    strcat(topic_sub_gps_setting, MQTT_PK_FLAG);
    strcat(topic_sub_gps_setting, "/");
    strcat(topic_sub_gps_setting, temp);
    strcat(topic_sub_gps_setting, "/set");
    
}

void user_mqtt_topic_sub_get_audio_init(void)
{
    qosa_uint8_t i;
    char temp[20]={0};
    for(i=0;i< strlen(systemset.SN);i++)
    {
        temp[i]= my_tolower(systemset.SN[i]);
    }
    temp[i]=0;
    memset(topic_pub_alarm, 0, sizeof(topic_pub_alarm));
    strcat(topic_pub_alarm, "/");
    strcat(topic_pub_alarm, MQTT_PK_FLAG);
    strcat(topic_pub_alarm, "/");
    strcat(topic_pub_alarm, temp);
    strcat(topic_pub_alarm, "/alarm");
}


/*!
 * @brief MQTT
 * \n
 *
 * @param NULL
 * @return NULL
 * \n
 * @see
 */
void user_mqtt_topic_for_upb_init(void)
{
    qosa_uint8_t i;
    char temp[20]={0};
    for(i=0;i< strlen(systemset.SN);i++)
    {
        temp[i]= my_tolower(systemset.SN[i]);
    }
    temp[i]=0;
    memset(topic_for_upb, 0, sizeof(topic_for_upb));
    strcat(topic_for_upb, "/");
    strcat(topic_for_upb, MQTT_PK_FLAG);
    strcat(topic_for_upb, "/");
    strcat(topic_for_upb, temp);
    strcat(topic_for_upb, "/upb");
    
}
/*!
 * @brief MQTT
 * \n
 *
 * @param NULL
 * @return NULL
 * \n
 * @see
 */
void user_mqtt_topic_for_ol_init(void)
{
    qosa_uint8_t i;
    char temp[20]={0};
    for(i=0;i< strlen(systemset.SN);i++)
    {
        temp[i]= my_tolower(systemset.SN[i]);
    }
    temp[i]=0;
    memset(topic_pub_gps_ol, 0, sizeof(topic_pub_gps_ol));
    strcat(topic_pub_gps_ol, "/");
    strcat(topic_pub_gps_ol, MQTT_PK_FLAG);
    strcat(topic_pub_gps_ol, "/");
    strcat(topic_pub_gps_ol, temp);
    strcat(topic_pub_gps_ol, "/offlline");
    
}




/*!
 * @brief 
 *
 * @param NULL
 * @return NULL
 * \n
 * @see
 */
void Mqtt_InitConnect_Start(void)
{
    int ret=0;

    char data[64] = {0};
    // size_t data_len = 32;
    int timeout = 0;
    // uint16_t cx_sim_cid;

    do {
        qosa_task_sleep_ms(100);
        if(timeout++ > 50) {
            user_mqtt_clint_sta = USER_MQTT_NO_SIGNEL;
            user_mqtt_info("can not connect 4G\r\n");
            break;
        }
        
        switch (user_mqtt_clint_sta) {
            case USER_MQTT_NO_SIGNEL:
            case USER_MQTT_GPRS_INIT:
                user_mqtt_info("check 4G Cat.1 net\r\n");
                ret = cx_datacall_register(NULL);
                if(ret != 0)
                {
                    user_mqtt_error("!!!MQTT GPRS CHECK ERROR!!!");
                    return;
                }
                user_mqtt_clint_sta = USER_MQTT_PARMA_INIT;
                break;
            case USER_MQTT_PARMA_INIT:
                user_mqtt_yeinfo.heartping=0;
                memset(global_imei,  0, 32);
                memset(data,0,sizeof(data));
                /*!
                // 获取IMEI - 新SDK: qosa_dev_get_sim_imei(sim_id, imei, &len)
                    */
                qosa_int32_t imei_len = 32;
                ret = qosa_dev_get_sim_imei(0, global_imei, &imei_len);
                if(ret == QOSA_DEV_ERRID_SUCCESS)
                {
                    global_imei[31]=0;
                    user_mqtt_info("qosa_dev_get_sim_imei:%s", global_imei);
                }
                
                /*!
                // 获取固件版本 - 新SDK: qosa_dev_get_firmware_version(firmware_version, &len)
                    */
                memset(data,0,sizeof(data));
                qosa_int32_t fw_len = sizeof(data);
                ret = qosa_dev_get_firmware_version(data, &fw_len);
                mprintf("qosa_dev_get_firmware_version:%s \n",data);
                
                /*!
                // 获取模块型号 - 新SDK: qosa_dev_get_model(model, &len)
                    */
                memset(data,0,sizeof(data));
                qosa_int32_t model_len = sizeof(data);
                ret = qosa_dev_get_model(data, &model_len);
                mprintf("qosa_dev_get_model:%s \n",data);
                
                /*!
                // 获取SN - 新SDK: qosa_dev_get_sn(SN, &len) 没有simid参数
                    */
                memset(data,0,sizeof(data));
                qosa_int32_t sn_len = sizeof(data);
                ret = qosa_dev_get_sn(data, &sn_len);
                mprintf("qosa_dev_get_sn:%s \n",data);

                /*!
                // 获取产品ID - 新SDK: qosa_dev_get_product_id(product_id, &len)
                    */
                memset(data,0,sizeof(data));
                qosa_int32_t pid_len = sizeof(data);
                ret = qosa_dev_get_product_id(data, &pid_len);
                mprintf("qosa_dev_get_product_id ret=%d; product_id:%s \n",ret,data);
                
                /*!
                // 获取IMSI - 新SDK: qosa_sim_read_imsi(simid, qosa_sim_imsi_t *)
                    */
                memset(global_imsi, 0, 32);
                memset(global_iccid, 0, 32);
                qosa_sim_imsi_t imsi_struct = {0};
                ret = qosa_sim_read_imsi(0, &imsi_struct);
                if(ret == QOSA_SIM_ERR_OK)
                {
                    strncpy(global_imsi, imsi_struct.imsi, 31);
                    global_imsi[31] = '\0';
                    mprintf("qosa_sim_read_imsi:%s\n",global_imsi);
                }
                
                /*!
                // 获取ICCID - 新SDK: qosa_sim_read_iccid(simid, qosa_sim_iccid_t *)
                    */
                qosa_sim_iccid_t iccid_struct = {0};
                ret = qosa_sim_read_iccid(0, &iccid_struct);
                if(ret == QOSA_SIM_ERR_OK)
                {
                    strncpy(global_iccid, iccid_struct.id, 31);
                    global_iccid[31] = '\0';
                    mprintf("qosa_sim_read_iccid:%s\n",global_iccid);
                }
                
                /*!
                // 获取电话号码 - 新SDK: qosa_sim_get_phonenumber(simid, qosa_sim_phonenumber_t *)
                    */
                memset(data,0,sizeof(data));
                qosa_sim_phonenumber_t phonenumber_struct = {0};
                ret = qosa_sim_get_phonenumber(0, &phonenumber_struct);
                if(ret == QOSA_SIM_ERR_OK && phonenumber_struct.num > 0)
                {
                    strncpy(data, phonenumber_struct.list[0].phone_number, sizeof(data) - 1);
                    mprintf("qosa_sim_get_phonenumber ret:%d, phonenumber:%s\n",ret,data);
                }
                else
                {
                    mprintf("qosa_sim_get_phonenumber ret:%d (no phone number)\n",ret);
                }

                //user_mqtt_info("topic_for_reg Before IMEI=%s",global_imei);
                user_mqtt_topic_for_reg_init();
                user_mqtt_topic_pub_gps_update_init();
                user_mqtt_topic_aud_upload_init();
                user_mqtt_topic_pub_bt_data_init();
                user_mqtt_topic_sub_gps_setting_init();
                user_mqtt_topic_sub_get_audio_init();
                user_mqtt_info("topic_for_reg=%s", topic_for_reg);
                user_mqtt_info("topic_pub_gps_update=%s", topic_pub_gps_update);
                user_mqtt_info("topic_pub_bt_data=%s", topic_pub_bt_data);
                user_mqtt_info("topic_sub_gps_setting=%s", topic_sub_gps_setting);
                user_mqtt_info("topic_pub_alarm=%s", topic_pub_alarm);
                // not used now
                user_mqtt_topic_for_red_init();
                user_mqtt_topic_for_upb_init();
                user_mqtt_topic_for_ol_init();
                user_mqtt_info("topic_for_upb=%s", topic_for_upb);
                user_mqtt_info("topic_for_red=%s", topic_for_red);
                user_mqtt_info("topic_for_ol=%s", topic_pub_gps_ol);


                user_mqtt_clint_sta=USER_MQTT_AUTH_INIT;
                break;
            case USER_MQTT_AUTH_INIT:                                            //
                user_mqtt_info("USER_MQTT_AUTH_INIT");
                /*!
                // 新SDK不再需要 user_get_puser_info，直接进入连接状态
                // 连接信息将在 USER_MQTT_CONNECTING 阶段通过 qcm_mqtt_client_connect 传递
                    */
                user_mqtt_clint_sta=USER_MQTT_CONNECTING;
                break;
                
            case USER_MQTT_CONNECTING:                                //mqtt连接服务器
                user_mqtt_info("USER_MQTT_CONNECTING");

                /*!
                // 创建MQTT客户端
                    */
                cx_mqtt_client_id = qcm_mqtt_client_create();
                if(cx_mqtt_client_id == 0)
                {
                    /* 句柄池被占满时继续停在 CONNECTING 只会每 100ms 空转刷日志,
                       永远不可能恢复。退回 GPRS_INIT 走完整重建, 并退出本次建链,
                       交给 60s 重连定时器下一轮再试, 给 SDK 留出回收时间 */
                    user_mqtt_error("mqtt client create failed!!!! back to gprs init");
                    user_mqtt_clint_sta = USER_MQTT_GPRS_INIT;
                    qosa_task_sleep_ms(2000);
                    return;
                }
                user_mqtt_info("mqtt_client_id:%d", cx_mqtt_client_id);

                /*!
                // 初始化MQTT配置
                    */
                {
                    qcm_mqtt_config_t mqtt_cfg = {0};
                    char mqtt_server[128];
                    int mqtt_port;
                    qcm_mqtt_eercode_e mqtt_ret;
                    
                    /*!
                    // 获取默认配置
                    */
                    qcm_mqtt_client_default_config(&mqtt_cfg);
                    
                    /*!
                    // 设置基本参数
                    */
                    mqtt_cfg.sim_id = cx_nSim;
                    mqtt_cfg.pdp_cid = cx_profile_idx;
                    mqtt_cfg.kalive_time = 1800;  // 保持连接时间（字段名：kalive_time）
                    mqtt_cfg.clean_session = QOSA_TRUE;
                    
                    /*!
                    // SSL配置
                    */
#ifdef CONFIG_QCM_VTLS_FUNC
                    mqtt_cfg.ssl_enable = QOSA_FALSE;  // 暂不使用SSL
                    mqtt_cfg.ssl_config = NULL;
#endif
                    
                    /*!
                    // 遗嘱消息配置
                    */
                    mqtt_cfg.will_flag = 1;
                    mqtt_cfg.will_qos = QCM_MQTT_AT_MOST_ONCE_DELIVERY;  // QOS 0
                    mqtt_cfg.will_retain = QOSA_FALSE;
                    /*!
                    // 生成遗嘱消息主题和内容
                    */
                    snprintf(g_will_topic, sizeof(g_will_topic), "%s", topic_pub_gps_ol);
                    snprintf(g_will_message, sizeof(g_will_message), 
                        "{\"type\":\"alarm\",\"value\":\"offline\",\"device\":\"%s\"}",
                        systemset.SN);
                    /*!
                    // 设置遗嘱消息主题和内容（使用 qcm_mqtt_data_info_t 结构体）
                    */
                    mqtt_cfg.will_topic.data_ptr = g_will_topic;
                    mqtt_cfg.will_topic.data_len = strlen(g_will_topic);
                    mqtt_cfg.will_message.data_ptr = g_will_message;
                    mqtt_cfg.will_message.data_len = strlen(g_will_message);
                    
                    /*!
                    // 初始化客户端
                    */
                    mqtt_ret = qcm_mqtt_client_init(cx_mqtt_client_id, &mqtt_cfg, cx_mqtt_event_cb, NULL);
                    if(mqtt_ret != QCM_MQTT_RES_OK)
                    {
                        user_mqtt_info("mqtt client init failed: %d", mqtt_ret);
                        break;
                    }
                    
                    /*!
                    // 获取服务器地址和端口
                    */
                    if(systemset.mqtt_static_addr)
                    {
                        sprintf(mqtt_server, "%s", systemset.wf_mqtt_ip);
                        mqtt_port = systemset.wf_mqtt_port;
                    }else
                    {
                        sprintf(mqtt_server, "%s", cx_auto_config.host_name);
                        mqtt_port = cx_auto_config.port;
                    }
                    user_mqtt_info("mqtt server:%s:%d", mqtt_server, mqtt_port);
                    
                    /*!
                    // 打开TCP连接
                    */
                    cx_mqtt_tcp_opened = 0;  // 重置TCP连接标志
                    mqtt_ret = qcm_mqtt_client_open(cx_mqtt_client_id, mqtt_server, mqtt_port);
                    if(mqtt_ret != QCM_MQTT_RES_OK)
                    {
                        user_mqtt_info("mqtt client open failed: %d", mqtt_ret);
                        qcm_mqtt_client_close(cx_mqtt_client_id);
                        user_mqtt_clint_sta = USER_MQTT_GPRS_INIT;
                        return;     /* 不要留在 CONNECTING 空转重建, 会耗尽 client 句柄 */
                    }
                    
                    /*!
                    // 等待TCP连接成功事件
                    */
                    user_mqtt_info("====wait TCP open result");
                    /* ★ 不能"wait 一次就判结果": cx_mqtt_sem 被 OPEN / CONNECT /
                       SUBSCRIBE / PUBLISH 多个事件共用, 任何历史残留计数都会让这次
                       qosa_sem_wait 立刻返回, 而此时 TCP 事件还没到(cx_mqtt_tcp_opened
                       仍为 0) —— 原来的写法会把自己刚打开、60ms 后就成功的 TCP 判成
                       失败并 close 掉, 然后 100ms 一轮无限重试, 每轮泄漏一个 client
                       句柄; 实测第 6 次 qcm_mqtt_client_create 就返回 0, 之后 MQTT
                       永久连不上(日志: 连续 "==== TCP open failed" + "MQTT TCP
                       Connected Successfully" 交替出现)。
                       这里只认 cx_mqtt_tcp_opened 标志, sem 仅用于分段等待, 最多 15s */
                    {
                        int waited_ms = 0;
                        int spins = 0;
                        while ((cx_mqtt_tcp_opened == 0) && (waited_ms < 15000) && (spins++ < 200))
                        {
                            if (qosa_sem_wait(cx_mqtt_sem, 500) != QOSA_OK)
                            {
                                waited_ms += 500;   /* 真超时: 计入等待时间 */
                            }
                            else
                            {
                                /* 被某个共用事件唤醒(可能只是残留计数),
                                   只计极少时间并靠 spins 兜底, 防止忙等空转 */
                                waited_ms += 10;
                            }
                        }
                    }
                    if(cx_mqtt_tcp_opened == 0)
                    {
                        user_mqtt_info("==== TCP open failed");
                        qcm_mqtt_client_close(cx_mqtt_client_id);
                        user_mqtt_clint_sta = USER_MQTT_GPRS_INIT;
                        return;         /* 本次建链作废, 等 60s 重连定时器再试 */
                    }
                    /*
                     发送MQTT CONNECT报文
                    */
                    const char *client_id = systemset.SN;
                    const char *username = systemset.mqtt_static_addr ? systemset.wf_mqtt_user : cx_auto_config.user_name;
                    const char *password = systemset.mqtt_static_addr ? systemset.wf_mqtt_pwd : cx_auto_config.password;
                    
                    mqtt_ret = qcm_mqtt_client_connect(cx_mqtt_client_id,
                        client_id, strlen(client_id),
                        username, strlen(username),
                        password, strlen(password));
                    
                    if(mqtt_ret == QCM_MQTT_RES_OK)
                    {
                        user_mqtt_info("====wait connect result");
                        /* 同 TCP open: 以 cx_mqtt_connected 标志为准, 最多等 20s */
                        {
                            int waited_ms = 0;
                            int spins = 0;
                            while ((cx_mqtt_connected == 0) && (waited_ms < 20000) && (spins++ < 200))
                            {
                                if (qosa_sem_wait(cx_mqtt_sem, 500) != QOSA_OK)
                                {
                                    waited_ms += 500;
                                }
                                else
                                {
                                    waited_ms += 10;
                                }
                            }
                        }
                        if(cx_mqtt_connected == 0)
                        {
                            user_mqtt_info("==== cx_mqtt_connected is 0");
                            qcm_mqtt_client_close(cx_mqtt_client_id);
                            user_mqtt_clint_sta = USER_MQTT_GPRS_INIT;
                            return;     /* 本次建链作废, 等 60s 重连定时器再试 */
                        }
                    }else{
                        user_mqtt_info("===mqtt connect failed ,ret = %d", mqtt_ret);
                        user_mqtt_clint_sta = USER_MQTT_GPRS_INIT;
                        return;
                    }
                }

                user_mqtt_info("MQTT Connected");

                /*
                订阅主题
                新版本1230API
                第一个订阅主题
                */
                qcm_mqtt_sub_topic_t sub_topic1 = {
                    .topic = {topic_sub_gps_setting, strlen(topic_sub_gps_setting)},
                    .qos = QCM_MQTT_AT_LEAST_ONCE_DELIVERY
                };

                qcm_mqtt_sub_config_t sub_config1 = {
                    .msg_id = 1,
                    .topics = &sub_topic1,
                    .topic_cnt = 1
                };

                ret = qcm_mqtt_client_subscribe(cx_mqtt_client_id, &sub_config1);
                if(ret == QCM_MQTT_RES_OK)
                {
                    user_mqtt_info("======wait subscribe result");
                    qosa_sem_wait(cx_mqtt_sem, QOSA_WAIT_FOREVER);
                }
                
                /*
                第二个订阅主题
                */
                qcm_mqtt_sub_topic_t sub_topic2 = {
                    .topic = {topic_for_upb, strlen(topic_for_upb)},
                    .qos = QCM_MQTT_AT_LEAST_ONCE_DELIVERY
                };

                qcm_mqtt_sub_config_t sub_config2 = {
                    .msg_id = 2,
                    .topics = &sub_topic2,
                    .topic_cnt = 1
                };

                ret = qcm_mqtt_client_subscribe(cx_mqtt_client_id, &sub_config2);
                if(ret == QCM_MQTT_RES_OK)
                {
                    user_mqtt_info("======wait subscribe result2");
                    qosa_sem_wait(cx_mqtt_sem, QOSA_WAIT_FOREVER);
                }

                user_mqtt_clint_sta = USER_MQTT_PUB_REGISTER_MSG;
                user_mqtt_info("MQTT connect OK.");
                break;
            case USER_MQTT_PUB_REGISTER_MSG:

                user_mqtt_clint_sta = USER_MQTT_CLINT_OK;
                user_mqtt_connect_flag = 1;
                user_mqtt_info("USER_MQTT_CLINT_OK");
                SendMsg2MqttForRegisterData();
                /* 联网成功补传最近一段录音 (2026-10-20):
                   断网导致上传中断的文件 header 仍为 COMPLETE, 此处重新触发;
                   已传成功的文件由 s_last_up_ts 去重跳过, 正在录音时
                   header status!=COMPLETE 也会安全返回 */
                SendMsg2MqttForAudData();
                break;
            default:
                if(user_mqtt_clint_sta==USER_MQTT_CLINT_OK)
                {
                    user_mqtt_info("USER_MQTT_CLINT_OK");
                }
                else 
                {
                    user_mqtt_error("should not goto here %d", __LINE__);
                    user_mqtt_clint_sta=USER_MQTT_GPRS_INIT;
                }
                break;
        }
    }while(user_mqtt_clint_sta!=USER_MQTT_CLINT_OK);
}



/* 高频发布共享递增 msg_id (定位包 + 录音上传包):
   固定 msg_id 在录音上传突发期间, 上一包 PUBACK 事件未回调释放即再次发布,
   SDK 报 QCM_MQTT_RES_ERROR_MSG_ID_DUPLICATE(0x8110000D) 整包丢弃
   (2026-10-19 实测: 上传期间定位包 msg_id=1 偶发失败)。
   100~65535 循环避开其它业务固定的 msg_id 1~11; 共享计数器保证
   定位/录音两类在途包之间也永不同号 */
static uint16_t s_mqtt_pub_msg_id = 100;

static uint16_t cx_mqtt_next_pub_msg_id(void)
{
    uint16_t id = s_mqtt_pub_msg_id;
    s_mqtt_pub_msg_id = (s_mqtt_pub_msg_id >= 65535) ? 100 : (uint16_t)(s_mqtt_pub_msg_id + 1);
    return id;
}

void MqttPubUserSensorData(void)
{
    qcm_mqtt_eercode_e ret;
    int len;
    /* gnss_en=0 时关闭定位上传，拦截周期上报/静默结束补发/平台立即取数全部路径 */
    if(systemset.gnss_enable == 0)
        goto end_tab;
    if(user_mqtt_clint_sta != USER_MQTT_CLINT_OK)
        goto end_tab;

    memset(mqtt_msg_pub, 0, sizeof(mqtt_msg_pub));
    (void)cx_mqtt_pub_sensor_data_update(mqtt_msg_pub);
    {
        qosa_size_t safe_len = qosa_strnlen(mqtt_msg_pub, sizeof(mqtt_msg_pub));
        if(safe_len >= sizeof(mqtt_msg_pub))
        {
            user_mqtt_error("sensor payload too long or not terminated");
            return;
        }
        len = (int)safe_len;
        if(len <= 0)
        {
            user_mqtt_error("sensor payload len=%d", len);
            return;
        }
    }

    qcm_mqtt_pub_config_t pub_config = {
        .msg_id = cx_mqtt_next_pub_msg_id(),
        .qos = QCM_MQTT_AT_LEAST_ONCE_DELIVERY,
        .retain = QOSA_FALSE,
        .topic = {topic_pub_gps_update, strlen(topic_pub_gps_update)},
        .payload = {mqtt_msg_pub, len}
    };
    ret = qcm_mqtt_client_publish(cx_mqtt_client_id, &pub_config);
    if(ret != QCM_MQTT_RES_OK)
    {
        user_mqtt_error("publish call failed(ret=%d), topic=%s, len=%d", ret, topic_pub_gps_update, len);
        cx_mqtt_deint();
        return;
    }else{
        user_mqtt_info("======wait publish result");
    }

    user_mqtt_yeinfo.heartping++;

    /* 静默态周期上报: 定位包真正发出去了才收窗关射频。
       放在这里而不是调用方, 是为了避免"未连上->函数直接返回"被误判成发完,
       导致本轮上报被丢掉。发布失败时不收窗, 由 CX_LTE_REPORT_WINDOW_S 兜底到期关。
       实测每轮上报有效占用 10~20s, 原来窗口 180s 要空等 160s。 */
    cx_lte_report_done();

    return;
end_tab:
    return;
}
void MqttPubUserSensorGGAData(char *gga,int len)
{
    qcm_mqtt_eercode_e ret;
    int sendlen;
    if(user_mqtt_clint_sta != USER_MQTT_CLINT_OK)
        goto end_tab;

    memset(mqtt_msg_pub, 0, sizeof(mqtt_msg_pub));
    (void)cx_mqtt_pub_sensor_gga_data(mqtt_msg_pub, gga, len);
    {
        qosa_size_t safe_len = qosa_strnlen(mqtt_msg_pub, sizeof(mqtt_msg_pub));
        if(safe_len >= sizeof(mqtt_msg_pub))
        {
            user_mqtt_error("gga payload too long or not terminated");
            return;
        }
        sendlen = (int)safe_len;
        if(sendlen <= 0)
        {
            user_mqtt_error("gga payload len=%d", sendlen);
            return;
        }
    }


    qcm_mqtt_pub_config_t pub_config = {
        .msg_id = 2,
        .qos = QCM_MQTT_AT_LEAST_ONCE_DELIVERY,
        .retain = QOSA_FALSE,
        .topic = {topic_pub_gps_update, strlen(topic_pub_gps_update)},
        .payload = {mqtt_msg_pub, sendlen}
    };
    ret = qcm_mqtt_client_publish(cx_mqtt_client_id, &pub_config);
    if(ret != QCM_MQTT_RES_OK)
    {
        user_mqtt_error("publish call failed(ret=%d), topic=%s, len=%d", ret, topic_pub_gps_update, sendlen);
        cx_mqtt_deint();
        return;
    }else{
        user_mqtt_info("======wait publish result");
    }

    user_mqtt_yeinfo.heartping++;
    
    return;
end_tab:
    return;
}


void MqttPubUserRegisterData(void)
{
    qcm_mqtt_eercode_e ret;
    int len;
    if(user_mqtt_clint_sta != USER_MQTT_CLINT_OK)
        goto end_tab;

    memset(mqtt_msg_pub, 0, sizeof(mqtt_msg_pub));
    (void)cx_mqtt_pub_register_data(mqtt_msg_pub);
    {
        qosa_size_t safe_len = qosa_strnlen(mqtt_msg_pub, sizeof(mqtt_msg_pub));
        if(safe_len >= sizeof(mqtt_msg_pub))
        {
            user_mqtt_error("register payload too long or not terminated");
            return;
        }
        len = (int)safe_len;
        if(len <= 0)
        {
            user_mqtt_error("register payload len=%d", len);
            return;
        }
    }

    user_mqtt_info("PUB register topic=%s len=%d", topic_for_reg, len);


    qcm_mqtt_pub_config_t pub_config = {
        .msg_id = 3,
        .qos = QCM_MQTT_AT_LEAST_ONCE_DELIVERY,
        .retain = QOSA_FALSE,
        .topic = {topic_for_reg, strlen(topic_for_reg)},
        .payload = {mqtt_msg_pub, len}
    };
    ret = qcm_mqtt_client_publish(cx_mqtt_client_id, &pub_config);
    if(ret != QCM_MQTT_RES_OK)
    {
        user_mqtt_error("publish call failed(ret=%d), topic=%s, len=%d", ret, topic_for_reg, len);
        cx_mqtt_deint();
        return;
    }else{
        user_mqtt_info("======wait publish result");
    }
    return;
end_tab:
    return;
}


void MqttPubUserAlarmData(qosa_int32_t index)
{
    qcm_mqtt_eercode_e ret;
    int len;
    if(user_mqtt_clint_sta != USER_MQTT_CLINT_OK)
        goto end_tab;

    memset(mqtt_msg_pub, 0, sizeof(mqtt_msg_pub));
    (void)cx_msg_alarm_data(mqtt_msg_pub, index);
    {
        qosa_size_t safe_len = qosa_strnlen(mqtt_msg_pub, sizeof(mqtt_msg_pub));
        if(safe_len >= sizeof(mqtt_msg_pub))
        {
            user_mqtt_error("alarm payload too long or not terminated");
            return;
        }
        len = (int)safe_len;
        if(len <= 0)
        {
            user_mqtt_error("alarm payload len=%d", len);
            return;
        }
    }

    qcm_mqtt_pub_config_t pub_config = {
        .msg_id = 4,
        .qos = QCM_MQTT_AT_LEAST_ONCE_DELIVERY,
        .retain = QOSA_FALSE,
        .topic = {topic_pub_alarm, strlen(topic_pub_alarm)},
        .payload = {mqtt_msg_pub, len}
    };
    ret = qcm_mqtt_client_publish(cx_mqtt_client_id, &pub_config);
    if(ret != QCM_MQTT_RES_OK)
    {
        user_mqtt_error("publish call failed(ret=%d), topic=%s, len=%d", ret, topic_pub_alarm, len);
        cx_mqtt_deint();
        return;
    }else{
        user_mqtt_info("======wait publish result");
    }

    user_mqtt_yeinfo.heartping++;

    return;
end_tab:
    return ;
}


void MqttPubUserReSensorData(qosa_int32_t index1, qosa_int32_t index2)
{
    qcm_mqtt_eercode_e ret;
    int len;
    if(user_mqtt_clint_sta != USER_MQTT_CLINT_OK)
        goto end_tab;

    memset(mqtt_msg_pub, 0, sizeof(mqtt_msg_pub));
    (void)cx_msg_Iot_Redata(mqtt_msg_pub, index1, index2);
    {
        qosa_size_t safe_len = qosa_strnlen(mqtt_msg_pub, sizeof(mqtt_msg_pub));
        if(safe_len >= sizeof(mqtt_msg_pub))
        {
            user_mqtt_error("set_res payload too long or not terminated");
            cx_mqtt_deint();
            return;
        }
        len = (int)safe_len;
        if(len <= 0)
        {
            user_mqtt_error("set_res payload len=%d", len);
            return;
        }
    }

    qcm_mqtt_pub_config_t pub_config = {
        .msg_id = 5,
        .qos = QCM_MQTT_AT_LEAST_ONCE_DELIVERY,
        .retain = QOSA_FALSE,
        .topic = {topic_for_red, strlen(topic_for_red)},
        .payload = {mqtt_msg_pub, len}
    };
    ret = qcm_mqtt_client_publish(cx_mqtt_client_id, &pub_config);
    if(ret != QCM_MQTT_RES_OK)
    {
        user_mqtt_error("publish call failed(ret=%d), topic=%s, len=%d", ret, topic_for_red, len);
        return;
    }else{
        user_mqtt_info("======wait publish result");
    }

    user_mqtt_yeinfo.heartping++;

    return;
end_tab:
    return;
}

void MqttPubUserBTData(void)
{
    qcm_mqtt_eercode_e ret;
    int payload_len;

    // WORK_LED_ON();

    if(user_mqtt_clint_sta != USER_MQTT_CLINT_OK || bt_msg_number <= 0)
    {
        goto end_tab;
    }

    memset(mqtt_bt_msg_pub, 0, sizeof(mqtt_bt_msg_pub));
    mqtt_bt_msg_len = 0;
    cx_make_bt_data(mqtt_bt_msg_pub, 16);
    payload_len = mqtt_bt_msg_len;
    if(payload_len <= 0)
    {
        user_mqtt_error("bt payload len=%d", payload_len);
        goto end_tab;
    }

    qcm_mqtt_pub_config_t pub_config = {
        .msg_id = 10,
        .qos = QCM_MQTT_AT_LEAST_ONCE_DELIVERY,
        .retain = QOSA_FALSE,
        .topic = {topic_pub_bt_data, strlen(topic_pub_bt_data)},
        .payload = {mqtt_bt_msg_pub, payload_len}
    };

    ret = qcm_mqtt_client_publish(cx_mqtt_client_id, &pub_config);
    if(ret != QCM_MQTT_RES_OK)
    {
        user_mqtt_error("publish call failed(ret=%d), topic=%s, len=%d", ret, topic_pub_bt_data, payload_len);
        cx_mqtt_deint();
        goto end_tab;
    }else
    {
        user_mqtt_info("======wait publish result");
        user_mqtt_yeinfo.heartping++;
    }

end_tab:
    cx_bt_data_clean();
    // WORK_LED_OFF();
}

/*===========================================================================
 * NAND 录音上传 (g2 协议)
 * 13 字节帧头 + 音频数据, 发布到 /11/<SN>/amr
 * 帧头: [0-3]文件时间戳(int) [4-7]本包数据长度(int) [8]包序号低字节
 *       [9]0xf0=首包/0x00=中间/0x0f=末包 [10]=1历史数据 [11-12]=0
 ===========================================================================*/
int MqttPubUserAmrAudioData(unsigned char *audio, int len)
{
    qcm_mqtt_eercode_e ret;
    /* msg_id 逐包递增 (共享计数器 cx_mqtt_next_pub_msg_id, 与定位包同池):
       固定 msg_id 时, 若上一包的 ACK 事件尚未释放, 立即发下一包会触发 SDK 的
       QCM_MQTT_RES_ERROR_MSG_ID_DUPLICATE 而整包丢弃 (实测 102 包丢 66 包;
       后又实测定位包固定 msg_id=1 在上传突发期间撞重复被丢, 故统一递增) */
    int retry = 0;

    if (user_mqtt_clint_sta != USER_MQTT_CLINT_OK) {
        user_mqtt_error("aud upload: mqtt not ready");
        return -1;
    }
    if (audio == QOSA_NULL || len <= 13) {
        return -1;
    }

    for (retry = 0; retry < 3; retry++) {
        qcm_mqtt_pub_config_t pub_config = {
            .msg_id = cx_mqtt_next_pub_msg_id(),
            .qos = QCM_MQTT_AT_LEAST_ONCE_DELIVERY,
            .retain = QOSA_FALSE,
            .topic = {topic_pub_aud_upload, strlen(topic_pub_aud_upload)},
            .payload = {(char *)audio, (uint32_t)len}
        };
        ret = qcm_mqtt_client_publish(cx_mqtt_client_id, &pub_config);
        if (ret != QCM_MQTT_RES_OK) {
            user_mqtt_error("aud publish failed(ret=%d), retry=%d", ret, retry);
            cx_mqtt_deint();
            qosa_task_sleep_ms(1000);
            continue;
        }
        /* 等待发布回调 */
        qosa_sem_wait(cx_mqtt_sem, 5000);
        return 0;
    }
    user_mqtt_error("aud upload failed after 3 retries");
    return -1;
}

void MqttPubUserBTMacData(void) {
    qcm_mqtt_eercode_e ret;
    int payload_len;
    int i;
    int j;
    int num;
    cJSON *root = QOSA_NULL;
    cJSON *dataobj = QOSA_NULL;
    char *json_str = QOSA_NULL;

    // WORK_LED_ON();

    if(user_mqtt_clint_sta != USER_MQTT_CLINT_OK || cx_mac_name_num <= 0)
    {
        goto end_tab;
    }

    root = cJSON_CreateObject();
    if(root == QOSA_NULL)
    {
        user_mqtt_error("create bt mac root failed");
        goto end_tab;
    }

    cJSON_AddStringToObject(root, "type", "mac");
    dataobj = cJSON_CreateObject();
    if(dataobj == QOSA_NULL)
    {
        user_mqtt_error("create bt mac data object failed");
        goto end_tab;
    }
    cJSON_AddItemToObject(root, "data", dataobj);

    num = cx_mac_name_num > 5 ? 5 : cx_mac_name_num;
    for(i = 0; i < num; i++)
    {
        cJSON *item_obj = cJSON_CreateObject();
        cJSON *scanarr = QOSA_NULL;
        char idbuf[9] = {0};
        char databuf[21] = {0};
        char item_name[16];
        int scan_num;

        if(item_obj == QOSA_NULL)
        {
            user_mqtt_error("create bt mac item failed");
            goto end_tab;
        }

        memcpy(idbuf, cx_mac_name[i].id.id_str, 8);
        idbuf[8] = '\0';

        scan_num = (int)cx_mac_name[i].data_len;
        if(scan_num > (int)sizeof(cx_mac_name[i].data))
            scan_num = (int)sizeof(cx_mac_name[i].data);
        if(scan_num > 10)
            scan_num = 10;
        for(j = 0; j < scan_num; j++)
        {
            snprintf(&databuf[j * 2], sizeof(databuf) - (size_t)(j * 2), "%02X", cx_mac_name[i].data[j]);
        }

        snprintf(item_name, sizeof(item_name), "data%d", i + 1);
        cJSON_AddStringToObject(item_obj, "id", idbuf);
        cJSON_AddStringToObject(item_obj, "data", databuf);

        scanarr = cJSON_CreateArray();
        if(scanarr == QOSA_NULL)
        {
            cJSON_Delete(item_obj);
            user_mqtt_error("create bt mac scanlist failed");
            goto end_tab;
        }

        scan_num = cx_mac_name[i].bt_num > CX_RSSI_NUM_MAX ? CX_RSSI_NUM_MAX : (int)cx_mac_name[i].bt_num;
        for(j = 0; j < scan_num; j++)
        {
            cJSON *scan_item = cJSON_CreateObject();
            if(scan_item == QOSA_NULL)
            {
                cJSON_Delete(scanarr);
                cJSON_Delete(item_obj);
                user_mqtt_error("create bt mac scan item failed");
                goto end_tab;
            }
            cJSON_AddNumberToObject(scan_item, "time", (double)cx_mac_name[i].time[j]);
            cJSON_AddNumberToObject(scan_item, "rssi", (double)cx_mac_name[i].rssi[j]);
            cJSON_AddItemToArray(scanarr, scan_item);
        }

        cJSON_AddItemToObject(item_obj, "scanlist", scanarr);
        cJSON_AddItemToObject(dataobj, item_name, item_obj);
    }

    json_str = cJSON_PrintUnformatted(root);
    if(json_str == QOSA_NULL)
    {
        user_mqtt_error("print bt mac json failed");
        goto end_tab;
    }

    payload_len = (int)strlen(json_str);
    if(payload_len <= 0 || payload_len >= (int)sizeof(mqtt_bt_msg_pub))
    {
        user_mqtt_error("bt mac payload len invalid=%d", payload_len);
        goto end_tab;
    }

    memset(mqtt_bt_msg_pub, 0, sizeof(mqtt_bt_msg_pub));
    memcpy(mqtt_bt_msg_pub, json_str, (size_t)payload_len);

    qcm_mqtt_pub_config_t pub_config = {
        .msg_id = 11,
        .qos = QCM_MQTT_AT_LEAST_ONCE_DELIVERY,
        .retain = QOSA_FALSE,
        .topic = {topic_pub_bt_data, strlen(topic_pub_bt_data)},
        .payload = {mqtt_bt_msg_pub, payload_len}
    };

    ret = qcm_mqtt_client_publish(cx_mqtt_client_id, &pub_config);
    if(ret != QCM_MQTT_RES_OK)
    {
        user_mqtt_error("publish call failed(ret=%d), topic=%s, len=%d", ret, topic_pub_bt_data, payload_len);
        cx_mqtt_deint();
        goto end_tab;
    }else
    {
        user_mqtt_info("======wait publish result");
        user_mqtt_yeinfo.heartping++;
    }

end_tab:
    if(json_str != QOSA_NULL)
    {
        free(json_str);
    }
    if(root != QOSA_NULL)
    {
        cJSON_Delete(root);
    }
    cx_bt_mac_data_clean();
    // WORK_LED_OFF();
}
