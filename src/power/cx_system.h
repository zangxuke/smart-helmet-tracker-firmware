/*================================================================
  Copyright (c) 2021, Quectel Wireless Solutions Co., Ltd. All rights reserved.
  Quectel Wireless Solutions Proprietary and Confidential.
=================================================================*/
    
/*=================================================================

						EDIT HISTORY FOR MODULE

This section contains comments describing changes made to the module.
Notice that changes are listed in reverse chronological order.

WHEN			  WHO		  WHAT, WHERE, WHY
------------	 -------	 -------------------------------------------------------------------------------

=================================================================*/


#ifndef _CX_SYSTEM_H__
#define _CX_SYSTEM_H__



#ifdef __cplusplus
extern "C" {
#endif

#include "qosa_def.h"



#define PARAM_VERSION           (0x5A1C)  // 0x5A1C: 新增 uwb_i (UWB 电量上报间隔)

#define GNSS_NORMAL             0
#define GNSS_NTRIP_RTCM         1
#define GNSS_QL_SDK_RTCM        2
#define GNSS_HTTPS_NTRIP_RTCM   3

typedef struct 
{
    qosa_uint32_t upload_cnt;
    qosa_uint32_t chip_id;
    qosa_uint32_t version;            // version
    qosa_uint32_t uart_send_delay;    //设置握手时间间隔
    qosa_uint32_t Interval;           //设置自动上传时间间隔_
    qosa_uint32_t work_mode;          // module work mode
    qosa_uint8_t ble_power;           // G-sensor alarm level
    qosa_uint8_t car_led;             // light 
    qosa_uint8_t start_audio;         // power on audio play
    qosa_uint8_t gnss_br;             // 0:9600, 1 115200
    char SN[16];              //SN
    qosa_uint8_t snuser;              //SN是否已经设置
    qosa_uint8_t saveflag;
    qosa_uint8_t fotaflag;            //升级标志
    qosa_uint8_t rcv1;            //预留
    qosa_uint8_t updateinfo;          //升级标志
    // call ,1: hat high level alarm,uncap; 2: hat low level alarm,uncap; 
    // 0 will close hat alarm
    qosa_uint8_t hat_mode;            
    qosa_uint8_t gps_mode;            // 0:beidou,1,gps,2,gps+beidou
    qosa_uint8_t ext_vdd_en;          // 1~7
    qosa_uint8_t fall_h;              // high     uint 0.1m
    qosa_uint8_t fall_fs;             // fall speed,   uint 0.1g
    qosa_uint8_t fall_ac;             // acceleration that often appeared in crash
    qosa_uint16_t gnss_enable;        // gnss enable
    qosa_uint16_t ti;                 // acceleration that often appeared in crash
    qosa_uint16_t tl;                 // acceleration that often appeared in crash
    qosa_uint16_t aud_level;          // set audio volume,default value is 7, range is 1~11,max value is 11
    qosa_uint16_t wifi_enable;        //固件地址和信息
    qosa_uint16_t wf_mqtt_port;       //固件地址和信息
    char wifi_name[32];       //固件地址和信息
    char wifi_pwd[32];        //固件地址和信息
    char wf_mqtt_ip[32];      //固件地址和信息
    char wf_mqtt_user[32];    //固件地址和信息
    char wf_mqtt_pwd[32];     //固件地址和信息
    qosa_uint8_t mqtt_static_addr;
    qosa_uint16_t silent_timeout;
    qosa_uint16_t silent_offset;
    qosa_uint32_t silent_switch;
    qosa_uint32_t silent_interval;
    qosa_uint32_t rtk_mode;
    char ntrip_ip[32];        //固件地址和信息
    int ntrip_port;         //固件地址和信息
    char ntrip_name[32];      //固件地址和信息
    char ntrip_pwd[32];       //固件地址和信息
    char ntrip_mount[32];     //固件地址和信息
    char apn[32];             //固件地址和信息
    char qx_name[32];         //固件地址和信息
    char qx_pwd[32];          //固件地址和信息
    char mqtt_rtcm[64];       //固件地址和信息
    qosa_uint32_t ble_play;
    qosa_uint32_t esp32_flag;         // 0: is tlsr8258,1:eps32
    qosa_uint16_t min_csq_silent_reconnect;
    qosa_uint16_t min_csq_work_reconnect;
    qosa_uint16_t min_csq_resend;
    qosa_uint16_t silent_reconnect_timeout;
    qosa_uint16_t work_reconnect_timeout;
    qosa_uint16_t para_new_flag;
    qosa_uint16_t ps_level;  // jiejin 10bit
    qosa_uint16_t als_level;  // guang qiangdu 16bit
    qosa_uint16_t ir_level;   // hongwai 10bit
    qosa_uint16_t hat_audio_play;
    qosa_uint16_t aud_record_switch;
    char http_host_ip[64];
    qosa_uint32_t http_host_port;
    qosa_uint32_t record_t;
    qosa_uint32_t uwb_en;
    qosa_uint32_t sleep_dis;
    qosa_uint32_t com1_bitrate;
    qosa_uint32_t com2_bitrate;
    qosa_uint32_t com3_bitrate;
    qosa_uint32_t com4_bitrate;
    qosa_uint32_t reve_data[10];
    qosa_uint16_t aud_mic_gain;         // ES8311 MIC PGA 增益档 0~7, 每档6dB(0x16=0x20|档), 默认4(+24dB)
  
    int audio_speed;            //预留
    qosa_uint16_t device_type; // 0: pro (SOS长按告警生效) 1: basic (SOS长按告警失效)
    qosa_uint32_t silent_send_bat_interval; // silent_bat_i: 静默模式下电量/定位上报间隔(秒), >=30生效, 默认7200
    qosa_uint32_t charger_bat_i;            // charger_bat_i: USB充电接入时电量上报间隔(秒), >10生效, 默认600
    qosa_uint32_t send_bat_fix7_7_onoff;    // send_77_sw: 静默模式固定上报开关(配合每天7点/19点上报), 默认1
    qosa_uint32_t uwb_i;                    // uwb_i: 向 UWB 模块上报本机电量的间隔(秒), 默认60
  }_system_setings;


extern _system_setings systemset;

extern int cx_g_3v3_user_flag;

extern void cx_load_defualt_cfg(int flag);
extern void cx_ble_sleep_set(int en);
extern void cx_set_board_workrun(void);

#ifdef __cplusplus
} /*"C" */
#endif

#endif /* _CX_SYSTEM_H__ */