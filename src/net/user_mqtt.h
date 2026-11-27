
#ifndef __USER_MQTT__
#define __USER_MQTT__

#include "cx_system.h"


#define USER_MQTT_DEBUG             //

#define MQTT_YUN_COMPANY_NAME       "xxtopic"

#define AMC_PUB_LENGTH_MAX          (1024 * 5 + 50)
#define MQTT_MSG_WRITE_BUF_SIZE     (1024 * 5 + 50)
#define MQTT_MSG_READ_BUF_SIZE      (1024 * 3)
#define BT_DATA_BUF_SIZE            (1024 * 2)
#define WIFI_DATA_BUF_SIZE          (1024 + 256)
#define EEG_DATA_BUF_SIZE           (1024 * 5 + 50)


extern char mqtt_msg_read_buf[];                //  
extern char mqtt_msg_write_buf[];               //  
extern char mqtt_msg_pub[];                     // 
extern char mqtt_bt_msg_pub[];

extern int mqtt_bt_msg_len;

#define AIOT_TIMER_ID                 0x08
#define HEART_TIMER_ID                0x06
#define IOTDATA_TIMER_ID              0x04
#define LED_TIMER_ID                  0x10
#define AUD_RECODD_TIMER_ID           0x12


extern char topic_for_reg[];             //register topic, publish
extern char topic_pub_gps_update[];      //gps update topic, publish
extern char topic_pub_aud_upload[];      //audio upload topic, publish

extern char topic_sub_gps_setting[];    //gps settring, subscribe
extern char topic_pub_alarm[];    //alarm, subscribe

// not used for cx devices
extern char topic_for_upb[];            //
extern char topic_for_red[];            //

extern char topic_pub_gps_ol[];

extern char global_imei[];
extern char global_imsi[];
extern char global_imei[];


typedef enum
{
    MQTT_SLEEP_TIME_MS=5000U,
    MQTT_YIELD_TIME_MS=140000U,
    MQTT_YIELD_INTERVAL_MS=1000U,
    MQTT_REQUEST_TIMEOUT_MS=60000U,  //
    MQTT_KEEPALIVE_INTERVAL_MS=3600000U,
    IOTDATA_TIMER_MS=10000U,
    LED_TIMER_MS=1000U,
    AUD_RECORD_TIMER_MS=30000U,
} MQTT_TIEMS_T;



typedef enum
{
    USER_MQTT_GPRS_INIT = 0,             //
    USER_MQTT_PARMA_INIT,            //
    USER_MQTT_AUTH_INIT,             //
    USER_MQTT_CONNECTING,            //
    USER_MQTT_PUB_REGISTER_MSG,      //
    USER_MQTT_NO_SIGNEL,      //
    USER_MQTT_CLINT_OK,              //
} USER_MQTT_CLINT_STA_T;

typedef struct 
{
    qosa_uint32_t heartping;
}user_mqtt_info_t;

extern user_mqtt_info_t user_mqtt_info;
extern USER_MQTT_CLINT_STA_T    user_mqtt_clint_sta;
extern int user_mqtt_connect_flag;
extern user_mqtt_info_t user_mqtt_yeinfo; //


extern qosa_uint32_t Heart_T;
extern qosa_uint32_t IotData_T;

extern char global_imei[32];
extern char global_imsi[32];
extern char global_iccid[32];
extern char global_mode[32];

extern void MqttPubUserHeartData(void);
extern void Iotdata_Timer_Start(qosa_uint32_t TIMER_ID, qosa_uint32_t ms);
extern void MqttPubUserSensorData(void);
extern void MqttPubUserBTMacData(void);
extern void MqttPubUserBTData(void);
extern void MqttPubUserRegisterData(void);
extern void SendMsg2MainForMqttStart(void);
extern void cx_pthread_yield_func(int timeout);
extern void MqttPubUserReSensorData(qosa_int32_t index1, qosa_int32_t index2);
extern void Mqtt_InitConnect_Start(void);
extern int check_send_data_net(void);
extern void cx_mqtt_deint(void );
extern void cx_mqtt_reset_session(void);
extern void MqttPubUserAlarmData(qosa_int32_t index);
extern int MqttPubUserAmrAudioData(unsigned char *audio, int len);
extern void user_mqtt_topic_aud_upload_init(void);


#endif

