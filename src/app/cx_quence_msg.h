#ifndef __CX_QUENCE_MSG_H__
#define __CX_QUENCE_MSG_H__



#include "qosa_def.h"
#include "cx_audio.h"

// Type definitions for compatibility
// typedef qosa_int32_t qosa_int32_t;

typedef struct
{
    qosa_uint32_t id;
    qosa_uint32_t param1;
    qosa_uint32_t param2;
    qosa_uint32_t param3;
} cx_event_t;

typedef cx_event_t ql_event_t;


typedef enum
{
   MSG_IOT_TASK_START_MQTT=0x100,
   MSG_IOT_TASK_SENDDATA_MQTT,
   MSG_IOT_TASK_SEND_GNSS_MQTT,
   MSG_IOT_TASK_SENDBT_MQTT,
   MSG_IOT_TASK_NMEA_GGA,
   MSG_IOT_TASK_NMEA_FRESET,
   MSG_IOT_TASK_REGISTER_MQTT,
   MSG_IOT_TASK_GET_SENSOR_DATA,
   MSG_IOT_TASK_START_BLE,
   MSG_IOT_TASK_SENDDATA_BLE,
   MSG_IOT_TASK_HeartDATA_MQTT,
   MSG_IOT_TASK_REDATA_MQTT,
   MSG_IOT_TASK_PARAMETER_MQTT,
   MSG_IOT_TASK_OTA_MQTT,
   MSG_IOT_TASK_SENDALARM_MQTT,
   MSG_IOT_TASK_RECORD_AUDIO_DATA,
   MSG_IOT_TASK_STOP_RECORD,
   MSG_IOT_TASK_TTS_AUDIO,
   MSG_IOT_TASK_MQTT_RTCM_DATA,
   MSG_IOT_TASK_WIFI_CONNECT,
   MSG_IOT_TASK_MAIN_SAVE_PARAMETER,
   MSG_IOT_TASK_AT_SLEEP_CMD,
   MSG_IOT_TASK_FTP_OTA,
   MSG_IOT_TASK_TF_FORMAT,
   // New message types
   MSG_IOT_TASK_START_BT_SCAN,
   MSG_IOT_TASK_UART_PASS_MQTT,
   MSG_IOT_TASK_UWBOTA_MQTT,
   MSG_IOT_TASK_MQTT_RCV_DATA,
   MSG_IOT_TASK_RTK_MODE,
   MSG_IOT_TASK_BLE_PLAY,
   MSG_IOT_TASK_OFF_LINE_DATA,
   MSG_IOT_TASK_KEY_SOS_UP,
   MSG_IOT_TASK_KEY_SOS_DOWN,
   MSG_IOT_TASK_KEY_AMR_UP,
   MSG_IOT_TASK_KEY_AMR_DOWN,
   MSG_IOT_TASK_KEY_2_UP,
   MSG_IOT_TASK_KEY_2_DOWN,
   MSG_IOT_TASK_KEY_3_UP,
   MSG_IOT_TASK_KEY_3_DOWN,
   MSG_IOT_TASK_KEY_REPLAY_UP,
   MSG_IOT_TASK_KEY_REPLAY_DOWN,
   MSG_IOT_TASK_AUD_ONOFF_DOWN,
   MSG_IOT_TASK_AUD_ONOFF_UP,
   MSG_IOT_TASK_KEY_CHECK,
   MSG_IOT_TASK_SEND_OLD_AUD,
   MSG_IOT_TASK_DELETE_OLD_AUD,
   MSG_IOT_TASK_NAND_SAVE,
   MSG_IOT_TASK_NAND_FILE_INIT,
   MSG_IOT_TASK_AUD_ABORT_CLEAR,
   MSG_IOT_TASK_MAIN_SENSEOR,
   MSG_IOT_TASK_LED_FLAG,
}CX_QUENCE_MSG_TASK_T;


extern void Mqtt_InitConnect_Start(void);
extern void SendMsg2MainForMqttStart(void);
extern void SendMsg2MqttForReIotData(qosa_int32_t index1,qosa_int32_t index2);
extern void SendMsg2MqttForIotGnssData(void);
extern void SendMsg2MqttForRegisterData(void);
extern void SendMsg2MqttForAudAbort(void);
extern void SendMsg2MqttForIotAlarm(qosa_int32_t index);
extern void SendMsgGga2NtripData(char *p,int len);
extern void SendMsgFtp2Fota(void);
extern void SendMsgTFFormat(void);
extern void SendMsgFtp2Fota(void);
extern void SendMsgNMEAcmdFreset(void);
// New function declarations
extern void SendMsg2MqttForIotHeart(void);
extern void SendMsg2MqttForIotData(void);
extern void SendMsg2MqttForBTData(void);
extern void SendMsg2MqttForOTAData(void);
extern void SendMsg2MqttForUWBOTAData(void);
extern void SendMsg2AudioForTTSKey(qosa_int32_t index,qosa_int32_t index2);
extern void recvMsgMqttForWifiSettingData(qosa_int32_t index);

extern void SendMsg2MqttForUartPassData(qosa_int32_t);
extern void SendMsgMqttForMainSave(qosa_uint32_t flag);
extern void SendMsg2MqttForStartBTScan(void);
extern void SendMsg2MqttForOffLineData(void);
extern void SendMsg2AudioForSOSKeyDown(qosa_int32_t index);
extern void SendMsg2AudioForSOSKeyUp(qosa_int32_t index);
extern void SendMsg2MqttForAudData(void);
extern void SendMsg2MqttForDeletAudData(void);
extern void SendMsg2MqttForAudDataSave(qosa_int32_t buffer,qosa_int32_t len,qosa_int32_t flag);
extern void SendMsg2MqttForAudFileInit(void);

extern void SendMsg2AudioForAMRKeyDown(qosa_int32_t index);
extern void SendMsg2AudioForAMRKeyUp(qosa_int32_t index);

extern void SendMsg2KeyForKey2Down();
extern void SendMsg2KeyForKey2Up();
extern void SendMsg2KeyForKey3Down();
extern void SendMsg2KeyForKey3Up();
extern void SendMsg2KeyForReplayDown();
extern void SendMsg2KeyForReplayUp();
extern void SendMsg2KeyForAudOnOffDown();
extern void SendMsg2KeyForAudOnOffUp();

extern void SendMsg2AudioForStartRecord(void);
extern void SendMsg2AudioForStopRecord(void);

extern void SendMsg2MqttForRtkModeData(void);
extern void SendMsg2mainForSensorData(void);

extern void SendMsg2mainForLedSet(int status, int flag);

#endif
