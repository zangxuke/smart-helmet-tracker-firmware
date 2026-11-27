#ifndef __CX_PROTOCOL_JSON_
#define __CX_PROTOCOL_JSON_


#define SW_VERSION      "Z26.11.23"


#define APP_SUCCESS     0x00
#define APP_FAIL        0x01
#define APP_ERROR_CMD   0x02

extern unsigned int cx_rtcm_data_cnt;
extern unsigned char g_cx_usb_connect;    // 0, no usb, 1 insert usb
extern int cx_mqtt_pub_register_data(char *data_ptr);
// extern int cx_mqtt_pub_record_data(char *data_ptr);
extern int cx_mqtt_pub_sensor_data(char *data_ptr);
extern int cx_mqtt_pub_sensor_data_update(char *data_ptr);
extern int cx_mqtt_pub_sensor_gga_data(char *data_ptr,char *gga,int len);
extern int cx_mqtt_sub_cmd_decode(const char *Payload,unsigned short len);
extern void cx_send_fota_error(int);
extern void cx_send_uwb_fota_error(int);
extern int cx_msg_Iot_Redata(char *data_ptr,int index1, int index2);
extern int cx_msg_alarm_data(char *data_ptr, int index);
extern void cx_usb_detect_init(void);

extern int bmp280_chip_id;         // bmp280оƬID
extern int bma250_chip_id;         // bma250оƬID
extern int bma250_x,bma250_y,bma250_z; // ���ٶȼƵ�x��y��z������

#endif

