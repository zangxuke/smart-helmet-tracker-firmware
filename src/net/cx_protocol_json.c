/*===========================================================================
 * include files
 ===========================================================================*/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>


#include "qosa_sys.h"
#include "qosa_log.h"
#include "qosa_dev.h"
#include "qosa_power.h"
#include "qosa_network.h"

#include "cx_system.h"
#include "cx_flash.h"
#include "cx_uart.h"
#include "cx_main.h"
#include "cx_gps.h"
#include "cx_uart_cmd.h"
#include "cx_datacall.h"
#include "cx_silent.h"

#include "cx_auto_config.h"
#include "user_mqtt.h"
#include "cJSON.h"

#include "cx_fota_ftp.h"
#include "cx_protocol_json.h"
#include "cx_quence_msg.h"
#include "cx_uwb_control.h"

#include "cx_nmea_task.h"
#include "qosa_usb.h"
#include "cx_audio.h"
#include "cx_nand_audio.h"

#include "bma255.h"
#include "bmp280.h"

//#include "cx_sdemmc.h"  // 文件不存在，暂时注释，如果代码中使用了相关函数，需要实现或移除

/*===========================================================================
 *Definition
 ===========================================================================*/
#define CX_PRO_DEBUG  1
#ifdef CX_PRO_DEBUG
    #define cx_protocol_info(format, ...)  mprintf( format "\r\n", ##__VA_ARGS__)
    #define cx_protocol_error(format, ...) mprintf( "[error]%s() %d " format "\r\n", /*__FILE__,*/ __FUNCTION__, __LINE__, ##__VA_ARGS__)
#else
    #define cx_protocol_info(format, ...)
    #define cx_protocol_error(format, ...)
#endif

unsigned char g_cx_usb_connect = 0;    // 0, no usb, 1 insert usb
unsigned char g_cx_usb_change = 0;    // 0, no change, 1 change

/*
 * 加速度计和气压计的芯片ID，默认为0，实际值在初始化时读取并赋值
 */
int bmp280_chip_id = 0;         // bmp280芯片ID
int bma250_chip_id = 0;         // bma250芯片ID
int bma250_x,bma250_y,bma250_z; // 加速度计的x、y、z轴数据

static qosa_uint32_t Cx_Usb_Detect_Handler(qosa_usb_vbus_state_e state, void *ctx)
{   
    (void)ctx;
    g_cx_usb_connect = (state == QOSA_USB_VBUS_CONNECT) ? 1 : 0;
    g_cx_usb_change = 1;
    //if(states)
    //{
    //    mprintf("[OPEN]USB Connect\r\n");
    //} 
    //else
    //    mprintf("[OPEN]USB Disconnect\r\n");
    return 0;
}

void cx_usb_detect_init(void)
{
    qosa_usb_bind_vbus_cb(Cx_Usb_Detect_Handler);
    /* 开机前已插 USB 时不会再有 VBUS 状态变化中断, 需主动读一次初始状态
       (对齐旧版本 ql_usb_connect_state()), 否则 g_cx_usb_connect 会一直保持 0 */
    g_cx_usb_connect = (qosa_usb_get_vbus_state() == QOSA_USB_VBUS_CONNECT) ? 1 : 0;
    g_cx_usb_change = 1;
    mprintf("[USB] detect init, vbus_connect=%d\r\n", g_cx_usb_connect);
}

/**
 * @brief 构建并填充MQTT注册数据
 * 
 * 该函数用于构造设备注册到MQTT服务器时所需的JSON格式数据。
 * 收集设备的各种信息（序列号、IMEI、ICCID、软件版本、硬件信息等），
 * 并将其组织成JSON格式，复制到提供的缓冲区中。
 * 
 * @param data_ptr 指向用于存储生成的JSON字符串的缓冲区指针
 *                 调用者需要确保缓冲区有足够的空间容纳JSON数据
 * 
 * @return qosa_int32_t 生成的JSON字符串的长度（字节数）
 * 
 * @note 函数内部会动态分配内存用于JSON字符串格式化，使用完毕后会自动释放
 * @note 如果systemset.updateinfo标志位为1，会将更新信息保存到Flash并清除标志位
 */
qosa_int32_t cx_mqtt_pub_register_data(char *data_ptr) {
    qosa_int32_t len;
    char *buf_String;
    char tempbuf[256]={0};
    cJSON * root =  cJSON_CreateObject();

    strcpy(tempbuf,systemset.SN);
    cJSON_AddItemToObject(root, "sn", cJSON_CreateString(tempbuf));

    cJSON_AddItemToObject(root, "imei", cJSON_CreateString(global_imei));

    cJSON_AddItemToObject(root, "iccid", cJSON_CreateString(global_iccid));
    cJSON_AddItemToObject(root, "pk", cJSON_CreateString(cx_auto_config.pk));

    cJSON_AddItemToObject(root, "version", cJSON_CreateString(SW_VERSION));
    memset(tempbuf,0,sizeof(tempbuf));
    sprintf(tempbuf,"%d",systemset.Interval);
    cJSON_AddItemToObject(root, "mode", cJSON_CreateString(tempbuf));

    memset(tempbuf,0,sizeof(tempbuf));
    sprintf(tempbuf,"%d,%d,%d", systemset.fall_h, systemset.fall_fs, systemset.fall_ac);
    cJSON_AddItemToObject(root, "fall", cJSON_CreateString(tempbuf));

    /* 获取并添加传感器芯片ID信息（加速度计和气压计） */
    memset(tempbuf,0,sizeof(tempbuf));
    bmp280_chip_id = bmp280_get_chip_id();
    bma250_chip_id = bma250e_get_chip_id();
    sprintf(tempbuf,"%x,%x", bma250_chip_id, bmp280_chip_id);

    cJSON_AddItemToObject(root, "hw", cJSON_CreateString(tempbuf));
    if(systemset.gnss_br == 0)
        cJSON_AddItemToObject(root, "br", cJSON_CreateString("9600"));
    else
        cJSON_AddItemToObject(root, "br", cJSON_CreateString("115200"));

    /* uwb_ver: UWB模块版本串 sn=.. hw=.. cbid=.. fw=.. */
    memset(tempbuf,0,sizeof(tempbuf));
    sprintf(tempbuf,"%s", cx_g_uwb_version);
    cJSON_AddItemToObject(root, "uwb_ver", cJSON_CreateString(tempbuf));

    /* 检查并处理系统参数更新标志 */
    if(systemset.updateinfo==1) {
        systemset.updateinfo=0;
        cx_save_flash_params(&systemset);
    }
    buf_String=cJSON_Print(root);
    len = strlen(buf_String);
    strcpy(data_ptr,buf_String);

    cx_protocol_info("%s",data_ptr);
    cJSON_Delete(root);
    free(buf_String);
    return len;
}

qosa_int32_t cx_msg_alarm_data(char *data_ptr, qosa_int32_t index)
{
    qosa_int32_t len;
    char *buf_String;
    char tempbuf[128]={0};
    cJSON * root =  cJSON_CreateObject();
    
    sprintf(tempbuf,"%s",alarm_define[index]);
    cJSON_AddItemToObject(root, "type", cJSON_CreateString(tempbuf));
    if(index == ALARM_NEAR)
    {
        //sprintf(tempbuf,"%s",sn_data);
        //memset(sn_data, 0, sizeof(sn_data));
        //sn_len = 0;
    }else if(index == ALARM_SOS)
    {
        sprintf(tempbuf,"1");
    }else if(index == ALARM_UNCAP_OPEN)
    {
        sprintf(tempbuf,"1");
    }else if(index == ALARM_UNCAP_CLOSE)
    {
        sprintf(tempbuf,"0");
    }else if(index == ALARM_FALL)
    {
        sprintf(tempbuf,"1");
    }else if(index == ALARM_SILENT)
    {
        sprintf(tempbuf,"1");
    }else if(index == ALARM_SILENT_END)
    {
        sprintf(tempbuf,"0");
    }else if(index == ALARM_POWER_OFF)
    {
        sprintf(tempbuf,"off");
    }
    else
    {
        sprintf(tempbuf,"a5a5");
    }
    cJSON_AddItemToObject(root, "value", cJSON_CreateString(tempbuf));
    
    buf_String=cJSON_Print(root);
    len = strlen(buf_String);
    strcpy(data_ptr,buf_String);
    cx_protocol_info("%s",data_ptr);
    cJSON_Delete(root);
    free(buf_String);
    return len;
}


int cx_mqtt_pub_sensor_data(char *data_ptr)
{
    qosa_int32_t len;
    char *buf_String;
    char tempbuf[64] = {0};

    if (data_ptr == QOSA_NULL)
    {
        return -1;
    }

    cJSON *root = cJSON_CreateObject();
    if (root == QOSA_NULL)
    {
        return -1;
    }

    unsigned int _time = (unsigned int)time(NULL);

    snprintf(tempbuf, sizeof(tempbuf), "%s", systemset.SN);
    cJSON_AddItemToObject(root, "deviceid", cJSON_CreateString(tempbuf));

    snprintf(tempbuf, sizeof(tempbuf), "%d", module_data.bvol);
    cJSON_AddItemToObject(root, "battery_vol", cJSON_CreateString(tempbuf));
    snprintf(tempbuf, sizeof(tempbuf), "%d", module_data.mvol);
    cJSON_AddItemToObject(root, "battery_level", cJSON_CreateString(tempbuf));

    snprintf(tempbuf, sizeof(tempbuf), "%d", module_data.csq);
    cJSON_AddItemToObject(root, "csq", cJSON_CreateString(tempbuf));

    snprintf(tempbuf, sizeof(tempbuf), "%u", _time);
    cJSON_AddItemToObject(root, GpsUpdateData[20], cJSON_CreateString(tempbuf));
    snprintf(tempbuf, sizeof(tempbuf), "%u", (unsigned int)cx_rtcm_data_cnt);
    cJSON_AddItemToObject(root, "rtcm", cJSON_CreateString(tempbuf));

    cJSON_AddItemToObject(root, "gga", cJSON_CreateString(g_cx_nmea_gga));
    cJSON_AddItemToObject(root, "hdt", cJSON_CreateString(g_cx_nmea_hdt));
    cJSON_AddItemToObject(root, "rmc", cJSON_CreateString(g_cx_nmea_rmc));

    cJSON_AddItemToObject(root, "ntrip_user", cJSON_CreateString(systemset.ntrip_name));

    buf_String = cJSON_PrintUnformatted(root);
    if (buf_String == QOSA_NULL)
    {
        cJSON_Delete(root);
        return -1;
    }

    len = (qosa_int32_t)strlen(buf_String);
    if (len <= 0 || len >= (qosa_int32_t)AMC_PUB_LENGTH_MAX)
    {
        cx_protocol_error("sensor json too long: %d", (int)len);
        free(buf_String);
        cJSON_Delete(root);
        return -1;
    }

    memcpy(data_ptr, buf_String, (size_t)len);
    data_ptr[len] = '\0';

    cJSON_Delete(root);
    free(buf_String);
    return len;
}

/*
"1x":纬度；
"1y":经度；
"gn":GPS卫星数量；
"1s":设备运行速度；km/h
"1d":设备运行方向； 0~360度，0为正北，90为东，180为南，270为西
"1h":海拔；单位，米
"1a":水平精度
"bs":基站信息，“imei=xxxxx&bts=xxxxx&nearbts=xxxx|xxxx|xxxx”，其中bts字段拼接如下：mcc,mnc,lac,cellid,bdm
"ba":电量百分比；%
"gm":GSM信号强度；4G-Cat1的天线接收信号强度指示，0-31或99，0-31，值越大越好，99，未知信号，表明没有插SIM卡
"gt":设备工作状态：GNSS上报间隔，WiFi开关，GNSS开关,蓝牙开关，静默开关,静默运动阈值
GNSS上报间隔：单位秒
WiFi开关：1为WiFi打开，0为WiFi关闭
GNSS开关：1为GNSS打开，0为GNSS关闭
蓝牙开关：0为蓝牙关闭，其它值为当前蓝牙上报间隔
静默开关：0为静默自动探测功能关闭，其它值为静默报警判断时长，单位秒
静默运动阈值：默认3，单位mg，判断设备运动的敏感度。0为最敏感，10为最不敏感。此值不要随便配置
"as":空气压力传感器；大气压传感器值,单位Pa；如果没有焊接大气压值，则此参数不会上报
"gs":加速度传感器；加速度传感器数值，x,y,z；如果主板没有焊接加速度传感器，则不会上报此字段
"wf":当前wifi ap的名称；如果主板没有打开wifi或者没有成功连接到wifi，则没有此字段上报
"qt":字段为当前RTK定位的状态，5为浮点RTK，4为定点RTK，2为定点普通定位，1为普通定位;仅在RTK模式打开的时候才会上报此字段
"un":字段为Ntrip的账号名称;仅在RTK模式打开的时候才会上报此字段
"rtcm":字段为RTK定位时自服务器获取到的RTK  RTCM数据连续计数，如果一直在变化则说明正常，如果数据保持不变则说明异常;仅在RTK模式打开的时候才会上报此字段
*/

/*
char *const Update[UPDATELEN]={\
"1x", "1y", "gn", "1s", \
"1d", "1h", "1a", "bs", \
"ba", "gm", "gt"};
*/

// static int cx_nmea_get_field(const char *nmea, int field_index, char *out, size_t out_len)
// {
//     int idx = 0;
//     const char *p;
//     const char *start;
//     size_t copy_len;

//     if (out == NULL || out_len == 0)
//         return -1;
//     out[0] = '\0';

//     if (nmea == NULL || *nmea == '\0')
//         return -1;

//     p = nmea;
//     if (*p == '$')
//         p++;

//     start = p;
//     while (*p != '\0')
//     {
//         if (*p == ',' || *p == '*')
//         {
//             if (idx == field_index)
//             {
//                 copy_len = (size_t)(p - start);
//                 if (copy_len >= out_len)
//                     copy_len = out_len - 1;
//                 memcpy(out, start, copy_len);
//                 out[copy_len] = '\0';
//                 return 0;
//             }
//             idx++;
//             p++;
//             start = p;
//             continue;
//         }
//         p++;
//     }

//     if (idx == field_index)
//     {
//         copy_len = (size_t)(p - start);
//         if (copy_len >= out_len)
//             copy_len = out_len - 1;
//         memcpy(out, start, copy_len);
//         out[copy_len] = '\0';
//         return 0;
//     }
//     return -1;
// }

// static int cx_nmea_parse_latlon_deg(const char *ddmm, const char *hemi, double *out_deg)
// {
//     double v;
//     int deg;
//     double minutes;

//     if (out_deg == NULL)
//         return -1;
//     *out_deg = 0.0;

//     if (ddmm == NULL || ddmm[0] == '\0' || hemi == NULL || hemi[0] == '\0')
//         return -1;

//     v = strtod(ddmm, NULL);
//     if (v <= 0.0)
//         return -1;

//     deg = (int)(v / 100.0);
//     minutes = v - ((double)deg * 100.0);
//     *out_deg = (double)deg + minutes / 60.0;

//     if (hemi[0] == 'S' || hemi[0] == 'W')
//         *out_deg = -(*out_deg);
//     return 0;
// }

static int cx_build_bs_string(char *out, size_t out_len)
{
    qosa_nw_scell_info_t scell_info;
    int mcc = -1;
    int mnc = -1;
    int lac = -1;
    unsigned long cellid = 0;
    int bdm = 0;

    if (out == NULL || out_len == 0)
        return -1;
    out[0] = '\0';

    memset(&scell_info, 0, sizeof(scell_info));
    if (qosa_nw_get_scell_info(0, &scell_info) != QOSA_NW_ERR_OK)
    {
        snprintf(out, out_len, "imei=%s&bts=NULL", global_imei);
        return 0;
    }

    if (scell_info.act == QOSA_NW_ACT_EUTRAN ||
        scell_info.act == QOSA_NW_ACT_EUTRAN_NB_S1_MODE ||
        scell_info.act == QOSA_NW_ACT_EUTRA_CONNECTED_TO_A_5GCN)
    {
        mcc = (int)scell_info.lte.plmn.mcc;
        mnc = (int)scell_info.lte.plmn.mnc;
        lac = (int)scell_info.lte.tac;
        cellid = (unsigned long)scell_info.lte.cellid;
        if (scell_info.lte.rsrp != QOSA_NW_PI_INT16)
            bdm = (int)(scell_info.lte.rsrp / 100);
        else if (scell_info.lte.rssi != QOSA_NW_PI_INT16)
            bdm = (int)(scell_info.lte.rssi / 100);
        else
            bdm = 0;
    }
    else if (scell_info.act == QOSA_NW_ACT_UTRAN ||
             scell_info.act == QOSA_NW_ACT_UTRAN_HSDPA ||
             scell_info.act == QOSA_NW_ACT_UTRAN_HSUPA ||
             scell_info.act == QOSA_NW_ACT_UTRAN_HSPA)
    {
        mcc = (int)scell_info.wcdma.plmn.mcc;
        mnc = (int)scell_info.wcdma.plmn.mnc;
        lac = (int)scell_info.wcdma.lac;
        cellid = (unsigned long)scell_info.wcdma.cellid;
        if (scell_info.wcdma.rscp != QOSA_NW_PI_INT16)
            bdm = (int)(scell_info.wcdma.rscp / 100);
        else
            bdm = 0;
    }
    else
    {
        mcc = (int)scell_info.gsm.plmn.mcc;
        mnc = (int)scell_info.gsm.plmn.mnc;
        lac = (int)scell_info.gsm.lac;
        cellid = (unsigned long)scell_info.gsm.cellid;
        if (scell_info.gsm.signal_level != QOSA_NW_PI_INT16)
            bdm = (int)scell_info.gsm.signal_level;
        else
            bdm = 0;
    }

    if (mcc <= 0 || mnc < 0 || lac < 0)
        snprintf(out, out_len, "imei=%s&bts=NULL", global_imei);
    else
        snprintf(out, out_len, "imei=%s&bts=%d,%d,%d,%lu,%d", global_imei, mcc, mnc, lac, cellid, bdm);
    return 0;
}
void get_data_to_str(char * str,int data,int dx)
{
    int dx_data;
    if(dx <= 0)
    {
        sprintf(str,"%d", data);
    }else if(dx == 1)
    {
        dx_data = data % 10;
        dx_data = dx_data < 0 ? (-dx_data) : dx_data;
        sprintf(str,"%d.%01d", data / 10, dx_data);
    }else if(dx == 2)
    {
        dx_data = data % 100;
        dx_data = dx_data < 0 ? (-dx_data) : dx_data;
        sprintf(str,"%d.%02d", data / 100, dx_data);
    }else if(dx == 3)
    {
        dx_data = data % 1000;
        dx_data = dx_data < 0 ? (-dx_data) : dx_data;
        sprintf(str,"%d.%03d", data / 1000, dx_data);
    }else if(dx == 4)
    {
        dx_data = data % 10000;
        dx_data = dx_data < 0 ? (-dx_data) : dx_data;
        sprintf(str,"%d.%04d", data / 10000, dx_data);
    }else if(dx == 5)
    {
        dx_data = data % 100000;
        dx_data = dx_data < 0 ? (-dx_data) : dx_data;
        sprintf(str,"%d.%05d", data / 100000, dx_data);
    }else if(dx == 6)
    {
        dx_data = data % 1000000;
        dx_data = dx_data < 0 ? (-dx_data) : dx_data;
        sprintf(str,"%d.%06d", data / 1000000, dx_data);
    }else
    {
        sprintf(str,"NULL");
    }
}


int cx_mqtt_pub_sensor_data_update(char *data_ptr)
{
    qosa_int32_t len;
    char *buf_String;
    char tempbuf[256] = {0};

    nmea_msg now_gpsx;
    int gps_valid = 0;
    int qt = 0;
    // unsigned int alt_dx = 0;
    unsigned long _time;
    char x1[64],y1[64];

    if (data_ptr == QOSA_NULL)
        return -1;

    GetModuleData();

    cJSON *root = cJSON_CreateObject();
    if (root == QOSA_NULL)
        return -1;

    /* Use GNSS global cache updated by GetrtkGpsLocation() */
    memset(&now_gpsx, 0, sizeof(now_gpsx));
    memcpy(&now_gpsx, &gpsx_normal, sizeof(nmea_msg));

    /* ★ 不再"一次性消费"定位缓存。原来这里把 useorno/quality 清零, 意味着
       两次定位之间多来的每一次上报都会拿不到坐标 —— 上报频率高于定位频率时
       (Interval 1~10s、或静默上报紧接着工作态上报)绝大多数包都是 NULL。
       现在保留最近一次有效解, 只用时间戳判新鲜度: 超过 CX_GPS_FIX_VALID_S
       没有新解才降级成基站信息。 */
    gps_valid = ((now_gpsx.useorno == GNSS_OK) &&
                 (now_gpsx.latitude > 1) && (now_gpsx.longitude > 1) &&
                 cx_gps_fix_fresh()) ? 1 : 0;

    if (gps_valid)
    {
        sprintf(x1,"%d.%08d",now_gpsx.latitude_z,now_gpsx.latitude);
        cJSON_AddItemToObject(root, GpsUpdateData[2], cJSON_CreateString(x1));
        sprintf(y1,"%d.%08d",now_gpsx.longitude_z,now_gpsx.longitude);
        cJSON_AddItemToObject(root, GpsUpdateData[3], cJSON_CreateString(y1));
        sprintf(tempbuf,"%d", now_gpsx.num_sv);
        cJSON_AddItemToObject(root, GpsUpdateData[8], cJSON_CreateString(tempbuf));
        sprintf(tempbuf,"%d", now_gpsx.speed);
        cJSON_AddItemToObject(root, GpsUpdateData[9], cJSON_CreateString(tempbuf));
        sprintf(tempbuf,"%d", now_gpsx.longitudewei);
        cJSON_AddItemToObject(root, GpsUpdateData[10], cJSON_CreateString(tempbuf));

        get_data_to_str(tempbuf,now_gpsx.altitude,now_gpsx.altitude_dx);
        cJSON_AddItemToObject(root, GpsUpdateData[11], cJSON_CreateString(tempbuf));
        sprintf(tempbuf,"%d", now_gpsx.accuracy);
        cJSON_AddItemToObject(root, GpsUpdateData[12], cJSON_CreateString(tempbuf));
        if(systemset.rtk_mode != GNSS_NORMAL)
        {
            sprintf(tempbuf,"%d", now_gpsx.quality);
            cJSON_AddItemToObject(root, GpsUpdateData[18], cJSON_CreateString(tempbuf));
        }

    }
    else
    {
        sprintf(tempbuf,"NULL");
        cJSON_AddItemToObject(root, GpsUpdateData[2], cJSON_CreateString(tempbuf));
        sprintf(tempbuf,"NULL");
        cJSON_AddItemToObject(root, GpsUpdateData[3], cJSON_CreateString(tempbuf));

        /* bs: base station info */
        (void)cx_build_bs_string(tempbuf, sizeof(tempbuf));
        cJSON_AddItemToObject(root, GpsUpdateData[15], cJSON_CreateString(tempbuf));
    }

    sprintf(tempbuf,"%d", module_data.mvol);
    cJSON_AddItemToObject(root, GpsUpdateData[5], cJSON_CreateString(tempbuf));

    /* v = 负载电压(VBAT)-电池电压(ADC0换算mV)-充放电状态(0=未充电 1=充电中) */
    sprintf(tempbuf,"%d-%d-%d", module_data.rawvol, module_data.bvol, g_cx_charging_state);
    cJSON_AddItemToObject(root, "v", cJSON_CreateString(tempbuf));

    sprintf(tempbuf,"%d", module_data.csq);
    cJSON_AddItemToObject(root, GpsUpdateData[7], cJSON_CreateString(tempbuf));

    /* gt: interval,wifi_switch,gnss_switch,ble_interval,silent_switch,silent_offset */
    sprintf(tempbuf,"%d,%d,%d,%d,%d,%d", 
        systemset.Interval, 
        systemset.wifi_enable, 
        systemset.gnss_enable, 
        systemset.ble_power ? systemset.ti : 0, 
        systemset.silent_switch ? systemset.silent_timeout : 0,
        systemset.silent_offset);
    cJSON_AddItemToObject(root, GpsUpdateData[16], cJSON_CreateString(tempbuf));


    /* RTK extras: qt/un/rtcm only when RTK mode enabled */
    if (systemset.rtk_mode != GNSS_NORMAL)
    {
        qt = (int)now_gpsx.quality;
        snprintf(tempbuf, sizeof(tempbuf), "%d", qt);
        cJSON_AddItemToObject(root, "qt", cJSON_CreateString(tempbuf));
        cJSON_AddItemToObject(root, "un", cJSON_CreateString(systemset.ntrip_name));
        snprintf(tempbuf, sizeof(tempbuf), "%u", (unsigned int)cx_rtcm_data_cnt);
        cJSON_AddItemToObject(root, "rtcm", cJSON_CreateString(tempbuf));
    }


    if((bma250_chip_id == CHIP_ID_BMA250) ||
           (bma250_chip_id == CHIP_ID_BMA250E) ||
           (bma250_chip_id == CHIP_ID_BMA255)||
           (bma250_chip_id == CHIP_ID_STK8BA58)||
           (bma250_chip_id == CHIP_ID_STK8321))
    {
        sprintf(tempbuf,"%d,%d,%d", cx_gx, cx_gy, cx_gz);
        cJSON_AddItemToObject(root, GpsUpdateData[13], cJSON_CreateString(tempbuf));
    }
    else {
        mprintf("bma not open");
    }
    

    sprintf(tempbuf, "%s", "1");
    cJSON_AddItemToObject(root, "cap", cJSON_CreateString(tempbuf));

    /* uwb: 定位连接状态,禁止休眠,外供使能 */
    memset(tempbuf,0,sizeof(tempbuf));
    sprintf(tempbuf,"%d,%d,%d", uwb_get_connect_state(), systemset.sleep_dis, systemset.ext_vdd_en);
    cJSON_AddItemToObject(root, "uwb", cJSON_CreateString(tempbuf));

    /* silent: 1静默 0工作 */
    memset(tempbuf,0,sizeof(tempbuf));
    sprintf(tempbuf,"%d", cx_g_silent_flag);
    cJSON_AddItemToObject(root, "silent", cJSON_CreateString(tempbuf));

    _time = time(NULL);
    sprintf(tempbuf,"%d", _time);
    cJSON_AddItemToObject(root, GpsUpdateData[20], cJSON_CreateString(tempbuf));



    buf_String = cJSON_PrintUnformatted(root);
    if (buf_String == QOSA_NULL)
    {
        cJSON_Delete(root);
        return -1;
    }

    len = (qosa_int32_t)strlen(buf_String);
    if (len <= 0 || len >= (qosa_int32_t)AMC_PUB_LENGTH_MAX)
    {
        cx_protocol_error("sensor(update) json too long: %d", (int)len);
        free(buf_String);
        cJSON_Delete(root);
        return -1;
    }

    memcpy(data_ptr, buf_String, (size_t)len);
    data_ptr[len] = '\0';

    cJSON_Delete(root);
    free(buf_String);
    return len;
}


int cx_mqtt_pub_sensor_gga_data(char *data_ptr,char *gga,int ggalen)
{
    qosa_int32_t len;
    char *buf_String;
    char tempbuf[512]={0};

    cJSON * root =  cJSON_CreateObject();
    unsigned int _time = 0x00000001;

    // test
    //_time;// = (unsigned int )time(NULL);


    sprintf(tempbuf,"%s", systemset.SN);
    cJSON_AddItemToObject(root, "deviceid", cJSON_CreateString(tempbuf));

    sprintf(tempbuf,"%d", module_data.bvol);
    cJSON_AddItemToObject(root, "battery_vol", cJSON_CreateString(tempbuf));
    sprintf(tempbuf,"%d", module_data.mvol);
    cJSON_AddItemToObject(root, "battery_level", cJSON_CreateString(tempbuf));

    sprintf(tempbuf,"%d", module_data.csq);
    cJSON_AddItemToObject(root, "csq", cJSON_CreateString(tempbuf));
    
    cJSON_AddItemToObject(root, "gga", cJSON_CreateString(gga));

    sprintf(tempbuf,"%d", _time);
    cJSON_AddItemToObject(root, GpsUpdateData[20], cJSON_CreateString(tempbuf));
    sprintf(tempbuf,"%d", cx_rtcm_data_cnt);
    cJSON_AddItemToObject(root, "rtcm", cJSON_CreateString(tempbuf));

    cJSON_AddItemToObject(root, "ntrip_user", cJSON_CreateString(systemset.ntrip_name));

    buf_String=cJSON_Print(root);
    len = strlen(buf_String);
    strcpy(data_ptr,buf_String);

    cJSON_Delete(root);
    free(buf_String);
    return len;
}


qosa_int32_t zyf_ays_cmd(char *src,char *key,char *value)
{
    char *p=NULL;
    p=strstr(src,key);
    if(p!=NULL)
    {
        while((*p!=':') && (*p!='\0'))p++;
        p++;
        while((*p!='"') && (*p!='\0'))p++;
        p++;
        while((*p!='"') && (*p!='\0'))
        {
            *value=*p;
            p++;
            value++;
        }
        *value=0;
        return 0;
    }
    return -1;
}

void cx_msg_get_value( qosa_int32_t index2,char *msg)
{
    switch (index2)
    {
        case 0://"g",
            sprintf(msg, "Invalid");
            break;
        case 1://"s",
            sprintf(msg, "Invalid");
            break;
        case 2://"l",
            sprintf(msg, "Success");
            break;
        case 3://"r",
            sprintf(msg, "Success");
            break;
        case 4://"e",
            sprintf(msg, "Invalid");
            break;
        case 5://"p",
            sprintf(msg, "Invalid");
            break;
        case 6://"i",
            sprintf(msg, "%d", systemset.Interval);
            break;
        case 7://"a",
            sprintf(msg, "Invalid");
            break;
        case 8://"hat",
            sprintf(msg, "Success");
            break;
        case 9://"u",
            sprintf(msg, "Success");
            break;
        case 10://"f",
            sprintf(msg, "Invalid");
            break;
        case 11://"d",
            sprintf(msg, "Invalid");
            break;
        case 12://"b",
            sprintf(msg, "Invalid");
            break;
        case 13://"j",
            sprintf(msg, "Invalid");
            break;
        case 14://"aud_t",
            sprintf(msg, "Success");
            break;
        case 15://"h",
            sprintf(msg, "%d",systemset.fall_h);
            break;
        case 16://"fs",
            sprintf(msg, "%d",systemset.fall_fs);
            break;
        case 17://"ac",  
            sprintf(msg, "%d",systemset.fall_ac);
            break;
        case 18://"ti",
            sprintf(msg, "%d",systemset.ti);
            break;
        case 19://"tl",
            sprintf(msg, "Invalid");
            break;
        case 20://"av",
            sprintf(msg, "%d",systemset.aud_level);
            break;
        case 21://"wf_addr",
            sprintf(msg, "%s,%s",systemset.wifi_name,systemset.wifi_pwd);
            break;
        case 22://"wf_en", 
            sprintf(msg, "%d",systemset.wifi_enable);
            break;
        case 23://"wf_mqtt",
            sprintf(msg, "%s,%d,%s,%s",
            systemset.wf_mqtt_ip,
            systemset.wf_mqtt_port,
            systemset.wf_mqtt_user,
            systemset.wf_mqtt_pwd);
            break;
        case 24://"gnss_en",
            sprintf(msg, "%d",systemset.gnss_enable);
            break;
        case 25://"g_wf",
            sprintf(msg, "%d,%s,%s,%s,%d,%s,%s", 
            user_mqtt_connect_flag,
            systemset.wifi_name,
            systemset.wifi_pwd,
            systemset.wf_mqtt_ip,
            systemset.wf_mqtt_port,
            systemset.wf_mqtt_user,
            systemset.wf_mqtt_pwd);
            break;
        case 26://"a_speed",
            sprintf(msg, "%d",systemset.audio_speed);
            break;
        case 27://"a_effect",
            sprintf(msg, "Invalid");
            break;
        case 28://"car",
            sprintf(msg, "%d",systemset.car_led);
            break;
        case 29://"ble",
            sprintf(msg, "%d",systemset.ble_power);
            break;
        case 30://"hat",
            sprintf(msg, "Invalid");
            break;
        case 31://"uart1_cmd",
        case 32://"uart1_cmd",
        case 33://"uart1_cmd",
        case 34://"uart1_cmd",
        case 35://"uart1_cmd",
            sprintf(msg, "Success");
            break;
        case 36://"uart pass send delay after power on",
            sprintf(msg, "%d",systemset.uart_send_delay);
            break;
        case 37://"silent",
            sprintf(msg, "%d,%d",
            systemset.silent_timeout,
            systemset.silent_offset);
            break;
        case 38://"rtk_mode",
            sprintf(msg, "%d",
            systemset.rtk_mode);
            break;
        case 39://"ntrip",
            sprintf(msg, "%s,%d,%s,%s,%s",
            systemset.ntrip_ip,
            systemset.ntrip_port,
            systemset.ntrip_name,
            systemset.ntrip_pwd,
            systemset.ntrip_mount);
            break;
        case 40://"silent",
            sprintf(msg, "%d",
            systemset.silent_switch);
            break;
        case 41://ext vdd enable,
            sprintf(msg, "%d",
            systemset.ext_vdd_en);
            break;
        case 42://ext vdd enable,
            sprintf(msg, "update is ok");
            break;
        case 43://ext vdd enable,
            sprintf(msg, "%s,%s",
            systemset.qx_name,systemset.qx_pwd);
            break;
        case 44://ext,
            sprintf(msg, "%s",
            systemset.mqtt_rtcm);
            break;
        case 45://gnss,
            sprintf(msg, "%d",systemset.chip_id);
            break;
        case 46://gnss,
            sprintf(msg, "%d",systemset.upload_cnt);
            break;
        case 47://gnss,
            sprintf(msg, "%d",systemset.gnss_br);
            break;
        case 48://gnss,
            sprintf(msg, "1");
            break;
        case 49://gnss,
            sprintf(msg, "%d",systemset.ble_play);
            break;
        case 50://gnss,
            sprintf(msg, "%d",systemset.esp32_flag);
            break;
        case 51://ps_level,
            sprintf(msg, "%d",systemset.ps_level);
            break;
        case 52://hat_audio_play,
            sprintf(msg, "%d",systemset.hat_audio_play);
            break;
        case 53://ir_level,
            sprintf(msg, "%d",systemset.ir_level);
            break;
        case 54://als_level,
            sprintf(msg, "%d",systemset.als_level);
            break;
        case 55://als_level,
            sprintf(msg, "Success");
            break;
        case 56://als_level,
            sprintf(msg, "%s,%d",systemset.http_host_ip,systemset.http_host_port);
            break;
        case 57://als_level,
            sprintf(msg, "%d",systemset.record_t);
            break;
        case 58://als_level,
            sprintf(msg, "Success");
            break;
        case 59://uwb ota,
            sprintf(msg, "Success");
            break;
        case 60://reconnect
            sprintf(msg, "Success");
            break;
        case 61://uwb en
            sprintf(msg, "%d",systemset.uwb_en);
            break;
        case 62:////sleep_dis
            sprintf(msg, "%d",systemset.sleep_dis);
            break;
        case 63://"mic_gain"
            sprintf(msg, "%d",systemset.aud_mic_gain);
            break;
        case 64://"device_type"
            sprintf(msg, "%d",systemset.device_type);
            break;
        case 65://"audabort"
            sprintf(msg, "Success");
            break;
        case 66://"silent_bat_i"
            sprintf(msg, "%d",systemset.silent_send_bat_interval);
            break;
        case 67://"charger_bat_i"
            sprintf(msg, "%d",systemset.charger_bat_i);
            break;
        case 68://"send_77_sw"
            sprintf(msg, "%d",systemset.send_bat_fix7_7_onoff);
            break;
        }
}
// topic set-result
qosa_int32_t cx_msg_Iot_Redata(char *data_ptr,qosa_int32_t index1, qosa_int32_t index2) {
    qosa_int32_t len;
    char *buf_String;
    char tempbuf[100]={0};
    cJSON * root =  cJSON_CreateObject();
    if(index1 == MSG_TYPE) {
        cJSON_AddItemToObject(root, "type", cJSON_CreateString(GpsSettingData[index2]));
        cx_msg_get_value(index2,tempbuf);
        cJSON_AddItemToObject(root, "value", cJSON_CreateString(tempbuf));
        cJSON_AddItemToObject(root, "isok", cJSON_CreateString("1"));
    }else if(index1 == MSG_FOTA) {
        cJSON_AddItemToObject(root, "type", cJSON_CreateString("FOTA"));
        cJSON_AddItemToObject(root, "value", cJSON_CreateString(fota_error_info[index2]));
        cJSON_AddItemToObject(root, "isok", cJSON_CreateString("1"));
    }else if(index1 == MSG_UWBFOTA) {
        cJSON_AddItemToObject(root, "type", cJSON_CreateString("UWB"));
        cJSON_AddItemToObject(root, "value", cJSON_CreateString(fota_error_info[index2]));
        cJSON_AddItemToObject(root, "isok", cJSON_CreateString("1"));
    }else {
        cJSON_AddItemToObject(root, "type", cJSON_CreateString("Unknown"));
        cJSON_AddItemToObject(root, "value", cJSON_CreateString("Unknown"));
        cJSON_AddItemToObject(root, "isok", cJSON_CreateString("0"));
    }
    buf_String=cJSON_Print(root);
    len = strlen(buf_String);
    strcpy(data_ptr,buf_String);
    cx_protocol_info("%s",data_ptr);
    cJSON_Delete(root);
    free(buf_String);
    return len;
}


char cx_value[2][512]={0};

// /001/IMEI/setting
int cx_mqtt_sub_cmd_decode(const char *load, unsigned short len)
{
    qosa_int32_t ret;
    qosa_uint8_t flag = 0;
    qosa_int32_t i,index1,index2;
    char *value[2];
    char *Payload = (char *)load;

    value[0] = cx_value[0];
    value[1] = cx_value[1];
    
    memset(value[0], 0,sizeof(cx_value[0]));
    zyf_ays_cmd(Payload,"type",cx_value[0]);

    memset(value[1], 0,sizeof(cx_value[1]));
    zyf_ays_cmd(Payload,"value",cx_value[1]);

    index1 = MSG_UNKONW;
    index2 = -1;
    ret=strcmp(value[0], GpsSettingData[2]);
    if(ret==0)
    {   // get gps data
        if(strcmp(value[1], "5a5b") == 0)
        {// update gps date
            SendMsg2MqttForIotData();
        }
        index2 = 2;
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[6]);
    if(ret==0) {   // i:Upload interval
        // u32 iRet;
        index2 = 6;
        sscanf(value[1], "%d", &i);
        i = i > 7200 ? 7200 : (i < 1 ? 1 : i);
        if(systemset.Interval != i) {
            flag = 1;
            systemset.Interval = i;
            /* 走统一入口: 充电时若 charger_bat_i 更短, 实际周期取更短的那个,
               避免"插着 USB 调测时下发间隔不生效"再次出现 */
            cx_main_timer_restart();
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[14]);
    if(ret==0) {   // i:get audio
        index2 = 14;
        memset(audio_tts_user_define_string, 0, 512);
        strcpy(audio_tts_user_define_string, value[1]);
        SendMsg2AudioForTTSKey(AUDIO_TTS_USER_DEFINE,0);
        memset(value[1], 0,sizeof(cx_value[1]));
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[10]);
    if(ret==0) {   // i:get audio
        index2 = 10;
        sscanf(value[1], "%d", &i);
        //zyf_protocol_info("get audio,audio number is =%d",i);
        if(i > 10) {
            i = 10;
        }
        // SendMsg2AudioForRecordAudio();
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[7]);
    if(ret==0)
    {   // A:Audio MODE
        index2 = 7;
        if(strcmp(value[1], "0") == 0)
        {// single
            if(systemset.start_audio != 0)
            {
                flag = 1;
                systemset.start_audio = 0;
            }
        }else if(strcmp(value[1], "1") == 0)
        {// auto
            if(systemset.start_audio != 1)
            {
                flag = 1;
                systemset.start_audio = 1;
            }
        }else
        {//
            sprintf(value[1],"NULL");
        }  
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[8]);
    if(ret==0)
    {   // call mode
        index2 = 8;
        sscanf(value[1], "%d", &i);
        if((i < 0) || (i > 2))
            i = 0;
        if(systemset.hat_mode != i)
        {
            flag = 1;
            systemset.hat_mode = i;
        }

            
        goto goto_tab;
    }
    ret=strcmp(value[0], GpsSettingData[9]);
    if(ret==0)
    {   // get register data
        index2 = 9;
        if(strcmp(value[1], "5a5b") == 0)
        {// send register data
            SendMsg2MqttForRegisterData();
        }
        goto goto_tab;
    }

    
    ret=strcmp(value[0], GpsSettingData[1]);
    if(ret==0)
    {   // set module to sleep or workwell
        index2 = 1;
        if(strcmp(value[1], "5a5b") == 0)
        {// power reset
            // ql_power_reset();
            qosa_power_reset(QOSA_RESET_NORMAL);
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[5]);
    if(ret==0)
    {   // set module to sleep or workwell
        index2 = 1;
        if(strcmp(value[1], "5a5b") == 0)
        {// power off
            qosa_power_down(QOSA_POWD_NORMAL);  ////power off system
        }
        goto goto_tab;
    }

    // fall  alarm
    ret=strcmp(value[0], GpsSettingData[15]);
    if(ret==0)
    {   // set fall high
        index2 = 15;
        sscanf(value[1], "%d", &i);
        //zyf_protocol_info("fall high=%d",i);
        if(systemset.fall_h != i)
        {
            flag = 1;
            systemset.fall_h = i;
            // bma250_change_fall_high(systemset.fall_h);
        }
        goto goto_tab;
    }
    ret=strcmp(value[0], GpsSettingData[16]);
    if(ret==0)
    {   // set fall speed
        index2 = 16;
        sscanf(value[1], "%d", &i);
        //zyf_protocol_info("fall speed=%d",i);
        if(systemset.fall_fs != i)
        {
            flag = 1;
            systemset.fall_fs = i;
            // bma250_change_fall_speed(systemset.fall_fs);
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[17]);
    if(ret==0)
    {   // set fall acceleration
        index2 = 17;
        sscanf(value[1], "%d", &i);
        //zyf_protocol_info("fall crash=%d",i);
        if(systemset.fall_ac != i)
        {
            flag = 1;
            systemset.fall_ac = i;
            // bma250_change_high_th(systemset.fall_ac);
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[18]);
    if(ret==0) // ti, beacon interval 
    {   // set fall acceleration
        index2 = 18;
        sscanf(value[1], "%d", &i);
        i = i > 7200 ? 7200 : (i < 1 ? 1 : i);
        if(systemset.ti != i)
        {
            flag = 1;
            systemset.ti = i;
            btdata_timer_stop();
            btdata_timer_start(get_timer_value(systemset.ti));
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[19]);
    if(ret==0) // tl, beacon interval 
    {   // set fall acceleration
        index2 = 19;
        sscanf(value[1], "%d", &i);
        if(systemset.tl != i)
        {
            flag = 1;
            systemset.tl = i;
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[3]);
    if(ret==0) {   // Restore factory
        index2 = 3;
        if(strcmp(value[1], "5a5b") == 0) {
            // Restore factory 
            flag = 1;
            cx_load_defualt_cfg(1);
            cx_save_flash_params(&systemset);
            qosa_power_reset(QOSA_RESET_NORMAL);
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[20]); // audio volume
    if(ret==0) {   // p:remote power-off 
        index2 = 20;
        sscanf(value[1], "%d", &i);
        i = i > 11 ? 7 : (i < 1 ? 7 : i);

        if(systemset.aud_level != i) {
            systemset.aud_level = i;
            /* 实际下发在 cx_tts_do_play(): open 后 qosa_tts_param_cfg_set(CONFIG_VOLUME),
               下一次 TTS 播报即按新音量播放 */
            flag = 1;
        }
        
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[63]); // mic gain: ES8311 reg0x16 PGA 档 0~7
    if(ret==0) {
        index2 = 63;
        if(sscanf(value[1], "%d", &i) == 1) {  // 解析失败视为查询, 只回显不修改
            i = i < 0 ? 0 : (i > 7 ? 7 : i);
            if(systemset.aud_mic_gain != (qosa_uint16_t)i) {
                systemset.aud_mic_gain = i;
                flag = 1;
            }
            cx_nand_aud_set_mic_gain();   // 立即写 codec 生效 (录音开流时还会重写一次)
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[64]); // device type: 0=pro(SOS长按3~15s告警生效) 1=basic(告警失效)
    if(ret==0) {
        index2 = 64;
        if(sscanf(value[1], "%d", &i) == 1) {  // 解析失败视为查询, 只回显不修改
            i = i ? 1 : 0;
            if(systemset.device_type != (qosa_uint16_t)i) {
                systemset.device_type = i;
                flag = 1;
            }
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[65]); // audabort: 中止录音上传并清空NAND全部录音 (原串口$$audabort功能)
    if(ret==0) {
        index2 = 65;
        if(strcmp(value[1], "5a5b") == 0) {
            cx_nand_aud_abort_upload();     // 置中止标志, 进行中的上传在下次publish前退出
            SendMsg2MqttForAudAbort();      // 投递清空消息, 由上传任务擦除整个录音环形区
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[66]); // silent_bat_i: 静默模式下电量/定位上报间隔(秒)
    if(ret==0) {
        index2 = 66;
        if(sscanf(value[1], "%d", &i) == 1) {  // 解析失败视为查询, 只回显不修改
            if(systemset.silent_send_bat_interval != (qosa_uint32_t)i) {
                systemset.silent_send_bat_interval = i;
                flag = 1;
            }
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[67]); // charger_bat_i: USB充电接入时电量上报间隔(秒)
    if(ret==0) {
        index2 = 67;
        if(sscanf(value[1], "%d", &i) == 1) {  // 解析失败视为查询, 只回显不修改
            if(systemset.charger_bat_i != (qosa_uint32_t)i) {
                systemset.charger_bat_i = i;
                flag = 1;
            }
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[68]); // send_77_sw: 静默模式固定上报开关(每天7点/19点)
    if(ret==0) {
        index2 = 68;
        if(sscanf(value[1], "%d", &i) == 1) {  // 解析失败视为查询, 只回显不修改
            if(systemset.send_bat_fix7_7_onoff != (qosa_uint32_t)i) {
                systemset.send_bat_fix7_7_onoff = i;
                flag = 1;
            }
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[69]); // uwb_i: 向 UWB 模块上报电量的间隔(秒)
    if(ret==0) {
        index2 = 69;
        if(sscanf(value[1], "%d", &i) == 1) {
            if(i < 30) i = 30;
            if(i > 86400) i = 86400;
            if(systemset.uwb_i != (qosa_uint32_t)i) {
                systemset.uwb_i = i;
                flag = 1;
            }
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[21]); // wifi addr  set
    if(ret==0) {   // p:remote power-off
        index2 = 21;
        systemset.wifi_name[0] = '\0';
        systemset.wifi_pwd[0] = '\0';
        sscanf(value[1], "%[^,],", systemset.wifi_name);
        sscanf(value[1], "%*[^,],%[^,]", systemset.wifi_pwd);
        systemset.wifi_name[31] = '\0';
        systemset.wifi_pwd[31] = '\0';
        // esp8266_rst = 1;
        flag = 1;
        goto goto_tab;
    }
    
    ret=strcmp(value[0], GpsSettingData[22]); // wifi enable set
    if(ret==0) {   // p:remote power-off 
        index2 = 22;
        sscanf(value[1], "%d", &i);
        mprintf("wifi en:%d\r\n", systemset.wifi_enable);
        if(systemset.wifi_enable != i) {
            systemset.wifi_enable = i;
            // if(systemset.wifi_enable == 0) {
            //     wifi_mqtt_connect_tag = WIFI_RESET_STA;
            //     cx_wifi_enable_set(0);
            // }
            flag = 1;
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[23]); // wifi addr  set
    if(ret==0) {   // p:remote power-off
        int port;
        index2 = 23;
        sscanf(value[1], "%[^,],", systemset.wf_mqtt_ip);
        sscanf(value[1], "%*[^,],%d,", &port);
        sscanf(value[1], "%*[^,],%*[^,],%[^,],", systemset.wf_mqtt_user);
        sscanf(value[1], "%*[^,],%*[^,],%*[^,],%[^,]", systemset.wf_mqtt_pwd);
        systemset.wf_mqtt_port = port;
        // esp8266_rst = 1;
        flag = 1;
        systemset.mqtt_static_addr = 1;
        if(user_mqtt_clint_sta == USER_MQTT_CLINT_OK) {
            //cx_mqtt_deint();  //will delay long time,so fixed
            SendMsg2MainForMqttStart();
        }
        goto goto_tab;
    }
    
    ret=strcmp(value[0], GpsSettingData[24]); // gnss enable  set
    if(ret==0) {   // p:remote power-off
        index2 = 24;
        sscanf(value[1], "%d", &i);
        i = i ? 1: 0;
        if(systemset.gnss_enable != i) {
            systemset.gnss_enable = i;
            flag = 1;
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[25]); // get wifi information
    if(ret==0) {   // p:remote power-off
        index2 = 25;
        sprintf(value[1], "%d,%s,%s,%s,%d,%s,%s", 
            0,
            systemset.wifi_name,
            systemset.wifi_pwd,
            systemset.wf_mqtt_ip,
            systemset.wf_mqtt_port,
            systemset.wf_mqtt_user,
            systemset.wf_mqtt_pwd);
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[26]); // audio speed
    if(ret==0) {// p:remote power-off
        index2 = 26;
        sscanf(value[1], "%d", &i);
        /* 语速直传引擎原始值: 0=正常, 正值加快(最大+32767), 负值减慢 */
        i = i > 32767 ? 32767: (i < -32768 ? -32768 : i);
        if(systemset.audio_speed != i) {
            systemset.audio_speed = i;
            /* 实际下发在 cx_tts_do_play(): open 后 qosa_tts_param_cfg_set(CONFIG_SPEED),
               下一次 TTS 播报即按新语速播放 */
            flag = 1;
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[28]); // car led 
    if(ret==0) { // p:remote power-off
        index2 = 28;
        sscanf(value[1], "%d", &i);
        i = i > 1 ? 1: (i < 0 ? 0: i);
        if(systemset.car_led != i) {
            systemset.car_led = i;
            flag = 1;
        }
        goto goto_tab;
    }
    ret=strcmp(value[0], GpsSettingData[29]); // ble power
    if(ret==0) {// p:remote power-off
        index2 = 29;
        sscanf(value[1], "%d", &i);
        i = i > 1 ? 1: (i < 0 ? 0: i);
        if(systemset.ble_power != i) {
            systemset.ble_power = i;
            flag = 1;
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[31]); // uart1
    if(ret==0) {// uart1 cmd
        char str[128];
        
        index2 = 31;
        
        sprintf(str,"{\"type\":\"uart1_cmd\",\"value\":\"%s\"}\r\n",value[1]);
        // ext_cmd_uart(str,strlen(str));
        goto goto_tab;
    }
    ret=strcmp(value[0], GpsSettingData[32]); // uart2
    if(ret==0)
    {// uart1 cmd
        char str[128];
        
        index2 = 32;
        
        sprintf(str,"{\"type\":\"uart2_cmd\",\"value\":\"%s\"}\r\n",value[1]);
        // ext_cmd_uart(str,strlen(str));
        goto goto_tab;
    }
    ret=strcmp(value[0], GpsSettingData[33]); // uart3
    if(ret==0)
    {// uart1 cmd
        char str[128];
        index2 = 33;
        sprintf(str,"{\"type\":\"uart3_cmd\",\"value\":\"%s\"}\r\n",value[1]);
        // ext_cmd_uart(str,strlen(str));
        goto goto_tab;
    }
    ret=strcmp(value[0], GpsSettingData[34]); // uart4
    if(ret==0)
    {// uart1 cmd
        char str[128];
        index2 = 34;
        sprintf(str,"{\"type\":\"uart4_cmd\",\"value\":\"%s\"}\r\n",value[1]);
        // ext_cmd_uart(str,strlen(str));
        goto goto_tab;
    }
    ret=strcmp(value[0], GpsSettingData[35]); // uart5
    if(ret==0)
    {// uart1 cmd
        char str[128];
        index2 = 35;
        sprintf(str,"{\"type\":\"uart5_cmd\",\"value\":\"%s\"}\r\n",value[1]);
        // ext_cmd_uart(str,strlen(str));
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[36]); // uart5
    if(ret==0)
    {// uart1 cmd
        index2 = 36;
        sscanf(value[1], "%d", &i);
        i = i > 600 ? 600: (i < 30 ? 30: i);
        if(systemset.uart_send_delay != i)
        {
            systemset.uart_send_delay = i;
            flag = 1;
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[55]); // uart
    if(ret==0)
    {// uart1 cmd
        char str[128];
        index2 = 55;
        sprintf(str,"\r\n",value[1]);
        // ext_cmd_uart(str,strlen(str));
        goto goto_tab;
    }
    
    ret=strcmp(value[0], GpsSettingData[37]); // silent
    if(ret==0)
    {// uart1 cmd
        int timeout;
        int offset;
        index2 = 37;
        sscanf(value[1], "%d,", &timeout);
        sscanf(value[1], "%*[^,],%d", &offset);
        i = timeout < 60 ? 60: (timeout > 1800 ? 1800 : timeout);
        if(systemset.silent_timeout != i)
        {
            systemset.silent_timeout = i;
            flag = 1;
        }
        i = offset < 1 ? 1: (offset > 30 ? 30 : offset);
        if(systemset.silent_offset != i)
        {
            systemset.silent_offset = i;
            flag = 1;
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[38]); // rtk mode
    if(ret==0) {// uart1 cmd
        index2 = 38;
        sscanf(value[1], "%d", &i);
        if((i != GNSS_NORMAL) && (i != GNSS_NTRIP_RTCM)) {
            i = 0;
        }
        if(systemset.rtk_mode != i) {
            systemset.rtk_mode = i;
            cx_uart_set_br_init();
            flag = 1;
            SendMsg2MqttForRtkModeData();
        }
        goto goto_tab;
    }

	ret=strcmp(value[0], GpsSettingData[39]); // ntrip power
    if(ret==0)
    {// p:remote power-off
        int port;
        index2 = 39;
        memset(systemset.ntrip_ip,0,sizeof(systemset.ntrip_ip));
        sscanf(value[1], "%[^,],", systemset.ntrip_ip);
        sscanf(value[1], "%*[^,],%d,", &port);
        sscanf(value[1], "%*[^,],%*[^,],%[^,],", systemset.ntrip_name);
        sscanf(value[1], "%*[^,],%*[^,],%*[^,],%[^,]", systemset.ntrip_pwd);
        sscanf(value[1], "%*[^,],%*[^,],%*[^,],%*[^,],%[^,]", systemset.ntrip_mount);
        systemset.ntrip_port = port;
        flag = 1;
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[40]); // ntrip power
    if(ret==0) {// p:remote power-off
        // int port;
        index2 = 40;
        sscanf(value[1], "%d", &i);
        i = i > 0 ? i: 0;
        if(systemset.silent_switch != i) {
            systemset.silent_switch = i;
            flag = 1;
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[42]); // 收到这个命令后，设备会去下载升级包进行升级
    if(ret==0) {
        index2 = 42;
        systemset.updateinfo=1;
        sscanf(value[1], "%[^,],", fotainfo.FTP_SVR_ADDR);
        sscanf(value[1], "%*[^,],%[^,],", fotainfo.FTP_USER_NAME);
        sscanf(value[1], "%*[^,],%*[^,],%[^,],", fotainfo.FTP_PASSWORD);
        sscanf(value[1], "%*[^,],%*[^,],%*[^,],%[^,],", fotainfo.FTP_SVR_PATH);
        sscanf(value[1], "%*[^,],%*[^,],%*[^,],%*[^,],%[^,],", fotainfo.FTP_FILENAME);
        //sprintf(systemset.fotaaddr,"ftp://%s%s%s:%s@%s:%s",fotainfo.FTP_SVR_ADDR, fotainfo.FTP_SVR_PATH, fotainfo.FTP_FILENAME, FTP_SVR_PORT, fotainfo.FTP_USER_NAME, fotainfo.FTP_PASSWORD);
        cx_save_flash_params(&systemset);
        // zyf_protocol_info("fotainfo.FTP_FILENAME=%s",fotainfo.FTP_FILENAME);
        cx_protocol_info("fotainfo.FTP_FILENAME=%s",fotainfo.FTP_FILENAME);
        SendMsg2MqttForReIotData(MSG_FOTA, FOTA_START);
        // SendMsg2MqttForOTAData();
        SendMsgFtp2Fota();
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[59]);
    if(ret==0) {
        index2 = 59;
        sscanf(value[1], "%[^,],",fotainfo.FTP_SVR_ADDR);
        sscanf(value[1], "%*[^,],%[^,],",fotainfo.FTP_USER_NAME);
        sscanf(value[1], "%*[^,],%*[^,],%[^,],",fotainfo.FTP_PASSWORD);
        sscanf(value[1], "%*[^,],%*[^,],%*[^,],%[^,],",fotainfo.FTP_SVR_PATH);
        sscanf(value[1], "%*[^,],%*[^,],%*[^,],%*[^,],%[^,],",fotainfo.FTP_FILENAME);

        cx_protocol_info("uwbotafotainfo.FTP_FILENAME=%s",fotainfo.FTP_FILENAME);
        SendMsg2MqttForUWBOTAData();
        goto goto_tab;
    }
    
    ret=strcmp(value[0], GpsSettingData[43]); // wifi addr  set
    if(ret==0) {   // p:remote power-off
        index2 = 43;
        systemset.qx_name[0] = '\0';
        systemset.qx_pwd[0] = '\0';
        sscanf(value[1], "%[^,],", systemset.qx_name);
        sscanf(value[1], "%*[^,],%[^,]", systemset.qx_pwd);
        systemset.qx_name[31] = '\0';
        systemset.qx_pwd[31] = '\0';
        flag = 1;
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[44]); // wifi addr  set
    if(ret==0) {   // p:remote power-off
        index2 = 44;
        systemset.mqtt_rtcm[0] = '\0';
        sscanf(value[1], "%[^,]", systemset.mqtt_rtcm);
        systemset.mqtt_rtcm[63] = '\0';
        flag = 1;

        // SendMsg2MqttForRtkModeData();
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[45]); 
    if(ret==0) {   // p:remote power-off
        index2 = 45;
        sscanf(value[1], "%d", &i);
        // if(i > BAT1500MAH)
        //     i = BAT1500MAH;
        if(systemset.chip_id != i)
        {
            systemset.chip_id = i;
            flag = 1;
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[46]); 
    if(ret==0) {   // p:remote power-off
        index2 = 46;
        sscanf(value[1], "%d", &i);
        i = i > 100 ? 100: (i < 0 ? 0: i);
        if(systemset.upload_cnt != i) {
            systemset.upload_cnt = i;
            flag = 1;
        }
        goto goto_tab;
    }
    
    ret=strcmp(value[0], GpsSettingData[47]); 
    if(ret==0) {   // p:remote power-off
        index2 = 47;
        sscanf(value[1], "%d", &i);
        i = i > 1 ? 1: (i < 0 ? 0: i);
        if(systemset.gnss_br != i) {
            systemset.gnss_br = i;
            // cx_uart_set_br_init();
            flag = 1;
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[48]); 
    if(ret==0) {   // p:remote power-off
        // SendMsg2MainAtCmdSleep();
        index2 = 48;
        goto goto_tab;
    }
    
    ret=strcmp(value[0], GpsSettingData[49]); 
    if(ret==0)
    {   // p:remote power-off
        index2 = 49;
        sscanf(value[1], "%d", &i);
        i = i > 1 ? 1: (i < 0 ? 0: i);
        if(systemset.ble_play != i)
        {
            systemset.ble_play = i;
            flag = 1;
        }
        goto goto_tab;
    }
    
    ret=strcmp(value[0], GpsSettingData[50]); 
    if(ret==0)
    {   // p:remote power-off
        index2 = 50;
        sscanf(value[1], "%d", &i);
        i = i > 1 ? 1: (i < 0 ? 0: i);
        if(systemset.esp32_flag != i)
        {
            systemset.esp32_flag = i;
            flag = 1;
        }
        goto goto_tab;
    }
    ret=strcmp(value[0], GpsSettingData[51]); 
    if(ret==0)
    {   // ps level  alarm
        index2 = 50;
        sscanf(value[1], "%d", &i);
        i = i > 0x3ff ? 0x3ff: (i < 0 ? 0: i);
        if(systemset.ps_level != i)
        {
            systemset.ps_level = i;
            flag = 1;
        }
        goto goto_tab;
    }
    ret=strcmp(value[0], GpsSettingData[52]); 
    if(ret==0)
    {   // hat audio play switch
        index2 = 52;
        sscanf(value[1], "%d", &i);
        i = i > 1 ? 1: (i < 0 ? 0: i);
        if(systemset.hat_audio_play != i)
        {
            systemset.hat_audio_play = i;
            flag = 1;
        }
        goto goto_tab;
    }
    ret=strcmp(value[0], GpsSettingData[53]); 
    if(ret==0)
    {   // ir
        index2 = 53;
        sscanf(value[1], "%d", &i);
        i = i > 0x3ff ? 0x3ff: (i < 0 ? 0: i);
        if(systemset.ir_level != i)
        {
            systemset.ir_level = i;
            flag = 1;
        }
        goto goto_tab;
    }
    ret=strcmp(value[0], GpsSettingData[54]); 
    if(ret==0)
    {   // hat audio play switch
        index2 = 54;
        sscanf(value[1], "%d", &i);
        i = i > 0x3ff ? 0x3ff: (i < 0 ? 0: i);
        if(systemset.als_level != i)
        {
            systemset.als_level = i;
            flag = 1;
        }
        goto goto_tab;
    }
    ret=strcmp(value[0], GpsSettingData[56]); // host port  set
    if(ret==0)
    {   // p:remote power-off
        
        index2 = 56;
        systemset.http_host_ip[0] = '\0';
        systemset.http_host_port = 0;
        sscanf(value[1], "%[^,],", systemset.http_host_ip);
        sscanf(value[1], "%*[^,],%d", &systemset.http_host_port);
        flag = 1;
        goto goto_tab;
    }
    ret=strcmp(value[0], GpsSettingData[57]); // host port  set
    if(ret==0)
    {   // p:remote power-off
        
        index2 = 57;
        sscanf(value[1], "%d", &i);
        if(i < 60)
        {
            systemset.record_t = 60;
        }else if(i > (40*60))
        {
            systemset.record_t = 40*60;
        }else
        {
            systemset.record_t = i;
        }
        flag = 1;
        goto goto_tab;
    }
    ret=strcmp(value[0], GpsSettingData[58]);
    if(ret==0) {   // Restore factory
        index2 = 58;
        if(strcmp(value[1], "5a5b") == 0) {
            // Restore factory 
            flag = 1;
            if(systemset.aud_record_switch == 1) {
                 /*
                如果当前正在录音，则停止录音，并且停止录音后文件不上传  
                */
                // record_audio_delete_flag = 1;
                systemset.aud_record_switch = 0;
            }
            /*
                如果当前正在上传，则停止上传
            */
            // cx_aud_upload_stop_flag = 0;
            /*
            如果当前nand flash里面有数据，则删除  
            */
            SendMsg2MqttForDeletAudData();
        }
        goto goto_tab;
    } 
    ret=strcmp(value[0], GpsSettingData[60]); // wifi addr  set
    if(ret==0)
    {   // p:remote power-off
        // int port;
        index2 = 60;
        mprintf("GpsSettingData[60]:%s\r\n", GpsSettingData[60]);
        mprintf("user_mqtt_clint_sta:%d\r\n", user_mqtt_clint_sta);
        if(user_mqtt_clint_sta == USER_MQTT_CLINT_OK)
        {
            mprintf("cx_mqtt_deint\r\n");
            // cx_mqtt_ql_deint();  //will delay long time,so fixed
            cx_mqtt_deint();
            SendMsg2MainForMqttStart();
        }
        goto goto_tab;
    }
    ret=strcmp(value[0], GpsSettingData[61]); // wifi addr  set
    if(ret==0)
    {   // p:remote power-off
        // int port;
        index2 = 61;
        sscanf(value[1], "%d", &i);
        if(systemset.uwb_en != i) {
            systemset.uwb_en = i;
            /* 请求 UWB 任务按开关重新上下电并初始化模块(非阻塞) */
            cx_uwb_request_reinit();
            flag = 1;
        }
        goto goto_tab;
    }

    ret=strcmp(value[0], GpsSettingData[62]); // wifi addr  set
    if(ret==0) {   // p:remote power-off
        // int port;
        index2 = 62;
        sscanf(value[1], "%d", &i);
        if(systemset.sleep_dis != i) {
            systemset.sleep_dis = i;
            flag = 1;
        }
        // cx_atcmd_func();
        goto goto_tab;
    }

goto_tab:
    if(index2 != -1)
        index1 = MSG_TYPE;

    if(flag) {
        cx_save_flash_params(&systemset);
        bma250e_update_no_motion(systemset.silent_timeout, systemset.silent_offset);
    }
    // 生成响应消息
    char response_buf[256];
    qosa_int32_t response_len = cx_msg_Iot_Redata(response_buf, index1, index2);
    
    // 然后通过 MQTT 或其他通道发送 response_buf
    // 例如：SendMsg2MqttForReIotData(index1, index2);
    if(response_len > 0) { 
        SendMsg2MqttForReIotData(index1, index2);
    }
    return 0;
}

void cx_send_fota_error(s32 error)
{
    SendMsg2MqttForReIotData(MSG_FOTA,error);
}

void cx_send_uwb_fota_error(s32 error)
{
    SendMsg2MqttForReIotData(MSG_UWBFOTA,error);
}


// FOTAINFO fotainfo;

s32 cx_mqtt_sub_upgrade_decode(char *Payload,u16 len)
{
    s32 ret;
    char value[2][20]={0};
    char keyvalue[100]={0};
    memset(value[0], 0,sizeof(value[0]));
    zyf_ays_cmd(Payload,"type",value[0]);

    memset(keyvalue, 0,sizeof(keyvalue));
    zyf_ays_cmd(Payload,"value",keyvalue);
    cx_protocol_info("value=%s",keyvalue);

    ret=strcmp(value[0], "update");
    if(ret==0)
    {
        systemset.updateinfo=1;
        sscanf(keyvalue, "%[^,],",fotainfo.FTP_SVR_ADDR);
        sscanf(keyvalue, "%*[^,],%[^,],",fotainfo.FTP_USER_NAME);
        sscanf(keyvalue, "%*[^,],%*[^,],%[^,],",fotainfo.FTP_PASSWORD);
        sscanf(keyvalue, "%*[^,],%*[^,],%*[^,],%[^,],",fotainfo.FTP_SVR_PATH);
        sscanf(keyvalue, "%*[^,],%*[^,],%*[^,],%*[^,],%[^,],",fotainfo.FTP_FILENAME);
        //sprintf(systemset.fotaaddr,"ftp://%s%s%s:%s@%s:%s",fotainfo.FTP_SVR_ADDR, fotainfo.FTP_SVR_PATH, fotainfo.FTP_FILENAME, FTP_SVR_PORT, fotainfo.FTP_USER_NAME, fotainfo.FTP_PASSWORD);
        cx_save_flash_params(&systemset);
        cx_protocol_info("fotainfo.FTP_FILENAME=%s",fotainfo.FTP_FILENAME);
        SendMsg2MqttForReIotData(MSG_FOTA, FOTA_START);
        SendMsg2MqttForOTAData();
        return 0;
    }
    return -1;
}

extern char mqtt_bt_msg_pub[];
extern int mqtt_bt_msg_len;
extern int bt_msg_number;

// int cx_mqtt_pub_bt_data(char *Payload,u16 len)
// {
//     if(len == 0)
//     { // wifi
//         memset(mqtt_bt_msg_pub, 0, BT_DATA_BUF_SIZE);
//         mqtt_bt_msg_len = 0;
//         cx_make_bt_data(mqtt_bt_msg_pub,7);
//         sprintf(Payload,"{\"type\":\"ibeacon\",\"data\":[%s]}", mqtt_bt_msg_pub);
//         return strlen(Payload);
//     }else
//     {
//         // 4G
//         memset(mqtt_bt_msg_pub, 0, BT_DATA_BUF_SIZE);
//         mqtt_bt_msg_len = 0;
//         cx_make_bt_data(mqtt_bt_msg_pub,16);
//         sprintf(Payload,"{\"type\":\"ibeacon\",\"data\":[%s]}", mqtt_bt_msg_pub);
//         //send 
//         return strlen(Payload);
//     }
// }

/*
{
    "type":"mac",
    "data":{
        "data1":{
            "id":"308809B5",
            "data"："736C640324",
            "scanlist":[{"time":17643,"rssi":-50},{"time":17645,"rssi":-56]}]
        },
        "data2":{
            "id":"308809B2",
            "data"："736C640324",
            "scanlist":[{"time":17643,"rssi":-50}]
        },
        "data3":{
            "id":"308809B3",
            "data"："736C640324",
            "scanlist":[{"time":17643,"rssi":-50}]
        },
        "data4":{
            "id":"308809B4",
            "data"："736C640324",
            "scanlist":[{"time":17643,"rssi":-50}]
        },
        "data5":{
            "id":"308809B6",
            "data"："736C640324",
            "scanlist":[{"time":17643,"rssi":-50}]
        }
    }
}

*/

// int cx_mqtt_pub_bt_mac_data(char *data_ptr,u16 len) {
//     int i,j;
//     char *buf_String;
//     char tempbuf[20]={0};
//     cJSON *root =  cJSON_CreateObject();
//     cJSON *dataobj;
//     cJSON *obj;
//     cJSON *objarr;
//     cJSON *objarrobj;
//     int num,tempnum;
//     char *data_name[8] = {"data1","data2","data3","data4","data5"};

//     get_lbs_data();
//     cJSON_AddItemToObject(root, "type", cJSON_CreateString("mac"));

//     dataobj = cJSON_CreateObject();

//     cJSON_AddItemToObject(root, "data", dataobj);
//     num = cx_mac_name_num > 5 ? 5 : cx_mac_name_num;

//     if(num > 0) {
//         cx_ble_scan_cnt=1;
//         for(i = 0; i < num; i++) {
//             obj = cJSON_CreateObject();
//             cJSON_AddItemToObject(dataobj, data_name[i], obj);
//             cJSON_AddItemToObject(obj, "id", cJSON_CreateString(cx_mac_name[i].id.id_str));

//             memset(tempbuf,0,20);
//             tempnum = cx_mac_name[i].data_len > 10 ? 10 :cx_mac_name[i].data_len;
//             for(j = 0; j < tempnum; j++) {
//                 sprintf(&tempbuf[j*2], "%02x", cx_mac_name[i].data[j]);
//             }

//             cJSON_AddItemToObject(obj, "data", cJSON_CreateString(tempbuf));
//             objarr = cJSON_CreateArray();
//             tempnum = cx_mac_name[i].bt_num > CX_RSSI_NUM_MAX ? CX_RSSI_NUM_MAX :cx_mac_name[i].bt_num;
//             for(j = 0; j < cx_mac_name[i].bt_num; j++) {
//                 objarrobj = cJSON_CreateObject();
//                 cJSON_AddItemToObject(objarrobj, "time", cJSON_CreateNumber(cx_mac_name[i].time[j]));
//                 cJSON_AddItemToObject(objarrobj, "rssi", cJSON_CreateNumber(cx_mac_name[i].rssi[j]));
//                 cJSON_AddItemToArray(objarr, objarrobj);
//             }
//             cJSON_AddItemToObject(obj, "scanlist", objarr);
//         }
//     }

//     buf_String=cJSON_Print(root);
//     len = strlen(buf_String);
//     strcpy(data_ptr,buf_String);
//     data_ptr[len] = 0;
    
//     zyf_protocol_info("%s",data_ptr);
//     cJSON_Delete(root);
//     free(buf_String);
//     return len;
// }





