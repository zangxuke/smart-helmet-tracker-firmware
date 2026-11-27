#ifndef __GPS_H__
#define __GPS_H__

#include <time.h>


typedef enum
{
    GPS_PERIODIC_STANDBY = 0,   // (22mA*3s+0.5mA*12s)/(3s+12s)=4.8(mA) 
    GPS_PERIODIC_BACKUP,        // (22mA*3s+0.007mA*12s)/(3s+12s)=4.4(mA)
    GPS_NORMAL_MODE,            // Back to normal mode
    GPS_ALWAYSLOCATE_TM_STANDBY,// goto AlwaysLocateTM Standby,2.7mA
    GPS_ALWAYSLOCATE_TM_BACKUP, // goto AlwaysLocateTM Backup,2.6mA
    GPS_GLP_OPEN,               // static 8.9mA;walk 11.2mA;running 11.5mA;drive 21.5mA 
    GPS_GLP_CLOSE,              // OUT GLP 
    GPS_1PPS_OPEN,              // open 1PPS NMEA OUT
    GPS_1PPS_CLOSE,
    GPS_MULTI_TONE_AIC_OPEN,
    GPS_MULTI_TONE_AIC_CLOSE,   // open Multi-tone AIC(Active Interference Cancellation //add 1mA@VCC=3.3V
    GPS_EASY_TM_OPEN,           // close Multi-tone AIC(Active Interference Cancellation
    GPS_EASY_TM_CLOSE,          // open EASY TM,The default value is enable,so not neet to open
} GPS_MODE_SET_T;


typedef struct  
{
    unsigned int year; /**< Years                    - [1900, 2089]                 */
    unsigned int month;  /**< Months                   - [   1,   12]                 */
    unsigned int date;  /**< Day of the month         - [   1,   31]                 */
    unsigned int hour; /**< Hours since midnight     - [   0,   23]                 */
    unsigned int min;  /**< Minutes after the hour   - [   0,   59]                 */
    unsigned int sec;  /**< Seconds after the minute - [   0,   60] (1 leap second) */
    unsigned int hsec; /**< Hundredth part of second - [   0,   99]                 */
}nmea_utc_time;

typedef struct  
{

    nmea_utc_time utc;
    unsigned int search_cnt;
    unsigned int len;
    unsigned char useorno;
    unsigned int latitude;
    unsigned int latitude_z;
    unsigned char nshemi;
    unsigned int longitude;
    unsigned int longitude_z;
    unsigned char ewhemi;
    unsigned int speed;
    unsigned int longitudewei;
    unsigned int Mileage;
    unsigned int num_sv;
    unsigned int altitude;
    unsigned int altitude_dx;
    unsigned int accuracy;
    unsigned int quality;
    int GP_num;
    int BD_num;
    
    int GP_SNR[4];
    int BD_SNR[4];
    
    int res[4];

}nmea_msg; 

extern nmea_msg gpsx;
extern nmea_msg gpsx_rtk;
extern nmea_msg gpsx_dgnss;
extern nmea_msg gpsx_normal;

/* 最近一次有效定位解的时刻(time_t); 0 表示开机以来还没定位成功 */
extern time_t gpsx_fix_time;
/* 距最近一次有效解多少秒(单调时钟算, 不受 RTC 是否同步影响; 999999=从未定位) */
extern int cx_gps_fix_age_s(void);
/* 最近一次解是否还在数据有效期(用于上报判有效/降级基站) */
extern int cx_gps_fix_fresh(void);
/* 定位解的新鲜度门限(秒): 超过它没有新解就当"无定位"上报 beidou 基站信息。
   设 120s 的理由: 静默态每小时才定位一次, 若按"必须本拍有新解"处理,
   静默上报里永远不会带经纬度(这正是现场"上报没有经纬度"的成因之一)。 */
#define CX_GPS_FIX_VALID_S  120
/* "刚出解"门限(秒): 这么多秒内刚拿到解就不要再开 GNSS 寻一次星。
   它只影响"会不会重复寻星", 不影响上报数据有效性(那个用 CX_GPS_FIX_VALID_S)。
   设 25s(约 Interval-5)的效果:
   - 热启动只要几秒时, 到下一个上报周期解已有 27s, 超门限 -> 每周期照常寻星;
   - 万一一轮寻星很慢(比如 20s), 下个周期解还"不算旧" -> 跳过那一轮,
     自动把寻星频率降下来, 避免"开 20s / 停 10s"这种高占空比。 */
#define CX_GPS_CAPTURE_IDLE_S  25

#define GNSS_SLEEP_TIME_INTERVAL        120
#define GNSS_OK                         1

extern int GpsOpen(void);
extern int GpsClose(void);
// extern int GetGpsLocation(unsigned int timeout, unsigned char op);
extern int GetrtkGpsLocation(unsigned char *gnss_data,int len);
extern int cx_get_gga_from_nmea(unsigned char *gnss_data,int len,unsigned char *gga_data);
extern int check_nmea(const char *buf);

/* 模组内置 GNSS (qcm_gnss): 开机连续定位, 在 cx_app_init 中调用 */
extern void cx_builtin_gnss_init(void);

/* 静默期 GNSS 按需开关(移植 new_g2 策略) */
extern void cx_gnss_set_on_demand(int on);          /* on=1 进入按需(GNSS关), on=0 恢复连续定位 */
extern void cx_gnss_request_on_demand_fix(void);    /* 请求一次按需定位(不阻塞) */
/* 1: 静默按需定位正占用 3V3 轨(GNSS LDO), 其它断电源路径需避让 */
extern int  cx_gnss_power_busy(void);
extern void cx_gnss_report_location(void);          /* 位置上报入口: 普通模式先定位再上报, RTK 直接上报 */


#endif
