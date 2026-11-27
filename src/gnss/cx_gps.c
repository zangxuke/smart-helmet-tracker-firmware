 
 
// #include "ql_type.h"
 
// #include "ql_uart.h"
 
// #include "ql_error.h"

#include "cx_gps.h"
#include "cx_uart.h"
#include "cx_system.h"
#include "cx_quence_msg.h"
#include "cx_main.h"          /* cx_g_silent_flag / CX_SILENT_FIX_TIMEOUT_S: 静默态定位超时 */
#include "cx_uwb_control.h"   /* 静默态定位前按需拉起 3V3(GNSS LDO 使能在这条轨上) */
#include "cx_tts.h"           /* 播报正占用 3V3 时不要回断 */
#include "cx_nand_audio.h"    /* 录音在途时保持 3V3 */
#include "user_mqtt.h"        /* user_mqtt_clint_sta / USER_MQTT_CLINT_OK: 等建链完成再发 */
#include "qcm_gnss_api.h"
#include "qosa_rtc.h"         /* qosa_get_running_time: 单调时钟, 判定位解新旧 */
#include "qosa_system_utils.h"
#ifdef QOSA_LPM_SUPPORT
#include "qosa_lpm.h"
#endif

#include "stdint.h"           //
#include <string.h>
#include <time.h>             /* gpsx_fix_time: 定位解的时间戳 */
// #include "ql_power.h"           //

static unsigned char *cx_strstr_u8(const unsigned char *haystack, const char *needle)
{
    const unsigned char *h;
    size_t needle_len;

    if (haystack == NULL || needle == NULL)
        return NULL;

    if (*needle == '\0')
        return (unsigned char *)haystack;

    needle_len = strlen(needle);
    for (h = haystack; *h != '\0'; h++)
    {
        if (*h == (unsigned char)needle[0] && memcmp(h, needle, needle_len) == 0)
            return (unsigned char *)h;
    }
    return NULL;
}

static int cx_hexval_u8(unsigned char c)
{
    if (c >= '0' && c <= '9')
        return (int)(c - '0');
    if (c >= 'A' && c <= 'F')
        return (int)(c - 'A' + 10);
    if (c >= 'a' && c <= 'f')
        return (int)(c - 'a' + 10);
    return -1;
}

/*
 * Check NMEA sentence checksum for unsigned char buffers.
 * @buf: NMEA sentence beginning with '$' and containing '*HH'
 * @return: 1 if checksum ok, else 0
 */
static int check_nmea_u8(const unsigned char *buf)
{
    const unsigned char *p;
    unsigned char chk = 0;
    int hi, lo;

    if (buf == NULL)
        return 0;

    p = buf;
    while (*p == '$')
        p++;

    while (*p != '*' && *p != '\0')
        chk ^= *p++;

    if (*p != '*')
        return 0;

    hi = cx_hexval_u8(*(p + 1));
    lo = cx_hexval_u8(*(p + 2));
    if (hi < 0 || lo < 0)
        return 0;

    return (chk == (unsigned char)((hi << 4) | lo)) ? 1 : 0;
}

unsigned char xiaoshudian=0;


nmea_msg gpsx;
nmea_msg gpsx_rtk;
nmea_msg gpsx_dgnss;
nmea_msg gpsx_normal;
/* 最近一次有效定位解的时刻。
   ★ 原实现在上报函数里把 gpsx_normal 的 useorno/quality 清成"无效"(一次性消费),
   于是"两次定位之间再来一次上报"必然拿到 NULL —— 上报频率高于定位频率时(比如
   Interval=1~10s)大部分包都没有经纬度。改成保留最近一次解 + 用时间戳判新鲜度:
   只有超过 CX_GPS_FIX_VALID_S 没更新才当无效处理。 */
time_t  gpsx_fix_time = 0;

/* 最近一次有效解的系统运行时刻(ms, 单调时钟)。
   ★ 只用来算"这次解有多旧"。不能用 time(NULL): 没注网/没同步 RTC 时它可能一直是 0,
   于是 gpsx_fix_time 恒为 0, 新鲜度判断恒失败 —— 表现就是每个上报周期都重新冷启动
   一次 GNSS, 等效常开, 功耗波形被抹平。 */
static volatile qosa_uint32_t g_fix_tick_ms = 0;

static unsigned char gps_mode_flag = 0;

//#define BEIDOU_ENABLE

int GpsOpen(void)
{
    return gps_mode_flag;
}

int GpsClose(void)
{
    return gps_mode_flag;
}

int  RIL_GPS_GetPowerState(int *stat)
{
    if (stat)
    {
        *stat = gps_mode_flag;
    }
    return 0;
}

unsigned int NMEA_Pow(unsigned char m, unsigned char n)
{
    unsigned int result=1;     
    while(n--)result*=m;    
    return result;
}


int NMEA_Str2num(unsigned char *buf,unsigned char*dx)
{
    unsigned char *p=buf;
    unsigned int ires=0,fres=0;
    unsigned char ilen=0,flen=0,i;
    unsigned char mask=0;
    int res;
    while(1) //
    {
        if(*p=='-'){mask|=0X02;p++;}//
        if(*p==','||(*p=='*'))break;//
        if(*p=='.'){mask|=0X01;p++;}//
        else if(*p>'9'||(*p<'0'))    //
        {    
            ilen=0;
            flen=0;
            break;
        }    
        if(mask&0X01)flen++;
        else ilen++;
        p++;
    }
    if(mask&0X02)buf++;    //
    for(i=0;i<ilen;i++)    //
    {  
        ires+=NMEA_Pow(10,ilen-1-i)*(buf[i]-'0');
    }
    if(flen>5)flen=5;    //
    *dx=flen;             //
    for(i=0;i<flen;i++)    //
    {  
        fres+=NMEA_Pow(10,flen-1-i)*(buf[ilen+1+i]-'0');
    } 
    res=ires*NMEA_Pow(10,flen)+fres;
    if(mask&0X02)res=-res;           
    return res;
}                                   

unsigned char NMEA_Comma_Pos(unsigned char *buf,unsigned char cx)
{                 
    unsigned char *p=buf;
    while(cx)
    {         
        if(*buf=='*'||*buf<' '||*buf>'z'||*buf=='\r'||*buf=='\n'||*buf=='\0')return 0XFF;//
        if(*buf==',')cx--;
        buf++;
    }
    return buf-p;     
}

/*
GP:GPS-global positioning system
GN:GNSS-global navigation satellite system
GL:GLONASS system
GA:
*/

void NMEA_GPRMC_Analysis(nmea_msg *gpsx,unsigned char *buf)
{
    unsigned char *p1, *p2,*ptemp, dx;             
    unsigned char posx;     
    unsigned int temp;       
    double rs; 
    int ret;
    int timeout = 10;
    p1 = NULL;
        p1=cx_strstr_u8(buf,"$GPRMC");//GPS-global positioning system
    if(p1==NULL)
    {
            p1=cx_strstr_u8(buf,"$GNRMC");//GNSS-global navigation satellite system
        if(p1==NULL)
        {// BEIDOU
                p1=cx_strstr_u8(buf,"$BDRMC");
            if(p1==NULL)
                return;
        }
    }
    p2 = p1;
    ptemp = p1;
    timeout = 0;
    while(p2 != NULL)
    {
        p2=cx_strstr_u8((unsigned char *)(ptemp+6),"$GPRMC");//GPS-global positioning system
        if(p2==NULL)
        {
            p2=cx_strstr_u8((unsigned char *)(ptemp+6),"$GNRMC");//GNSS-global navigation satellite system
            if(p2==NULL)
            {// BEIDOU
                p1=cx_strstr_u8((unsigned char *)(ptemp+6),"$BDRMC");
                if(p1==NULL)
                    break;
            }
        }
        ptemp = p2;
        if(timeout++ > 1000)
            return;
    }
    p1 = ptemp;
    ret = check_nmea_u8(p1);
    mprintf("nmea check=:%d\r\n", ret);
    if(ret == 0)
    {
        mprintf("nmea p1=:%s\r\n", p1);
        return;
    }
    posx=NMEA_Comma_Pos(p1,1);                                //
    if(posx!=0XFF)
    {
        temp=NMEA_Str2num(p1+posx,&dx)/NMEA_Pow(10,dx);         //
        gpsx->utc.hour=temp/10000;
        gpsx->utc.min=(temp/100)%100;
        gpsx->utc.sec=temp%100;          
    }    
    posx=NMEA_Comma_Pos(p1,2);
    if(posx!=0XFF)gpsx->useorno=*(p1+posx);
    posx=NMEA_Comma_Pos(p1,3);                                //
    if(posx!=0XFF)
    {
        temp=NMEA_Str2num(p1+posx,&dx);
        gpsx->latitude=temp/NMEA_Pow(10,dx+2);    //
        rs=temp%NMEA_Pow(10,dx+2);                //'
        temp=(rs*NMEA_Pow(10,8-dx))/(double)60;
        gpsx->latitude_z=gpsx->latitude;
        gpsx->latitude = temp;
        //mprintf("%d\n",gpsx->latitude);
        //g_latitude=gpsx->latitude;              //
            
    }
    posx=NMEA_Comma_Pos(p1,4);                            // 
    if(posx!=0XFF)gpsx->nshemi=*(p1+posx);                
    //mprintf("%c\n",gpsx->nshemi);
    
     posx=NMEA_Comma_Pos(p1,5);                        //
    if(posx!=0XFF)
    {                                                  
        temp=NMEA_Str2num(p1+posx,&dx);              
        gpsx->longitude=temp/NMEA_Pow(10,dx+2);    //
        rs=temp%NMEA_Pow(10,dx+2);                //    
        temp=(rs*NMEA_Pow(10,8-dx))/(double)60;
        gpsx->longitude_z=gpsx->longitude;//
        gpsx->longitude = temp;
        //mprintf("%d\n",gpsx->longitude);     //
        //g_longitude=gpsx->longitude;        //
    }
    posx=NMEA_Comma_Pos(p1,6);                                //
    if(posx!=0XFF)gpsx->ewhemi=*(p1+posx);    
    //mprintf("%c\n",gpsx->ewhemi);
    posx=NMEA_Comma_Pos(p1,7);                        
    if(posx!=0XFF)
        {
            temp=NMEA_Str2num(p1+posx,&dx);
            gpsx->speed=temp;
            xiaoshudian=dx;
            gpsx->speed=(gpsx->speed/NMEA_Pow(10,dx));
        }
    posx=NMEA_Comma_Pos(p1,8);
    if(posx!=0XFF)
        {
            temp=NMEA_Str2num(p1+posx,&dx);
            gpsx->longitudewei=temp;
            gpsx->longitudewei=(gpsx->longitudewei/NMEA_Pow(10,dx)); // why??
        }
    posx=NMEA_Comma_Pos(p1,9);                                //
    if(posx!=0XFF)
    {
        temp=NMEA_Str2num(p1+posx,&dx);                         //
        gpsx->utc.date=temp/10000;
        gpsx->utc.month=(temp/100)%100;
        gpsx->utc.year=temp%100;          
    } 
    

}

/*
Example: 
$GPGGA,015606.000,3150.7584,N,11712.0491,E,1,5,2.28,265.0,M,0.0,M,,*65<CR><LF> 
$GNGGA,083354.000,3150.7790,N,11711.9289,E,1,8,2.85,53.2,M,0.0,M,,*4B<CR><LF> 
$BDGGA,020547.000,3150.7813,N,11711.9212,E,1,3,3.65,55.3,M,0.0,M,,*4C<CR><LF>
*/

void NMEA_GPGGA_Analysis(nmea_msg *gpsx,unsigned char *buf)
{
    unsigned char *p1,dx;             
    unsigned char posx;     
    unsigned int temp;
    int ret;
    p1=cx_strstr_u8(buf,"$GPGGA");
    if(p1==NULL)
    {
        p1=cx_strstr_u8(buf,"$GNGGA");
        if(p1==NULL)
        {// BEIDOU
            p1=cx_strstr_u8(buf,"$BDGGA");
            if(p1==NULL)
                return;
        }
    }
    ret = check_nmea_u8(p1);
    mprintf("nmea check=:%d\r\n", ret);
    if(ret == 0)
    {
        mprintf("nmea p1=:%s\r\n", p1);
        return;
    }
    posx=NMEA_Comma_Pos(p1,6);          //Fix Status
    if(posx!=0XFF)
    {
        temp=NMEA_Str2num(p1+posx,&dx);
        gpsx->quality = temp;
    }    
    posx=NMEA_Comma_Pos(p1,7);          //Number of satellites being used (0~24) 
    if(posx!=0XFF)
    {
        temp=NMEA_Str2num(p1+posx,&dx);
        gpsx->num_sv = temp;
    }
    posx=NMEA_Comma_Pos(p1,8);          //Horizontal Dilution of Precision
    if(posx!=0XFF)
    {
        temp=NMEA_Str2num(p1+posx,&dx);
        gpsx->accuracy=temp;
        gpsx->accuracy=(gpsx->accuracy/NMEA_Pow(10,dx));
    }
    
     posx=NMEA_Comma_Pos(p1,9);          //Altitude in meters according to WGS84 ellipsoid
    if(posx!=0XFF)
    {                    
        temp=NMEA_Str2num(p1+posx,&dx);
        gpsx->altitude=temp;
        gpsx->altitude_dx = dx;
        //gpsx->altitude=(gpsx->altitude/NMEA_Pow(10,dx));
        //mprintf("altitude:%d,%d\n",temp,gpsx->altitude);
    }
}
/*
$GNRMC,085024.000,A,4003.1349392,N,11619.8798267,E,0.002,268.21,200422,,,A,U*3A
$GNZDA,085024.000,20,04,2022,00,00*47
$GNGGA,085025.000,4003.1349563,N,11619.8797480,E,1,22,0.95,6.023,M,-8.391,M,,*66
*/
void NMEA_RTKGPGGA_Analysis(nmea_msg *gpsx,unsigned char *buf)
{
    unsigned char *p1,dx;
    unsigned char posx;
    unsigned int temp;
    float rs;
    int ret;
    p1=cx_strstr_u8(buf,"$GNGGA");
    if(p1==NULL)
    {
        p1=cx_strstr_u8(buf,"$GPGGA");
        if(p1==NULL)
        {// BEIDOU
            p1=cx_strstr_u8(buf,"$BDGGA");
            if(p1==NULL)
                return;
        }
    }

    ret = check_nmea_u8(p1);
    mprintf("nmea check=:%d\r\n", ret);
    if(ret == 0)
    {
        mprintf("nmea p1=:%s\r\n", p1);
        return;
    }

    posx=NMEA_Comma_Pos(p1,2);                                //
    if(posx!=0XFF)
    {
        temp=NMEA_Str2num(p1+posx,&dx);
        gpsx->latitude=temp/NMEA_Pow(10,dx+2);    //
        rs=temp%NMEA_Pow(10,dx+2);                //'
        temp=(rs*NMEA_Pow(10,8-dx))/60;
        gpsx->latitude_z=gpsx->latitude;//
        gpsx->latitude = temp;
        mprintf("%d\n",gpsx->latitude);
        //g_latitude=gpsx->latitude;              //
            
    }
    posx=NMEA_Comma_Pos(p1,3);                            // 
    if(posx!=0XFF)gpsx->nshemi=*(p1+posx);                
    mprintf("%c\n",gpsx->nshemi);
    
     posx=NMEA_Comma_Pos(p1,4);                        //
    if(posx!=0XFF)
    {                                                  
        temp=NMEA_Str2num(p1+posx,&dx);              
        gpsx->longitude=temp/NMEA_Pow(10,dx+2);    //
        rs=temp%NMEA_Pow(10,dx+2);                //'    
        temp=(rs*NMEA_Pow(10,8-dx))/60;
        gpsx->longitude_z=gpsx->longitude;//
        gpsx->longitude = temp;
        mprintf("%d\n",gpsx->longitude);     //
        //g_longitude=gpsx->longitude;        //
    }
    posx=NMEA_Comma_Pos(p1,5);                                //
    if(posx!=0XFF)gpsx->ewhemi=*(p1+posx);    
    
    posx=NMEA_Comma_Pos(p1,6);          //Fix Status
    if(posx!=0XFF)
    {
        temp=NMEA_Str2num(p1+posx,&dx);
        gpsx->quality = temp;
    }    
    posx=NMEA_Comma_Pos(p1,7);          //Number of satellites being used (0~24) 
    if(posx!=0XFF)
    {
        temp=NMEA_Str2num(p1+posx,&dx);
        gpsx->num_sv = temp;
    }
    posx=NMEA_Comma_Pos(p1,8);          //Horizontal Dilution of Precision
    if(posx!=0XFF)
    {
        temp=NMEA_Str2num(p1+posx,&dx);
        gpsx->accuracy=temp;
        gpsx->accuracy=(gpsx->accuracy/NMEA_Pow(10,dx));
    }
    
     posx=NMEA_Comma_Pos(p1,9);          //Altitude in meters according to WGS84 ellipsoid
    if(posx!=0XFF)
    {                    
        temp=NMEA_Str2num(p1+posx,&dx);
        gpsx->altitude=temp;
        gpsx->altitude_dx = dx;
        //gpsx->altitude=(gpsx->altitude/NMEA_Pow(10,dx));
        mprintf("altitude:%d,%d,%d\n",temp,gpsx->altitude,dx);
    }
}

/*
$GPGSV,3,1,11,02,,,19,04,13,095,34,06,,,29,09,14,129,34,0*6C
*/
void NMEA_GPGSV_Analysis(nmea_msg *gpsx,unsigned char *buf)
{
    unsigned char *p1,dx;
    unsigned char posx;
    p1=cx_strstr_u8(buf,"$GPGSV");
    if(p1==NULL)
    {
        return;
    }
    posx=NMEA_Comma_Pos(p1,3);          //Fix Status
    if(posx!=0XFF)
    {
        gpsx->GP_num=NMEA_Str2num(p1+posx,&dx);
    }
    posx=NMEA_Comma_Pos(p1,7);          //Fix Status
    if(posx!=0XFF)
    {
        gpsx->GP_SNR[0]=NMEA_Str2num(p1+posx,&dx);
    }    
    posx=NMEA_Comma_Pos(p1,11);          //Number of satellites being used (0~24) 
    if(posx!=0XFF)
    {
        gpsx->GP_SNR[1]=NMEA_Str2num(p1+posx,&dx);
    }
    posx=NMEA_Comma_Pos(p1,15);          //Horizontal Dilution of Precision
    if(posx!=0XFF)
    {
        gpsx->GP_SNR[2]=NMEA_Str2num(p1+posx,&dx);
    }
    posx=NMEA_Comma_Pos(p1,19);          //Horizontal Dilution of Precision
    if(posx!=0XFF)
    {
        gpsx->GP_SNR[3]=NMEA_Str2num(p1+posx,&dx);
    }
}
/*
$BDGSV,3,1,11,02,,,19,04,13,095,34,06,,,29,09,14,129,34,0*6C
*/

void NMEA_BDGSV_Analysis(nmea_msg *gpsx, unsigned char *buf)
{
    unsigned char *p1,dx;
    unsigned char posx;
    p1=cx_strstr_u8(buf,"$BDGSV");
    if(p1==NULL)
    {
        return;
    }
    posx=NMEA_Comma_Pos(p1,3);          //Fix Status
    if(posx!=0XFF)
    {
        gpsx->BD_num=NMEA_Str2num(p1+posx,&dx);
    }
    posx=NMEA_Comma_Pos(p1,7);          //Fix Status
    if(posx!=0XFF)
    {
        gpsx->BD_SNR[0]=NMEA_Str2num(p1+posx,&dx);
    }    
    posx=NMEA_Comma_Pos(p1,11);          //Number of satellites being used (0~24) 
    if(posx!=0XFF)
    {
        gpsx->BD_SNR[1]=NMEA_Str2num(p1+posx,&dx);
    }
    posx=NMEA_Comma_Pos(p1,15);          //Horizontal Dilution of Precision
    if(posx!=0XFF)
    {
        gpsx->BD_SNR[2]=NMEA_Str2num(p1+posx,&dx);
    }
    posx=NMEA_Comma_Pos(p1,19);          //Horizontal Dilution of Precision
    if(posx!=0XFF)
    {
        gpsx->BD_SNR[3]=NMEA_Str2num(p1+posx,&dx);
    }
}

void GPS_Analysis(nmea_msg *gpsx, unsigned char *buf)
{
    NMEA_GPRMC_Analysis(gpsx,buf);
    NMEA_GPGGA_Analysis(gpsx,buf);
    NMEA_GPGSV_Analysis(gpsx,buf);
    //NMEA_BDGSV_Analysis(gpsx,buf);
}

void GpsAnalysis(nmea_msg *gpsx, unsigned char *gpsdata)
{
    GPS_Analysis(gpsx,gpsdata);
}

void GpsRTKAnalysis(nmea_msg *gpsx, unsigned char *gpsdata)
{
    NMEA_RTKGPGGA_Analysis(gpsx, gpsdata);
}

// static void gnss_snr_init(nmea_msg *gpsx)
// {
//     int i, *p;
//
//     gpsx->GP_num =0;
//     gpsx->BD_num =0;
//     p=&gpsx->GP_SNR[0];
//     for(i = 0; i < 8; i++)
//     {
//         p[i] = 0;
//     }
// }
//
// static int gnss_snr_check(nmea_msg *gpsx)
// {
//     int i,*p;
//
//     p=&gpsx->GP_SNR[0];
//     for(i = 0; i < 8; i++)
//     {
//         if(p[i] > 35)
//             return 0;
//     }
//     if((gpsx->BD_num == 0) &&(gpsx->GP_num == 0))
//         return -1;
//     p=&gpsx->GP_SNR[0];
//     for(i = 0; i < 8; i++)
//     {
//         if(p[i] > 20)
//             return 0;
//     }
//     if((gpsx->BD_num < 3) &&(gpsx->GP_num < 3))
//         return -2;
//     return -3;
// }


// static unsigned char gps_rdBuff[GNSS_DATA_LEN+32];
// int GetGpsLocation(unsigned int timeout, unsigned char op)
// {
//     unsigned char times=0;
//     int iRet;
//     int gps_status;
//     int ret = -1;
//     unsigned char gps_cnt = 0;
//     unsigned char gnss_unlock_cnt = 0;
//     static int gnss_lock_flag = 0;
//     int gnss_delay_cnt = 0;
//     if(op)
//     {
//         int flag = systemset.Interval > GNSS_SLEEP_TIME_INTERVAL ? 1 : 0;
//         iRet = 1;
//         RIL_GPS_GetPowerState(&gps_status);
//         if(gps_status == 0)
//         {
//             iRet = GpsOpen();
//         }
//         if (1 != iRet)
//         {
//             mprintf("Power on GPS fail, iRet = %d.\r\n", iRet);       
//             ret = -1;//return -1;
//         }
//         else
//         {
//             int len;
//             while (timeout)
//             {
//                 timeout--;
//                 times++;
//                 gpsx.search_cnt = times;
//                 gpsx.useorno = 0;
//                 gnss_snr_init(&gpsx);
//                 memset(gps_rdBuff, 0, GNSS_DATA_LEN+32);
//                 iRet = cx_gnss_get_location(gps_rdBuff, &len, gnss_lock_flag);
//                 mprintf("cx_gnss_get_location %d\r\n", iRet);
//                 if (0 == iRet)
//                 {
//                     mprintf("Read %d information failed.\r\n", iRet);
//                     cx_gnss_enable_set(1);
//                     continue;
//                 }
//                 else
//                 {
//                     GpsAnalysis(&gpsx,(unsigned char *)gps_rdBuff);
//                 }
//                 gpsx.len = len;
//                 mprintf("\r\nstatsn,bd_num:%d,gps_num:%d:%bd:%d:%d:%d:%d-gps:%d:%d:%d:%d\r\n", 
//                 gpsx.BD_num,gpsx.GP_num,
//                 gpsx.BD_SNR[0], gpsx.BD_SNR[1], gpsx.BD_SNR[2],gpsx.BD_SNR[3], 
//                 gpsx.GP_SNR[0], gpsx.GP_SNR[1], gpsx.GP_SNR[2],gpsx.GP_SNR[3]);
//           
//                 if(gpsx.useorno == 65)
//                 {
//                     mprintf("\r\n++ Gps = %d s ++\r\n",times);
//                     gpsx.useorno=GNSS_OK;
//                     ret = 0;//return 0;
//                     gnss_lock_flag =1;
//                     if(systemset.Interval >= GNSS_SLEEP_TIME_INTERVAL)
//                     {
//                         gnss_delay_cnt++;
//                         if(timeout <=0)
//                             goto GPS_CLOSE_TAB;
//                         else
//                         {
//                             if(gpsx.num_sv < 15)
//                             {
//                                 if(gnss_delay_cnt > 35)
//                                     goto GPS_CLOSE_TAB;
//                             }else
//                             {
//                                 if(gnss_delay_cnt > 10)
//                                     goto GPS_CLOSE_TAB;
//                             }
//                         }
//                     }
//                     else
//                     {
//                         goto GPS_CLOSE_TAB;
//                     }
//                 }else
//                 {
//                     gnss_lock_flag = 0;
//                     if(gnss_snr_check(&gpsx) == -1)
//                     {
//                         if(systemset.Interval >= GNSS_SLEEP_TIME_INTERVAL)
//                         {
//                             gnss_unlock_cnt++;
//                         }else
//                         {
//                             gnss_unlock_cnt+=2;
//                         }
//                     }
//             
//                     if(gnss_snr_check(&gpsx) != 0)
//                     {
//                         gnss_unlock_cnt++;
//                     }else
//                     {
//                         gnss_unlock_cnt = 0;
//                     }
//                     if(gnss_unlock_cnt > 15)
//                         break;
//                 }
//             }
//         
//             if (gpsx.useorno != GNSS_OK)
//             {
//                 ret = -1;//return -1;
//             }
//         }
//         gpsx.search_cnt = times;
// GPS_CLOSE_TAB:
//         RIL_GPS_GetPowerState(&gps_status);
//         if(gps_status == 1)
//         {
//             if((systemset.Interval >= GNSS_SLEEP_TIME_INTERVAL) || (systemset.Interval < 0))
//             {
//                 iRet = GpsClose();
//                 if (0 != iRet)
//                 {
//                     mprintf("GpsClose fail, iRet = %d.\r\n", iRet);
//                 }
//                 else
//                 {
//                     mprintf("GPS close ok\r\n");
//                 }
//             }
//         }
//     }
//     return ret;
// }

int GetrtkGpsLocation(unsigned char *gnss_data,int len)
{
    int ret = -1;

    gpsx.quality = 0;
    gpsx.useorno = -1;
    gpsx.latitude = gpsx.longitude = 0;

    GpsRTKAnalysis(&gpsx, (unsigned char*)gnss_data);
    if((gpsx.latitude > 1) && (gpsx.longitude > 1))
    {
        mprintf("gpsx.quality:%d\r\n", gpsx.quality);
        switch(gpsx.quality)
        {
            case 1:
                gpsx.useorno = GNSS_OK;
                memcpy(&gpsx_normal, &gpsx, sizeof(nmea_msg));
                break;
            case 2:
                gpsx.useorno = GNSS_OK;
                memcpy(&gpsx_dgnss, &gpsx, sizeof(nmea_msg));
                break;
            case 3:
            case 4:
            case 5:
            case 6:
                gpsx.useorno = GNSS_OK;
                memcpy(&gpsx_rtk, &gpsx, sizeof(nmea_msg));
                break;
            default:
                /* quality 0: 无效解, 不更新缓存(否则会把上一次好坐标冲成 0) */
                return ret;
        }
        gpsx_fix_time = time(NULL);      /* 本次有效解的时刻, 供上报判断新鲜度 */
        g_fix_tick_ms = qosa_get_running_time();   /* 单调时钟, 不依赖 RTC */
        ret = 0;
    }
    return ret;
}


int cx_get_gga_from_nmea(unsigned char *gnss_data,int len,unsigned char *gga_data)
{
    unsigned char *p1,*p2;
    int i = 0;
    unsigned char *gnss_data_new;
    int search_len = len - 6;

    if(len < 10)
        return 0;

    while(i < search_len)
    {
        // GNGGA flag
        if((gnss_data[i] == '$') &&
            (gnss_data[i + 1] == 'G') &&
            (gnss_data[i + 3] == 'G') &&
            (gnss_data[i + 4] == 'G') &&
            (gnss_data[i + 5] == 'A'))
        {
            break;
        }

        // end flag
        //if(gnss_data[i] == '$')
        //    break;

        i++;
        if(i >= search_len)
            return 0;
    }
    if(i >= search_len)
        return 0;

    gnss_data_new = &gnss_data[i];
    
    p1=cx_strstr_u8(gnss_data_new,"$GNGGA");
    if(p1 == NULL)
    {
        p1=cx_strstr_u8(gnss_data_new,"$GPGGA");
        if(p1 == NULL)
        {
            p1=cx_strstr_u8(gnss_data_new,"$BDGGA");
        }
    }
    if(p1 != NULL)
    {
        p2=cx_strstr_u8(p1+5,"$");
        if(p2 == NULL)
        {
            p2=cx_strstr_u8(p1+5,"\n");
            if(p2 == NULL)
            {
                p2=cx_strstr_u8(p1+5,"\r");
            }
        }
        if(p2 != NULL)
        {
            unsigned int gga_len = p2 - p1;
            gga_len = gga_len > 127 ? 127 : gga_len;
            memcpy(gga_data, p1, gga_len);
            gga_data[gga_len] = '\0';
            mprintf("gnss_data(%d)-gga:%s\r\n", len, gga_data);
            return gga_len;
        }
    }
    return 0;
}

/*===========================================================================
 * 模组内置 GNSS (EG800Z LG, qcm_gnss API)
 * 开机常开连续定位; NMEA 回调复用既有 gpsx 解析, 并把 GGA 投递给 NTRIP 任务
 * =========================================================================*/
#define CX_BUILTIN_GNSS_TASK_STACK_SIZE   4096
#define CX_BUILTIN_GNSS_TASK_PRIO         QOSA_PRIORITY_NORMAL

static qosa_task_t g_cx_builtin_gnss_task = QOSA_NULL;

/* 静默期 GNSS 按需开关(移植 new_g2 策略): 连续定位=0, 按需=1 */
static volatile int g_gnss_on_demand = 0;
static volatile int g_gnss_fix_request = 0;
/* GNSS 是否已 start(供连续/按需切换时避免重复 start) */
static int g_gnss_started = 0;

/* 工作态是否连续定位。
   ★ 16:06 版为了"小周期也能拿到坐标"改成 Interval<=60s 连续定位, 功能确实好了,
   但代价是 GNSS 引擎 24h 常开: 电流基线被抬到 20~40mA, 周期脉冲被抹平,
   与 11.23 的功耗波形完全对不上。
   ★ 现在改成 "按需定位 + 定位解缓存": 不再靠常住, 而是
     1) 上报时若最近一次解还新鲜(CX_GPS_FIX_VALID_S 内) -> 直接用, GNSS 保持关闭;
     2) 解过期/从没有过 -> 才启动一次捕获, 拿到解立刻 stop;
     3) 一次捕获(冷启动 30~40s)可以覆盖后面好几次上报, 所以平均占空比反而比
        11.23 "每周期开 10s" 更低, 而每个包都有经纬度。
   只有 RTK 差分模式必须连续(ntrip 要实时 GGA)。 */
static int cx_gnss_need_continuous(void)
{
    if (cx_g_silent_flag) {
        return 0;                      /* 静默: 按需(省电), 只有上报/告警才定位 */
    }
    return (systemset.rtk_mode != GNSS_NORMAL) ? 1 : 0;
}

/* 按需定位是否正在进行中(捕获一次可能跨过下一个上报周期)。
   上报路径看到它就把"最近一次解"先发出去, 不要再排队开第二次捕获 ——
   否则每隔 Interval 都重启一次, 等效于常开。 */
static volatile int g_gnss_fix_busy = 0;

/* 芯片报"拿到有效定位"的瞬间置 1(通知回调里)。
   等待循环看到它就立刻 stop, 出解到断电只差几十毫秒 —— 这是把"寻星持续时间"
   压到最短的关键: 原来 1s 轮询, 出解后还要白开 0~1s; 更早的版本则是死等 10s/45s。 */
static volatile int g_gnss_fix_acquired = 0;

/* 距最近一次有效解过去了多少秒。
   返回 999999 表示开机以来还没有过有效解。
   用系统运行时间(qosa_get_running_time)算, 不受 RTC 是否同步影响。 */
int cx_gps_fix_age_s(void)
{
    qosa_uint32_t tick = g_fix_tick_ms;
    qosa_uint32_t now;

    if (tick == 0) {
        return 999999;
    }
    now = qosa_get_running_time();
    if (now < tick) {
        return 0;                      /* 回绕/异常, 保守当作刚更新 */
    }
    return (int)((now - tick) / 1000);
}

/* 最近一次有效解是否还在可用期内(上报数据有效性) */
int cx_gps_fix_fresh(void)
{
    if (gpsx_normal.useorno != GNSS_OK) {
        return 0;
    }
    return (cx_gps_fix_age_s() <= CX_GPS_FIX_VALID_S) ? 1 : 0;
}

/* 最近一次解是否"刚拿到", 不需要再开一次 GNSS 去寻星。
   这是控制寻星占空比的关键: 一个上报周期一次寻星, 同一个周期内(以及刚出解
   的几秒内)再来上报就复用, 避免重复开机。 */
static int cx_gps_fix_just_now(void)
{
    if (gpsx_normal.useorno != GNSS_OK) {
        return 0;
    }
    return (cx_gps_fix_age_s() <= CX_GPS_CAPTURE_IDLE_S) ? 1 : 0;
}

/* 静默按需定位是否正占着 3V3 轨(GNSS LDO 在这条轨上):
   播报收尾/其它断电源路径要先问一句, 否则会把正在定位的 GNSS 断电 */
static volatile int g_gnss_pwr_busy = 0;

int cx_gnss_power_busy(void)
{
    return g_gnss_pwr_busy;
}

/* 下一次寻星的等待上限(秒), 自学习:
   - 开机首轮不知道星历状态, 按冷启动 45s;
   - 出解后按"上次实际耗时 + 8s"收回(限幅 15~45s), 热启动只要几秒时上限就收到 15s,
     这样即使偶尔信号差也不会一开就是半分钟;
   - 没出解则回到 45s, 给它一次从容冷启动的机会(否则会一直卡在短上限里出不了解)。 */
static int s_fix_timeout_s = 45;

/* 按需定位的超时上限(秒)。
   注意这只是"死等上限", 不是每次都要跑满: 出解瞬间就 stop(见 cx_gnss_on_demand_fix)。 */
static int cx_gnss_fix_timeout_by_interval(void)
{
    if (cx_g_silent_flag) {
        return CX_SILENT_FIX_TIMEOUT_S;    /* 静默: 45s, 与 90s 联网窗口配套 */
    }
    return s_fix_timeout_s;
}

/* 把 qcm_gnss 的定位结果补进上报用的全局缓存。
   正常情况 NMEA 回调(GetrtkGpsLocation)已经把解写进 gpsx_normal, 但"取到有效解"
   与"NMEA 解析完成"之间有一个极短的空窗: 若这一拍正好上报, 就会发出 NULL。
   所以定位刚成功、而缓存还是旧的时候, 直接用 API 的解补一次。
   ★ 坐标格式与 NMEA 解析保持一致: 上报用 dd.dddddddd, 即
     latitude_z = 度, latitude = 小数度 * 1e8。 */
static void cx_gnss_sync_from_loc(const qcm_gnss_location_t *loc)
{
    time_t now = time(NULL);
    unsigned int deg;

    if ((loc == QOSA_NULL) || (!loc->valid)) {
        return;
    }
    if (cx_gps_fix_age_s() <= 2) {
        return;                            /* NMEA 刚更新过, 不覆盖 */
    }

    deg = (unsigned int)(loc->latitude  < 0 ? -loc->latitude  : loc->latitude);
    gpsx_normal.latitude_z = deg;
    gpsx_normal.latitude   = (unsigned int)(((loc->latitude  < 0 ? -loc->latitude  : loc->latitude)
                              - (double)deg) * 100000000.0);
    deg = (unsigned int)(loc->longitude < 0 ? -loc->longitude : loc->longitude);
    gpsx_normal.longitude_z = deg;
    gpsx_normal.longitude   = (unsigned int)(((loc->longitude < 0 ? -loc->longitude : loc->longitude)
                              - (double)deg) * 100000000.0);
    gpsx_normal.nshemi = (loc->latitude  < 0) ? 'S' : 'N';
    gpsx_normal.ewhemi = (loc->longitude < 0) ? 'W' : 'E';
    gpsx_normal.num_sv = (unsigned int)loc->satellites_tracked;
    gpsx_normal.quality = 1;
    gpsx_normal.useorno = GNSS_OK;
    gpsx_fix_time = now;
    g_fix_tick_ms = qosa_get_running_time();
    mprintf("[GNSS] sync from api: lat=%u.%08u lon=%u.%08u sv=%d\r\n",
            gpsx_normal.latitude_z, gpsx_normal.latitude,
            gpsx_normal.longitude_z, gpsx_normal.longitude,
            loc->satellites_tracked);
}

/* 按需定位一次: start -> 等有效定位(出解立刻停) -> stop;
 * NMEA 回调已刷新全局 gpsx, 供 MQTT 上报读取。返回 1=定位成功 0=超时未定位
 *
 * ★ "寻星要多久"的三个决定因素, 现在都按最省电的方式处理:
 *   1) 启动方式: 以前每轮都先 qcm_gnss_stop() 再 start, 等于把星历扔掉做冷启动,
 *      出解要 30~40s; 现在工作态 3V3 一直有点, 不 stop, 且显式要求 RESET_HOT,
 *      复用上一轮的星历/位置/时间, 出解通常 1~5s。
 *   2) 收手时机: 芯片一报 FIX_ACQUIRED(或 GGA quality>0 刷新时间戳)就 break,
 *      200ms 轮询, 出解到断电只要几十毫秒; 不再死等固定 10s/45s。
 *   3) 死等上限: 工作态 20s, 静默态 45s(真空冷启动), 只在一直收不到星时才跑满。 */
static int cx_gnss_on_demand_fix(void)
{
    qcm_gnss_location_t loc = {0};
    qosa_uint32_t old_tick, t0, waited_ms = 0;
    int timeout = cx_gnss_fix_timeout_by_interval();
    int ok      = 0;
    int sats_seen = 0;
    int poll_cnt  = 0;

    /* 静默态是"3V3 断电 -> 本次再上电", 芯片经历过掉电, 驱动内部状态与实际
       状态可能不一致: 先 stop 一次把驱动状态复位, 再走完整冷启动流程。
       工作态不能这么做 —— 这一 stop 会把备份域里的星历一起丢掉, 热启动就没了。 */
    if (cx_g_silent_flag) {
        (void)qcm_gnss_stop();
        qosa_task_sleep_ms(50);
    }

    /* 热启动: 复用上一次的星历/位置/时间。星历过期时芯片会自己退化成冷启动继续搜,
       不需要我们判断, 所以这里无脑用 HOT。接口是异步的, 给它 30ms 落地。 */
    (void)qcm_gnss_set_reset_mode(QCM_GNSS_RESET_HOT);
    qosa_task_sleep_ms(30);

    g_gnss_fix_acquired = 0;
    old_tick = g_fix_tick_ms;

    if (qcm_gnss_start() != QCM_GNSS_ERR_OK) {
        mprintf("[GNSS] on-demand start fail\r\n");
        return 0;
    }

    t0 = qosa_get_running_time();
    while (waited_ms < (qosa_uint32_t)timeout * 1000U) {
        qosa_task_sleep_ms(200);                       /* 200ms 一拍: 出解即走 */
        waited_ms = qosa_get_running_time() - t0;

        /* 出解判据: 芯片通知, 或 NMEA 解析刷新了有效解时间戳(两者谁先到算谁) */
        if (g_gnss_fix_acquired || (g_fix_tick_ms != old_tick)) {
            ok = 1;
            break;
        }

        /* 每秒看一眼跟踪到的卫星数, 只用于日志排障。
           ★ 不要用"若干秒还没星"来提前收手: 芯片的 satellites_tracked 在出解前
           一直是 0(GGA 的 numSV 要等定位才填), 按它收手会每轮都在 12s 被砍断,
           永远出不了解 —— 现场"定时上报里 1x/1y 全是 NULL"就是这么来的。 */
        if ((++poll_cnt % 5) == 0) {
            if ((qcm_gnss_get_location(&loc) == QCM_GNSS_ERR_OK) &&
                (loc.satellites_tracked > 0)) {
                sats_seen = loc.satellites_tracked;
            }
        }
    }

    if (ok && (qcm_gnss_get_location(&loc) == QCM_GNSS_ERR_OK) && loc.valid) {
        cx_gnss_sync_from_loc(&loc);                   /* 补 NMEA 解析的空窗 */
    }
    qcm_gnss_stop();

    /* 自学习等待上限: 出解 -> 按本次耗时 +8s 收紧(15~45s); 没出解 -> 回到 45s 冷启动 */
    if (ok) {
        int next = (int)(waited_ms / 1000U) + 8;
        if (next < 15) next = 15;
        if (next > 45) next = 45;
        s_fix_timeout_s = next;
    } else {
        s_fix_timeout_s = 45;
    }

    mprintf("[GNSS] fix %s in %u.%us sats=%d timeout=%ds next=%ds\r\n",
            ok ? "ok" : "FAIL", (unsigned)(waited_ms / 1000U),
            (unsigned)((waited_ms % 1000U) / 100U), sats_seen, timeout,
            s_fix_timeout_s);
    return ok;
}

/* 切换 GNSS 工作模式: on=1 进入按需(GNSS 关闭, 等请求); on=0 恢复连续定位 */
void cx_gnss_set_on_demand(int on)
{
    g_gnss_on_demand = on ? 1 : 0;
    if (on) {
        qcm_gnss_stop();
        g_gnss_started = 0;
    } else {
        g_gnss_fix_request = 0;
        /* 连续定位的 start 统一交给 GNSS 任务循环去做(它会先 stop 再 start,
           保证 3V3 掉过电之后驱动状态是干净的); 这里只清标志 */
    }
    mprintf("[GNSS] set on_demand=%d\r\n", g_gnss_on_demand);
}

/* 请求一次按需定位(供静默上报定时器调用, 不阻塞) */
void cx_gnss_request_on_demand_fix(void)
{
    g_gnss_fix_request = 1;
}

/* 位置上报入口(工作态周期上报唯一入口):
   连续定位(RTK)时当前解始终有效 -> 直接发;
   普通模式 -> 也是立刻发(有解带解, 过期降级基站), 同时后台补一次寻星。
   ★ 任何情况下都不能"等定位完成再发": 上报定时器要等这一拍真的发出去了才重挂,
     等定位就等于把上报周期改成"Interval + 寻星耗时", 寻星一慢还会整轮丢报。 */
void cx_gnss_report_location(void)
{
    /* gnss_enable=0 时 mqtt 层本就不发定位, 不做无用定位(直接发由 mqtt 层拦截) */
    if (systemset.gnss_enable == 0) {
        SendMsg2MqttForIotGnssData();
        return;
    }
    if (cx_gnss_need_continuous()) {
        SendMsg2MqttForIotGnssData();   /* RTK: 连续定位, 当前解随时有效 */
        return;
    }
    /* 普通模式(工作态按需):
       ★ 上报节奏必须由定时器决定, 绝不能"等定位完成再发" —— 上报定时器是在
       MSG_IOT_TASK_SENDDATA_MQTT 里重挂的, 一旦这一拍不发, 下一拍的相位就被
       寻星时长拖走(现场 Interval=30 变成 43s 一次), 寻星再慢一点整轮就丢报,
       表现就是"paho 收不到定时上报"。
       所以: 本拍立刻发(有解带解, 过期就先降级基站), 同时后台补一次寻星,
       下一个周期自然就带上新坐标。 */
    if ((!cx_gps_fix_just_now()) && (!g_gnss_fix_busy)) {
        cx_gnss_request_on_demand_fix();    /* 后台补解, 不阻塞本次上报 */
    }
    SendMsg2MqttForIotGnssData();
}

static void cx_builtin_gnss_notify_cb(qcm_gnss_notify_e notify, qcm_gnss_err_e error_code)
{
    switch (notify)
    {
    case QCM_GNSS_NOTIFY_CFG_EVT:
        mprintf("[GNSS] cfg evt err=%d\r\n", error_code);
        break;
    case QCM_GNSS_NOTIFY_START_EVT:
        mprintf("[GNSS] start evt err=%d\r\n", error_code);
        break;
    case QCM_GNSS_NOTIFY_STOP_EVT:
        mprintf("[GNSS] stop evt err=%d\r\n", error_code);
        break;
    case QCM_GNSS_NOTIFY_FIRMWARE_LOAD_EVT:
        mprintf("[GNSS] firmware load evt err=%d\r\n", error_code);
        break;
    case QCM_GNSS_NOTIFY_TRACK:
        mprintf("[GNSS] tracking...\r\n");
        break;
    case QCM_GNSS_NOTIFY_FIX_ACQUIRED:
        g_gnss_fix_acquired = 1;       /* 出解了: 等待循环立刻收手, 少开几百毫秒 */
        mprintf("[GNSS] fix acquired\r\n");
        break;
    case QCM_GNSS_NOTIFY_FIX_LOST:
        mprintf("[GNSS] fix lost\r\n");
        break;
    case QCM_GNSS_NOTIFY_ERROR_RECOVERABLE:
        mprintf("[GNSS] recoverable err=%d\r\n", error_code);
        break;
    case QCM_GNSS_NOTIFY_ERROR_FATAL:
        mprintf("[GNSS] fatal err=%d\r\n", error_code);
        break;
    default:
        break;
    }
}

static void cx_builtin_gnss_nmea_cb(const char *nmea, int nmea_len)
{
    char *gga_copy;

    if ((nmea == QOSA_NULL) || (nmea_len <= 0))
    {
        return;
    }

    /* 调测: 确认内置 GNSS 芯片有 NMEA 输出 (前3条打印, 之后每分钟计数一次) */
    {
        static uint32_t s_nmea_cnt = 0;
        s_nmea_cnt++;
        if (s_nmea_cnt <= 3)
        {
            mprintf("[GNSS] nmea#%u %.72s\r\n", s_nmea_cnt, nmea);
        }
        else if ((s_nmea_cnt % 180) == 0)
        {
            mprintf("[GNSS] nmea recv cnt=%u\r\n", s_nmea_cnt);
        }
    }

    /* 复用既有 GGA 解析, 更新全局 gpsx (MQTT 上报数据源) */
    GetrtkGpsLocation((unsigned char *)nmea, nmea_len);

    /* GGA 语句投递给 NTRIP 任务 (NTRIP/差分 GGA 上行); 队列未创建时内部丢弃, nmea 任务负责 free */
    if (strstr(nmea, "GGA") != QOSA_NULL)
    {
        gga_copy = (char *)qosa_malloc(nmea_len + 1);
        if (gga_copy != QOSA_NULL)
        {
            memcpy(gga_copy, nmea, nmea_len);
            gga_copy[nmea_len] = '\0';
            SendMsgGga2NtripData(gga_copy, nmea_len);
        }
    }
}

static void cx_builtin_gnss_task(void *arg)
{
    qcm_gnss_cfg_t      cfg = {0};
    qcm_gnss_location_t loc = {0};
    qcm_gnss_err_e      err;
    qosa_uint32_t       log_cnt = 0;

    (void)arg;
    qosa_task_sleep_ms(5000);  /* 等待系统/协议栈初始化完成 */

    mprintf("[GNSS] builtin gnss init...\r\n");
    err = qcm_gnss_init(cx_builtin_gnss_notify_cb, cx_builtin_gnss_nmea_cb);
    if (err != QCM_GNSS_ERR_OK)
    {
        mprintf("[GNSS] qcm_gnss_init fail err=%d\r\n", err);
        return;
    }

    err = qcm_gnss_get_cfg(&cfg);
    if (err != QCM_GNSS_ERR_OK)
    {
        mprintf("[GNSS] qcm_gnss_get_cfg fail err=%d\r\n", err);
        return;
    }

    /* GPS+北斗+伽利略+GLONASS 多系统; 北斗语句使用 $BD 前缀以兼容现有解析 */
    cfg.multi_constel = QCM_MULTI_GP_GB_GA_GL;
    cfg.bds_prefix    = QCM_GNSS_BDS_PREFIX_BD;
    cfg.fix_count     = 0;  /* 0 = 连续定位(本工程靠 stop 收手, 见 cx_gnss_on_demand_fix) */
    /* 暂不启用 AGPS / NTP */
    cfg.agps_cfg.enable = QOSA_FALSE;
    cfg.ntp_cfg.enable  = QOSA_FALSE;

    /* ★ 备份域供电(与 APFLASH 互斥, 二选一):
       它决定"停一次之后还能不能热启动"。没有备份域 => stop 就等于扔星历,
       下一轮必然冷启动 30~40s, 寻星持续时间压不下来、平均电流自然高。
       先要备份域(省电效果最好), 不被支持时退到 APFLASH(星历存 flash, 次优)。 */
    cfg.backup_power_enable = QOSA_TRUE;
    cfg.apflash_enable      = QOSA_FALSE;

    err = qcm_gnss_set_cfg(&cfg);
    if (err != QCM_GNSS_ERR_OK)
    {
        mprintf("[GNSS] set_cfg(backup_power) fail err=%d, try apflash\r\n", err);
        cfg.backup_power_enable = QOSA_FALSE;
        cfg.apflash_enable      = QOSA_TRUE;
        err = qcm_gnss_set_cfg(&cfg);
        if (err != QCM_GNSS_ERR_OK)
        {
            mprintf("[GNSS] set_cfg(apflash) fail err=%d, keep default\r\n", err);
        }
    }
    mprintf("[GNSS] nv cfg: backup_power=%d apflash=%d constel=%d\r\n",
            (int)cfg.backup_power_enable, (int)cfg.apflash_enable, (int)cfg.multi_constel);
    qosa_task_sleep_ms(200);

    /* 普通模式: 开机不再常开 GNSS(对齐 800M 定位完就关), 等首次上报请求再 start;
       RTK 差分模式: 必须连续定位, 保持开机常开 */
    if (cx_gnss_need_continuous())
    {
        err = qcm_gnss_start();
        if (err != QCM_GNSS_ERR_OK)
        {
            mprintf("[GNSS] qcm_gnss_start fail err=%d\r\n", err);
            return;
        }
        g_gnss_started = 1;
    }
    gps_mode_flag = 1;

    /* 普通模式开机先定位一次(对齐 800M 开机 GetGpsLocation), 保证 SOS/报警有初始坐标;
       RTK 模式开机已常开, 无需此请求 */
    if (!cx_gnss_need_continuous()) {
        g_gnss_fix_request = 1;
    }

    while (1)
    {
        /* 按需定位(静默态): GNSS 平时关闭, 收到上报/告警请求才 start->定位->stop。
           工作态走下面的连续定位分支, 不再每轮重启 GNSS。 */
        if (g_gnss_on_demand || !cx_gnss_need_continuous())
        {
            /* 进入静默(或运行时从连续切到按需): 若仍常开则先关掉 */
            if (g_gnss_started) {
                qcm_gnss_stop();
                g_gnss_started = 0;
            }
            if (g_gnss_fix_request)
            {
                int pwr_held = 0;

                g_gnss_fix_request = 0;
                g_gnss_fix_busy    = 1;   /* 捕获+发布期间, 上报路径直接用最近解, 不再排队 */

                /* ★ 静默省电时 VDD_3V3_EN 被拉低, 而内置 GNSS 的 LDO 使能就是这条轨:
                   旧版静默上报"永远没有经纬度"就是这里 —— GNSS 根本没电,
                   qcm_gnss_start() 照样返回 OK, 但一颗星也收不到, ok=0。
                   定位前按需把轨拉起来, 报完再回断(与播报共用同一条轨, 互相避让) */
                if (cx_g_silent_flag && !cx_uwb_power_is_on())
                {
                    mprintf("[GNSS] silent fix: 3V3 rail on\r\n");
                    cx_uwb_set_power(1);
                    pwr_held = 1;
                    g_gnss_pwr_busy = 1;
                    qosa_task_sleep_ms(400);    /* 等 GNSS LDO 与晶振稳定 */
                }

                cx_gnss_on_demand_fix();        /* 刷新全局 gpsx, 结束后 stop */

                /* ★ 只有静默态需要在定位完成后补发: 静默是"开窗-定位-上报-关窗",
                   窗口刚拉起时 MQTT 还没连上(10~13s), 所以要等建链再发。
                   工作态由周期定时器自己发(见 cx_gnss_report_location), 这里再发
                   就成了一个周期两包 —— 所以工作态只刷新坐标, 不补发。 */
                if (cx_g_silent_flag)
                {
                    int w = 0;
                    while ((user_mqtt_clint_sta != USER_MQTT_CLINT_OK) && (w < 12))
                    {
                        qosa_task_sleep_sec(1);
                        w++;
                    }
                    mprintf("[GNSS] silent report: waited mqtt %ds sta=%d\r\n",
                            w, (int)user_mqtt_clint_sta);
                    SendMsg2MqttForIotGnssData();   /* 发布(未定位则降级 LBS 上报) */
                }
                g_gnss_fix_busy = 0;            /* 本轮捕获结束, 允许下一次按需捕获 */

                /* 本轮临时供电收尾: 静默态无论这条轨是"本次拉起的"还是"进静默时
                   因为有定位在跑而没断的", 都在这里统一回断, 否则会漏一档常供电。
                   录音在途 / 正在播报占轨时不断电, 由它们自己收尾。 */
                g_gnss_pwr_busy = 0;
                if (cx_g_silent_flag && !cx_nand_aud_is_recording() &&
                    !cx_tts_power_holding())
                {
                    cx_tts_invalidate();    /* 同一轨上的 codec 掉电, 就绪状态作废 */
                    cx_uwb_set_power(0);
                    mprintf("[GNSS] silent fix done(%d): 3V3 off, back to silent\r\n",
                            pwr_held);
                }
            }
            /* ★ 空闲轮询周期必须回到 5s(与 11.23 一致), 这是静默平均电流 2.4mA -> 4.5mA 的直接原因:
               本任务每醒一次, AP 就要从 LPM 被拉起来, 出一段 40~48mA 的几十毫秒脉冲;
               传感器定时器本身就 5s 醒一次, 两者错开半个周期时看到的"跳变"间隔约 2.5s。
               曾经改成 1s(想让请求当拍就处理), 跳变间隔被压到 ~1s, 平均电流直接翻倍,
               而 3s/5s 定位量化上报周期的问题早已由"先发缓存解、后台补寻星"解决, 不需要 1s 轮询。
               代价: 定位请求最多晚 5s 开始 —— 静默窗口 90s、工作态上报只发缓存解, 都无影响。 */
            qosa_task_sleep_sec(5);
            continue;
        }

        /* 连续定位模式(工作态): GNSS 常开, 周期性打印定位结果用于调测 */
        if (!g_gnss_started) {
            /* 3V3 可能刚由静默恢复, 芯片掉过电: 先 stop 复位驱动状态再 start */
            (void)qcm_gnss_stop();
            qosa_task_sleep_ms(50);
            if (qcm_gnss_start() == QCM_GNSS_ERR_OK) {
                g_gnss_started = 1;
                mprintf("[GNSS] continuous mode: start ok\r\n");
            } else {
                mprintf("[GNSS] continuous mode: start fail, retry\r\n");
            }
        }
        qosa_task_sleep_sec(2);
        log_cnt++;
        if ((log_cnt % 15) == 0)  /* 每30秒打印一次定位结果用于调测 */
        {
            if (qcm_gnss_get_location(&loc) == QCM_GNSS_ERR_OK)
            {
                char lat_str[32] = {0};
                char lon_str[32] = {0};
                char alt_str[32] = {0};
                /* 该平台 printf 不支持 %f, 用 SDK 工具转字符串 */
                qosa_utils_double_to_str_with_precision(loc.latitude,  (qosa_uint8_t *)lat_str, sizeof(lat_str) - 1, 6);
                qosa_utils_double_to_str_with_precision(loc.longitude, (qosa_uint8_t *)lon_str, sizeof(lon_str) - 1, 6);
                qosa_utils_double_to_str_with_precision((double)loc.altitude, (qosa_uint8_t *)alt_str, sizeof(alt_str) - 1, 1);
                /* cardinal 为 '\0' 时 %c 会截断整行, 补 '-' 保证日志完整 */
                mprintf("[GNSS] loc valid=%d lat=%s%c lon=%s%c sv=%d alt=%s\r\n",
                        loc.valid,
                        lat_str, loc.latitude_cardinal  ? loc.latitude_cardinal  : '-',
                        lon_str,  loc.longitude_cardinal ? loc.longitude_cardinal : '-',
                        loc.satellites_tracked, alt_str);
            }
        }
    }
}

void cx_builtin_gnss_init(void)
{
    qosa_int32_t err;

    if (g_cx_builtin_gnss_task != QOSA_NULL)
    {
        return;
    }

    err = qosa_task_create(&g_cx_builtin_gnss_task,
                           CX_BUILTIN_GNSS_TASK_STACK_SIZE,
                           CX_BUILTIN_GNSS_TASK_PRIO,
                           "builtin_gnss",
                           cx_builtin_gnss_task,
                           QOSA_NULL);
    if (err != QOSA_OK)
    {
        mprintf("[GNSS] builtin gnss task create fail err=%d\r\n", err);
    }
}

