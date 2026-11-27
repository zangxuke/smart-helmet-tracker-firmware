#ifndef __CX_DATACALL_H__
#define __CX_DATACALL_H__

#include "cx_system.h"

typedef struct
{
    qosa_uint8_t  creg;            //网络状态
    qosa_uint8_t  cgreg;            //GPRS状态
    qosa_uint8_t  csq;            //信号强度
    qosa_uint32_t  bvol;            //模块电压
    qosa_uint32_t  rawvol;            //模块电压
    qosa_uint32_t mvol;        //电压百分比
    float v;
} Module_Data_T;

#define ADC_FILTER_WIN_NUM 5

#define CX_SIM_IDX          0
#define CX_PROFILE_IDX      1
extern int g_network_status;
extern Module_Data_T module_data;        //模块内部信息合集
extern uint8_t g_cx_charging_state;      //充放电状态: 0=未充电 1=充电中
extern int cx_5v_in_charging(void);      //读 5V_IN(pin81) 实时充电状态: 1=充电中 0=未充电
extern qosa_int32_t GetModuleData(void);

/* 电量模拟测试: >=0 时 GetModuleData() 用该值覆盖 mvol (供 LED/TTS 分档测试), -1 关闭 */
extern int bat_test_mvol;


extern int cx_datacall_register(char *ip);

#endif
