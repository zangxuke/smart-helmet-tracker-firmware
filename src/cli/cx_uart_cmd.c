/*===========================================================================
 * include files
 ===========================================================================*/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "qosa_sys.h"
#include "qosa_log.h"
#include "qosa_uart.h"
#include "qosa_gpio.h"
#include "qosa_sim.h"
#include "qosa_network.h"
#include "qosa_power.h"
#include "qosa_lpm.h"

#include "cx_system.h"
#include "cx_main.h"
#include "cx_uart.h"
#include "cx_auto_config.h"
#include "cx_flash.h"
#include "cx_uart_cmd.h"
#include "cx_quence_msg.h"
#include "cx_ntrip_task.h"
#include "cx_ql_https_ntrip.h"
#include "cx_nand_audio.h"
#include "cx_datacall.h"
#include "cx_gpio.h"
#include "cx_gps.h"
#include "cx_led_task.h"
#include "cx_uwb_control.h"
#include "qosa_iic.h"
#include "cx_board_audio_pins.h"
#include "cx_tts.h"
#include "cx_protocol_json.h"


static void cx_get_str_use(qosa_uint8_t* ipstr, qosa_uint8_t* buf)
{
    while (*buf != 0x20)
    {
        if(*buf == 0)
            break;
        buf++;
    }
    while (*buf == 0x20)buf++;
    //buf++;
    strcpy((char*)ipstr, (char*)buf);
}

static void cx_set_str_return(qosa_uint8_t* mybuf, int len)
{
    int i;
    for(i = 0; i < len; i++)
    {
        if(mybuf[i] == '\r' || mybuf[i] == '\n')
        {
            mybuf[i] = '\0';
        }
    }
}

#define MYBUFFER_LEN    256

/* 【Flash 余量紧张】串口测试命令总开关: $$nandtest/$$bat/$$led/$$net/$$rec/$$recstop
   已于 2026-10-26 验证通过, 默认关闭以节省 Flash; 需复测时改为 1 即可恢复。
   注意: 关闭 $$rec/$$recstop 仅移除串口测试入口, 按键触发的录音功能不受影响 */
#define CX_CMD_TEST_ENABLE 1

/**
 * @brief UART 命令解析函数
 * 
 * 该函数负责解析通过 UART 接收到的各种配置命令，支持查询和设置多种系统参数。
 * 命令格式以 "$$" 开头，支持查询（命令后加"?"）和设置两种操作。
 * 支持的命令包括：
 *   - 序列号 (SN) 查询和设置
 *   - APN 配置查询和设置
 *   - TF 卡保存和同步控制
 *   - MQTT 服务器配置
 *   - NTRIP 差分配置
 *   - SDK RTK 配置
 *   - RTK 工作模式设置
 *   - GNSS 命令发送
 *   - EPI 模式配置
 *   - 串口波特率设置
 *   - NMEA 透传设置
 *   - 数据上传间隔设置
 *   - 打印输出控制
 *   - UWB(V7) 模块调试 ($$setuwbcmd / $$setuwbreset / $$setuwben)
 *   - ES8311 增益实时调节 ($$es8311 / $$es8311?)
 * 
 * @param r_data [in] 接收到的原始数据缓冲区指针
 * @param read_len [in] 接收到的数据长度，必须大于 0 才会处理
 * @param index [in] UART 端口索引，用于指定响应输出的串口通道
 * 
 * @return 无返回值，处理结果通过 cmdprintf 输出到指定串口
 */
void cx_uart_cmd_parse(char *r_data, int read_len,int index)
{
    if (read_len > 0) 
    {
        qosa_uint8_t* p;
        qosa_uint8_t mybuf[MYBUFFER_LEN];
        
        /* 查询序列号命令 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setsn?");
        if (p != NULL)
        {
            cmdprintf(index,"+SN:%s\r\n", (qosa_uint8_t*)systemset.SN);
            return;
        }

#if CX_CMD_TEST_ENABLE
        /* 手动重新挂载按键唤醒 pad: $$keyreinit, 用于验证"重新 init 能否恢复中断" */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$keyreinit");
        if (p != NULL)
        {
            cx_key_wakeup_pin_mount();
            cmdprintf(index, "+keyreinit deinit=%d,%d,%d init=%d,%d,%d\r\n",
                      (int)cx_key_lpm_dbg[0], (int)cx_key_lpm_dbg[1], (int)cx_key_lpm_dbg[2],
                      (int)cx_key_lpm_dbg[3], (int)cx_key_lpm_dbg[4], (int)cx_key_lpm_dbg[5]);
            return;
        }

        /* 唤醒按键诊断: $$keydbg 打印 pad 注册返回值 / 中断命中计数 / 当前电平 /
           静默标志 / USB 状态 / 主任务是否创建, 用于区分"没进中断"和"没进播报" */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$keydbg");
        if (p != NULL)
        {
            qosa_lpm_wakeup_pin_level_e sos_lvl = QOSA_LPM_LEVEL_HIGH;
            qosa_lpm_wakeup_pin_level_e rep_lvl = QOSA_LPM_LEVEL_HIGH;
            qosa_lpm_wakeup_pin_level_e aud_lvl = QOSA_LPM_LEVEL_HIGH;
            qosa_boot_cause_e boot_cause = QOSA_BOOT_CAUSE_UNKNOWN;

            qosa_lpm_wakeup_pin_get_level(EC800Z_SOS, &sos_lvl);
            qosa_lpm_wakeup_pin_get_level(GPIO_REPLAY, &rep_lvl);
            qosa_lpm_wakeup_pin_get_level(EC800M_AUD_ONOFF, &aud_lvl);
            qosa_power_get_boot_cause(&boot_cause);
            cmdprintf(index,
                      "+keydbg boot=%d deinit=%d,%d,%d init=%d,%d,%d hit=%lu,%lu,%lu\r\n",
                      (int)boot_cause,
                      (int)cx_key_lpm_dbg[0], (int)cx_key_lpm_dbg[1], (int)cx_key_lpm_dbg[2],
                      (int)cx_key_lpm_dbg[3], (int)cx_key_lpm_dbg[4], (int)cx_key_lpm_dbg[5],
                      (unsigned long)cx_pad_hit[0], (unsigned long)cx_pad_hit[1],
                      (unsigned long)cx_pad_hit[2]);
            cmdprintf(index,
                      "+keydbg lvl sos=%d rep=%d aud=%d silent=%lu usb=%d maintask=%d\r\n",
                      (int)sos_lvl, (int)rep_lvl, (int)aud_lvl,
                      (unsigned long)cx_g_silent_flag, (int)g_cx_usb_connect,
                      (cx_main_task_handle != QOSA_NULL) ? 1 : 0);
            return;
        }
#endif

#if CX_CMD_TEST_ENABLE
        /* NAND 录音区读写自检 (擦 block1 -> 写 pattern -> 读回校验) */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$nandtest");
        if (p != NULL)
        {
            cmdprintf(index,"+nandtest start\r\n");
            cx_nand_aud_selftest();
            cmdprintf(index,"+nandtest end\r\n");
            return;
        }
#endif

#if CX_CMD_TEST_ENABLE
        /* 电量模拟测试: $$bat <0-100> 强制电量百分比 (TTS播报+LED分档),
           $$bat? 查询当前模拟值 (-1=未启用), $$bat off 恢复真实 ADC */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$bat");
        if (p != NULL)
        {
            int v;
            if (strstr((const char*)p, "$$bat?") != NULL)
            {
                cmdprintf(index,"+bat:%d\r\n", bat_test_mvol);
                return;
            }
            if (strstr((const char*)p, "off") != NULL)
            {
                bat_test_mvol = -1;
                cmdprintf(index,"+bat off, real adc restored\r\n");
                return;
            }
            memset(mybuf, 0, sizeof(mybuf));
            cx_get_str_use(mybuf, p);
            cx_set_str_return(mybuf, sizeof(mybuf));
            if (sscanf((const char*)mybuf, "%d", &v) == 1 && v >= 0 && v <= 100)
            {
                bat_test_mvol = v;
                GetModuleData();    /* 立即刷新 mvol, LED 任务直读该值 */
                cmdprintf(index,"+bat set %d\r\n", v);
            }
            else
            {
                cmdprintf(index,"+bat usage: $$bat <0-100> | $$bat? | $$bat off\r\n");
            }
            return;
        }
#endif

#if CX_CMD_TEST_ENABLE
        /* LED 手动测试: $$led <g> <r> (0/1) 直接写引脚电平 (绿灯GPIO6/红灯GPIO16).
           下发前先清 LED 任务全部标志, 防止搜网/发送指示继续刷灯覆盖手动设置;
           注意: 后续网络状态变化会重新置位搜网标志, 绿灯可能恢复闪烁 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$led");
        if (p != NULL)
        {
            int g, r;
            cx_set_led_status(CX_LED_SEARCH_NET_FLAG, 0);
            cx_set_led_status(CX_LED_SEND_DATA_NET_FLAG, 0);
            cx_set_led_status(CX_LED_BAT_PLAY_FLAG, 0);
            cx_set_led_status(CX_LED_LOWPOWER_FLAG, 0);
            /* 等 LED 任务退出闪烁循环(节拍200ms), 避免其收尾的 cx_led_all_off()
               覆盖下面的手动电平 */
            qosa_task_sleep_ms(300);
            memset(mybuf, 0, sizeof(mybuf));
            cx_get_str_use(mybuf, p);
            cx_set_str_return(mybuf, sizeof(mybuf));
            if (sscanf((const char*)mybuf, "%d %d", &g, &r) == 2
                && g >= 0 && g <= 1 && r >= 0 && r <= 1)
            {
                cx_work_led_set(g, r);
                cmdprintf(index,"+led g=%d r=%d (green=GPIO26, red=GPIO25)\r\n", g, r);
            }
            else
            {
                cmdprintf(index,"+led usage: $$led <0|1> <0|1>  e.g. $$led 1 0\r\n");
            }
            return;
        }
#endif

#if CX_CMD_TEST_ENABLE
        /* 网络诊断: $$net 打印 SIM 状态 / CS+PS 注册状态 / RAT / 信号,
           定位"绿灯常闪=注网失败"卡在哪一步 (与 cx_datacall_register 的
           wait_attached 阻塞对应: PS 非 1/5 即未注册成功) */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$net");
        if (p != NULL)
        {
            qosa_sim_status_e sim_st = QOSA_SIM_STATUS_UNKNOWN;
            qosa_uint8_t cs = 0, ps = 0;
            qosa_nw_scell_info_t scell = {0};
            const char *sim_str = "OTHER";

            qosa_sim_read_status(0, &sim_st);
            switch (sim_st)
            {
                case QOSA_SIM_STATUS_READY:        sim_str = "READY"; break;
                case QOSA_SIM_STATUS_SIM_PIN:      sim_str = "NEED_PIN"; break;
                case QOSA_SIM_STATUS_SIM_PUK:      sim_str = "NEED_PUK"; break;
                case QOSA_SIM_STATUS_NOT_INSERTED: sim_str = "NOT_INSERTED"; break;
                case QOSA_SIM_STATUS_BUSY:         sim_str = "BUSY"; break;
                case QOSA_SIM_STATUS_BLOCKED:      sim_str = "BLOCKED"; break;
                default:                           sim_str = "OTHER"; break;
            }

            qosa_nw_get_reg_status(0, &cs, &ps);
            cmdprintf(index,"+net SIM:%s(%d) CS:%d PS:%d RAT:%d\r\n",
                      sim_str, (int)sim_st, cs, ps, (int)qosa_nw_get_current_rat(0));
            /* 注册状态图例: 0=未注册 1=本地网 2=搜网中 3=被拒绝 4=未知 5=漫游
               PS=1 或 5 才算注网成功; PS=2 一直在搜(查天线/信号/频段); PS=3 被拒(查卡) */
            cmdprintf(index,"  reg: 0=no 1=home 2=searching 3=denied 4=unknown 5=roam\r\n");

            if (qosa_nw_get_scell_info(0, &scell) == QOSA_NW_ERR_OK)
            {
                /* rssi/rsrp 单位 dBm*100, 仅 LTE 服务小区时有效 */
                cmdprintf(index,"  scell act:%d rssi:%d rsrp:%d\r\n",
                          (int)scell.act, scell.lte.rssi, scell.lte.rsrp);
            }
            else
            {
                cmdprintf(index,"  scell: none (no serving cell, 查天线/信号)\r\n");
            }
            return;
        }
#endif

#if CX_CMD_TEST_ENABLE
        /* 停止录音: 必须先于 $$rec 匹配 ($$recstop 含 $$rec 前缀) */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$recstop");
        if (p != NULL)
        {
            if (!cx_nand_aud_is_recording())
            {
                cmdprintf(index,"+rec not running\r\n");
                return;
            }
            /* 必须直接调用 (同 cx_key_task 按键停止路径): 录音期间 cx_audio_task
               阻塞在 start_record 轮询循环里, 无法消费投递到其队列的
               MSG_IOT_TASK_STOP_RECORD, 走 SendMsg2AudioForStopRecord 会导致
               停止消息永久滞留 (实测 $$recstop 返回 ok 但录音不停)。
               stop_record 仅置 stop_req 标志, 非阻塞, 录音任务 100ms 内感知收尾 */
            cx_nand_aud_stop_record();
            cmdprintf(index,"+recstop ok\r\n");
            return;
        }

        /* 开启录音 (仅投递消息到 cx_audio_task, 串口任务不做耗时操作):
           最长 60 秒自动停止, 停止后自动触发 MQTT 上传 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$rec");
        if (p != NULL)
        {
            if (cx_nand_aud_is_recording())
            {
                cmdprintf(index,"+rec already running\r\n");
                return;
            }
            SendMsg2AudioForStartRecord();
            cmdprintf(index,"+rec start ok\r\n");
            return;
        }
#endif

        /* 设置序列号命令，长度必须大于 5 字节，设置成功后保存并重启 MQTT 连接 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setsn");
        if (p != NULL)
        {
            memset(mybuf, 0, sizeof(mybuf));
            cx_get_str_use(mybuf, p);
            cx_set_str_return(mybuf,MYBUFFER_LEN);
            if(strlen((const char *)mybuf) > 5)
            {
                cx_read_flash_params(&systemset);
                if(strcmp((char*)systemset.SN, (char*)mybuf) != 0)
                {
                    memset(systemset.SN, 0, 16);
                    memcpy(systemset.SN, mybuf, 16);
                    systemset.snuser = 1;
                    cx_save_flash_params(&systemset);
                    SendMsg2MainForMqttStart();
                }
            }else
            {
                cmdprintf(index,"SN len must more than 5 byte\r\n");
            }
            cmdprintf(index,"+SN:%s\r\n", (qosa_uint8_t*)systemset.SN);
            return;
        }

        /* 重启设备命令: 先回显响应并等待串口发送完成, 再执行整机复位
           QOSA_RESET_NORMAL 会先注销网络并等待 Flash 操作完成, 避免参数丢失 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setreset");
        if (p != NULL)
        {
            cmdprintf(index,"+$$setreset,reboot\r\n");
            qosa_task_sleep_ms(500);
            qosa_power_reset(QOSA_RESET_NORMAL);
            return;
        }

        /* 查询 APN 配置命令 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setapn?");
        if (p != NULL)
        {
            cmdprintf(index,"+APN:%s\r\n", (qosa_uint8_t*)systemset.apn);
            return;
        }
        /* 设置 APN 配置命令，保存到 Flash */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setapn");
        if (p != NULL)
        {
            memset(mybuf, 0, sizeof(mybuf));
            cx_get_str_use(mybuf, p);
            cx_set_str_return(mybuf,sizeof(mybuf));
            
            if(strlen((const char *)mybuf) > 0)
            {
                if(strcmp(systemset.apn, (char*)mybuf) != 0)
                {
                    memset(systemset.apn, 0, 32);
                    memcpy(systemset.apn, mybuf, 32);
                    cx_save_flash_params(&systemset);
                    //SendMsgMqttForMainSave(1);
                }
            }
            cmdprintf(index,"+APN\r\n");
            return;
        }


        /* 触发 TF 卡格式化命令，需要验证密码"5a5b" */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$settfformat");
        if (p != NULL)
        {
            memset(mybuf, 0, sizeof(mybuf));
            cx_get_str_use(mybuf, p);
            cx_set_str_return(mybuf,sizeof(mybuf));
            
            if(strlen((const char *)mybuf) > 0)
            {
                if(strcmp("5a5b", (char*)mybuf) == 0)
                {
                    SendMsgTFFormat();
                }
            }
            cmdprintf(index,"+$$settfformat\r\n");
            return;
        }

        /* 设置 MQTT 服务器参数，格式：IP，端口，用户名，密码 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setmqttip");
        if (p != NULL)
        {
            int port;
            memset(mybuf, 0, sizeof(mybuf));
            cx_get_str_use(mybuf, p);
            cx_set_str_return(mybuf,sizeof(mybuf));
            
            if(strlen((const char *)mybuf) > 0)
            {
                sscanf((const char*)mybuf, "%[^,],", systemset.wf_mqtt_ip);
                sscanf((const char*)mybuf, "%*[^,],%d,", &port);
                sscanf((const char*)mybuf, "%*[^,],%*[^,],%[^,],", systemset.wf_mqtt_user);
                sscanf((const char*)mybuf, "%*[^,],%*[^,],%*[^,],%[^,]", systemset.wf_mqtt_pwd);
                systemset.wf_mqtt_port = port;
                systemset.mqtt_static_addr = 1;
                cx_save_flash_params(&systemset);
            }
            cmdprintf(index,"+$$setmqttip\r\n");
            cmdprintf(index,"%s,%d,%s,%s\r\n",
                systemset.wf_mqtt_ip,
                systemset.wf_mqtt_port,
                systemset.wf_mqtt_user,
                systemset.wf_mqtt_pwd);
            //SendMsgMqttForMainSave(1);
            return;
        }
       
        /* 查询 NTRIP 差分服务器配置 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setntrip?");
        if (p != NULL)
        {
            cmdprintf(index,"%s,%d,%s,%s,%s\r\n",
                systemset.ntrip_ip,
                systemset.ntrip_port,
                systemset.ntrip_name,
                systemset.ntrip_pwd,
                systemset.ntrip_mount);
            return;
        }
        /* 设置 NTRIP 差分服务器配置，格式：IP，端口，用户名，密码，挂载点 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setntrip");
        if (p != NULL)
        {
            int port;
            memset(mybuf, 0, sizeof(mybuf));
            cx_get_str_use(mybuf, p);
            cx_set_str_return(mybuf,sizeof(mybuf));
            
            if(strlen((const char *)mybuf) > 0)
            {
                sscanf((const char*)mybuf, "%[^,],", systemset.ntrip_ip);
                sscanf((const char*)mybuf, "%*[^,],%d,", &port);
                sscanf((const char*)mybuf, "%*[^,],%*[^,],%[^,],", systemset.ntrip_name);
                sscanf((const char*)mybuf, "%*[^,],%*[^,],%*[^,],%[^,]", systemset.ntrip_pwd);
                sscanf((const char*)mybuf, "%*[^,],%*[^,],%*[^,],%*[^,],%[^,]", systemset.ntrip_mount);
                systemset.ntrip_port = port;
                cx_save_flash_params(&systemset);
            }
            cmdprintf(index,"+$$setntrip(ip,port,user,pwd,mount)\r\n");
            cmdprintf(index,"%s,%d,%s,%s,%s\r\n",
                systemset.ntrip_ip,
                systemset.ntrip_port,
                systemset.ntrip_name,
                systemset.ntrip_pwd,
                systemset.ntrip_mount);
            //SendMsgMqttForMainSave(1);
            return;
        }


        /* 查询 RTK 工作模式：0-普通；1-NTRIP；2-SDK；3-HTTPS NTRIP */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setrtkmode?");
        if (p != NULL)
        {
            cmdprintf(index,"+$$setrtkmode:%d (0:normal;1:ntrip;2:sdk;3:https ntrip)\r\n",systemset.rtk_mode);
            return;
        }

        /* 设置 RTK 工作模式，并根据模式显示相应配置信息 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setrtkmode");
        if (p != NULL)
        {
            memset(mybuf, 0, sizeof(mybuf));
            cx_get_str_use(mybuf, p);
            cx_set_str_return(mybuf,sizeof(mybuf));

            if(strlen((const char *)mybuf) > 0)
            {
                if(strcmp("1", (char*)mybuf) == 0)
                {
                    systemset.rtk_mode = 1;
                }else if(strcmp("2", (char*)mybuf) == 0)
                {
                    systemset.rtk_mode = 2;
                }else if(strcmp("3", (char*)mybuf) == 0)
                {
                    systemset.rtk_mode = 3;
                }else
                {
                    systemset.rtk_mode = 0;
                }
            }
            cmdprintf(index,"+$$setrtkmode:%d(0:normal;1:ntrip;2:sdk;3:https ntrip)\r\n",systemset.rtk_mode);
            if(systemset.rtk_mode == 1)
            {
                cmdprintf(index,"ntrip:%s,%d,%s,%s,%s\r\n",
                systemset.ntrip_ip,
                systemset.ntrip_port,
                systemset.ntrip_name,
                systemset.ntrip_pwd,
                systemset.ntrip_mount);
                cmdprintf(index,"%s\r\n",
                    ntrip_init_flag ? "connect":"init");
                
            }else if(systemset.rtk_mode == 2)
            {
                cmdprintf(index,"%s\r\n",
                    ql_sdk_init_flag ? "connect":"init");
            }else if(systemset.rtk_mode == 3)
            {
                cmdprintf(index,"ntrip:%s,%d,%s,%s,%s\r\n",
                cx_g_ntrip_info.ip,
                cx_g_ntrip_info.port,
                cx_g_ntrip_info.name,
                cx_g_ntrip_info.password,
                cx_g_ntrip_info.mount);
                cmdprintf(index,"%s\r\n",
                    ntrip_init_flag ? "connect":"init");
            }
            
            cx_save_flash_params(&systemset);
            return;
        }



        /* 查询 UART1 端口波特率配置 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setLteCom1Br?");
        if (p != NULL)
        {
            cmdprintf(index,"+$$setLteCom1Br:%d \r\n",systemset.com1_bitrate);
            return;
        }

        /* 设置 UART1 端口波特率，保存到 Flash 并立即生效 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setLteCom1Br");
        if (p != NULL)
        {
            int bitrate;
            memset(mybuf, 0, sizeof(mybuf));
            cx_get_str_use(mybuf, p);
            cx_set_str_return(mybuf,sizeof(mybuf));
            if(strlen((const char *)mybuf) > 0)
            {
                sscanf((const char*)mybuf, "%d,", &bitrate);

                if(systemset.com1_bitrate != bitrate)
                {
                    systemset.com1_bitrate = bitrate;
                    cx_save_flash_params(&systemset);
                }
                cx_uart_br_config(CX_UART1_PORT,bitrate);
            }
            cmdprintf(index,"+$$setLteCom1Br:%d\r\n",
                systemset.com1_bitrate);

            return;
        }
        /* 设置 UART2 端口波特率，保存到 Flash 并立即生效 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setLteCom2Br");
        if (p != NULL)
        {
            int bitrate;
            memset(mybuf, 0, sizeof(mybuf));
            cx_get_str_use(mybuf, p);
            cx_set_str_return(mybuf,sizeof(mybuf));
            if(strlen((const char *)mybuf) > 0)
            {
                sscanf((const char*)mybuf, "%d,", &bitrate);

                if(systemset.com2_bitrate != bitrate)
                {
                    systemset.com2_bitrate = bitrate;
                    cx_save_flash_params(&systemset);
                }
                cx_uart_br_config(CX_UART2_PORT,bitrate);
            }
            cmdprintf(index,"+$$setLteCom2Br:%d\r\n",
                systemset.com2_bitrate);

            return;
        }
        /* 查询 UART2 端口波特率配置 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setLteCom2Br?");
        if (p != NULL)
        {
            cmdprintf(index,"+$$setLteCom2Br:%d \r\n",systemset.com2_bitrate);
            return;
        }

        /* 查询 UART3(RS232) 端口波特率配置 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setRs232Br?");
        if (p != NULL)
        {
            cmdprintf(index,"+$$setRs232Br:%d \r\n",systemset.com3_bitrate);
            return;
        }

        /* 设置 UART3(RS232) 端口波特率，保存到 Flash 并立即生效 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setRs232Br");
        if (p != NULL)
        {
            int bitrate;
            memset(mybuf, 0, sizeof(mybuf));
            cx_get_str_use(mybuf, p);
            cx_set_str_return(mybuf,sizeof(mybuf));
            if(strlen((const char *)mybuf) > 0)
            {
                sscanf((const char*)mybuf, "%d,", &bitrate);

                if(systemset.com3_bitrate != bitrate)
                {
                    systemset.com3_bitrate = bitrate;
                    cx_save_flash_params(&systemset);
                }
                cx_uart_br_config(CX_UART3_PORT,bitrate);
            }
            cmdprintf(index,"+$$setRs232Br:%d\r\n",
                systemset.com3_bitrate);

            return;
        }
        

        /* 设置数据上传时间间隔（秒），保存到 Flash 并重新启动定时器 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setInterval");
        if (p != NULL)
        {
            int interval;
            memset(mybuf, 0, sizeof(mybuf));
            cx_get_str_use(mybuf, p);
            cx_set_str_return(mybuf,sizeof(mybuf));
            if(strlen((const char *)mybuf) > 0)
            {
                sscanf((const char*)mybuf, "%d,", &interval);

                if(systemset.Interval != interval)
                {
                    systemset.Interval = interval ? interval : 1;
                    cx_main_timer_restart();
                    cx_save_flash_params(&systemset);
                }
            }
            cmdprintf(index,"+$$setInterval:%d\r\n",
                systemset.Interval);
            return;
        }

        /* 查询芯片 ID 命令 (注意: 必须先于 $$setchipid 匹配) */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setchipid?");
        if (p != NULL)
        {
            cmdprintf(index,"+$$setchipid:%d\r\n", systemset.chip_id);
            return;
        }

        /* 设置芯片 ID 命令，格式：$$setchipid <value>，保存到 Flash */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setchipid");
        if (p != NULL)
        {
            int chip_id;
            memset(mybuf, 0, sizeof(mybuf));
            cx_get_str_use(mybuf, p);
            cx_set_str_return(mybuf,sizeof(mybuf));
            if(strlen((const char *)mybuf) > 0)
            {
                sscanf((const char*)mybuf, "%d", &chip_id);
                if(systemset.chip_id != (qosa_uint32_t)chip_id)
                {
                    systemset.chip_id = chip_id;
                    cx_save_flash_params(&systemset);
                }
            }
            cmdprintf(index,"+$$setchipid:%d\r\n", systemset.chip_id);
            return;
        }

        /* 设置调试打印输出禁用标志，1 为禁用，0 为使能 */
        // p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setmprintdis");
        // if (p != NULL)
        // {
        //     int mprint_disable;
        //     memset(mybuf, 0, sizeof(mybuf));
        //     cx_get_str_use(mybuf, p);
        //     cx_set_str_return(mybuf,sizeof(mybuf));
        //     if(strlen((const char *)mybuf) > 0)
        //     {
        //         sscanf((const char*)mybuf, "%d,", &mprint_disable);
        //         if(systemset.mprint_disable != mprint_disable)
        //         {
        //             systemset.mprint_disable = mprint_disable ? 1 : 0;
        //             cx_save_flash_params(&systemset);
        //         }
        //     }
        //     cmdprintf(index,"+$$setmprintdis:%d\r\n",
        //         systemset.mprint_disable);
        //     return;
        // }

        /* UWB(V7) 调试: 向模块透传一条文本命令, 格式: $$setuwbcmd VER */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setuwbcmd");
        if (p != NULL)
        {
            memset(mybuf, 0, sizeof(mybuf));
            cx_get_str_use(mybuf, p);
            cx_set_str_return(mybuf,sizeof(mybuf));
            if(strlen((const char *)mybuf) > 0)
            {
                if(strlen((const char *)mybuf) < MYBUFFER_LEN - 3)
                    strcat((char*)mybuf, "\r\n");   /* 保证模块收到完整命令行 */
                qosa_uart_write(EXT_UART_PORT, mybuf, strlen((const char*)mybuf));
                cmdprintf(index,"+$$setuwbcmd:%s\r\n",mybuf);
            }
            else
            {
                cmdprintf(index,"+$$setuwbcmd,none\r\n");
            }
            return;
        }

        /* UWB(V7) 调试: 请求 UWB 任务对模块断电重启并重新初始化(非阻塞)
           注意: 需 systemset.uwb_en=1 才会真正复位, 否则仅停止串口交互 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setuwbreset");
        if (p != NULL)
        {
            cx_uwb_request_reinit();
            cmdprintf(index,"+$$setuwbreset,uwb will reset,please hold on 3 second\r\n");
            return;
        }

        /* UWB(V7) 调试: 开关 UWB 功能, 格式: $$setuwben 1 / $$setuwben 0, 保存到 Flash 并立即生效 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$setuwben");
        if (p != NULL)
        {
            int value;
            memset(mybuf, 0, sizeof(mybuf));
            cx_get_str_use(mybuf, p);
            cx_set_str_return(mybuf,sizeof(mybuf));
            value = atoi((const char*)mybuf);
            if(systemset.uwb_en != (value ? 1 : 0))
            {
                systemset.uwb_en = value ? 1 : 0;
                cx_save_flash_params(&systemset);
                cx_uwb_request_reinit();
            }
            cmdprintf(index,"+$$setuwben:%d\r\n", systemset.uwb_en);
            return;
        }

        /* ES8311 增益实时调节: $$es8311? 查询三个增益寄存器当前值 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$es8311?");
        if (p != NULL)
        {
            qosa_uint8_t v_pga = 0, v_adc = 0, v_dac = 0;
            qosa_i2c_read(CX_BOARD_AUDIO_CODEC_I2C_PORT, CX_TTS_ES8311_I2C_ADDR, 0x16, &v_pga, 1);
            qosa_i2c_read(CX_BOARD_AUDIO_CODEC_I2C_PORT, CX_TTS_ES8311_I2C_ADDR, 0x17, &v_adc, 1);
            qosa_i2c_read(CX_BOARD_AUDIO_CODEC_I2C_PORT, CX_TTS_ES8311_I2C_ADDR, 0x32, &v_dac, 1);
            cmdprintf(index,"+es8311 pga(0x16)=0x%02X adc(0x17)=0x%02X dac(0x32)=0x%02X\r\n",
                      v_pga, v_adc, v_dac);
            return;
        }

        /* ES8311 增益实时调节: $$es8311 <reg> <val>, 数值支持 0x 前缀或十进制(%i 解析)
           常用增益寄存器: 0x16 MIC PGA(写 0x20|档, 档 0~7 每档 6dB),
                          0x17 ADC 数字音量(0~0xFF), 0x32 DAC 数字音量(0~0xFF)
           注意: 写入立即生效但掉电不保存(重启后按初始化表恢复);
                0x16 会在录音开流时被 systemset.aud_mic_gain 重新覆盖 */
        p = (qosa_uint8_t*)strstr((const char*)r_data, "$$es8311");
        if (p != NULL)
        {
            int reg, val;
            memset(mybuf, 0, sizeof(mybuf));
            cx_get_str_use(mybuf, p);
            cx_set_str_return(mybuf, sizeof(mybuf));
            if (sscanf((const char*)mybuf, "%i %i", &reg, &val) == 2
                && reg >= 0 && reg <= 0xFF && val >= 0 && val <= 0xFF)
            {
                qosa_uint8_t w = (qosa_uint8_t)val;
                qosa_uint8_t rb = 0;
                int wr_ret = (int)qosa_i2c_write(CX_BOARD_AUDIO_CODEC_I2C_PORT,
                        CX_TTS_ES8311_I2C_ADDR, (qosa_uint16_t)reg, &w, 1);
                qosa_i2c_read(CX_BOARD_AUDIO_CODEC_I2C_PORT,
                        CX_TTS_ES8311_I2C_ADDR, (qosa_uint16_t)reg, &rb, 1);
                cmdprintf(index,"+es8311 write 0x%02X=0x%02X ret=%d readback=0x%02X\r\n",
                          reg, val, wr_ret, rb);
            }
            else
            {
                cmdprintf(index,"+es8311 usage: $$es8311 <reg> <val> e.g. $$es8311 0x32 0xFF | $$es8311?\r\n");
            }
            return;
        }

        // uart pass
        /* 如果未匹配到任何命令，将原始数据转发给 GNSS 模块（串口透传功能） */
        cx_gnss1_send((unsigned char*)r_data,read_len);
    }
}


