/*===========================================================================
 * include files
 ===========================================================================*/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>



#include "qosa_sys.h"
#include "qosa_log.h"
#include "qosa_uart.h"
#include "qosa_gpio.h"
#include "qosa_def.h"


#include "cx_system.h"
#include "cx_uart.h"
#include "cx_gps.h"
#include "cx_uart_cmd.h"
#include "cx_quence_msg.h"
#include "cx_flash.h"
#include "cx_protocol_json.h"
#include "cx_bt_zdzt.h"
#include "qosa_pinctrl.h"
//#include "cx_acm0_uart.h"


/*===========================================================================
 *Definition
 ===========================================================================*/

#define CX_UART_RX_BUFF_SIZE                2048
#define CX_UART_TX_BUFF_SIZE                2048
#define MIN(a,b) ((a) < (b) ? (a) : (b))
#define USB_UART_SEND_MAX                   1024

#define CX_GNSS_LINE_BUF_SIZE               (CX_UART_RX_BUFF_SIZE + 129)

#define CX_MAIN_GNSS1_UART                  QOSA_USB_PORT_ACM0
#define CX_EC800G_AUX_UART                  QOSA_USB_PORT_ACM0

/*===========================================================================
 * Variate
 ===========================================================================*/

static char printk_buf[USB_UART_SEND_MAX + 8];


static void cx_uart_handle_rx(qosa_uart_port_number_e port, int cmd_index)
{
    static unsigned char rx_buf[CX_UART_RX_BUFF_SIZE + 1];
    int available = qosa_uart_read_available(port);
    int read_len = 0;

    if (available <= 0)
        return;

    read_len = qosa_uart_read(port, rx_buf, (unsigned int)MIN(available, CX_UART_RX_BUFF_SIZE));
    if (read_len <= 0)
        return;

    rx_buf[read_len] = '\0';
    cx_uart_cmd_parse((char *)rx_buf, read_len, cmd_index);
}

/*===========================================================================
 * Functions
 ===========================================================================*/
int mprintf(const char *fmt, ...)
{
    va_list args;
    int count;
    int len;

    // if(systemset.mprint_disable == 1)
    //     return 0;
    
    memset(printk_buf, 0, sizeof(printk_buf));
    va_start(args, fmt);
    count = vsnprintf(printk_buf, USB_UART_SEND_MAX, fmt, args);
    printk_buf[count]=0;
    len =  strlen(printk_buf);
    len = len > USB_UART_SEND_MAX ? USB_UART_SEND_MAX : len;
    qosa_uart_write(QOSA_USB_PORT_ACM0, (qosa_uint8_t *)printk_buf, len);
    va_end(args);
    return count;
}

/*===========================================================================
 * Functions
 ===========================================================================*/
int cmdprintf(int idx,const char *fmt, ...)
{
    va_list args;
    int count;
    int len;


    memset(printk_buf, 0, sizeof(printk_buf));
    va_start(args, fmt);
    count = vsnprintf(printk_buf, USB_UART_SEND_MAX, fmt, args);
    printk_buf[count]=0;
    len =  strlen(printk_buf);
    len = len > USB_UART_SEND_MAX ? USB_UART_SEND_MAX : len;
    if(idx == 0)
        qosa_uart_write(QOSA_USB_PORT_NMEA, (qosa_uint8_t *)printk_buf, len);
    else if(idx == 1)
        qosa_uart_write(CX_EC800G_AUX_UART, (qosa_uint8_t *)printk_buf, len);
        
    va_end(args);
    return count;
}

int cx_uart_log(const char *fmt, ...)
{
    va_list args;
    int count;
    int len;

    // if(systemset.mprint_disable == 1)
    //     return 0;
    
    memset(printk_buf, 0, sizeof(printk_buf));
    va_start(args, fmt);
    count = vsnprintf(printk_buf, USB_UART_SEND_MAX, fmt, args);
    printk_buf[count]=0;
    len =  strlen(printk_buf);
    len = len > USB_UART_SEND_MAX ? USB_UART_SEND_MAX : len;
    printk_buf[len] = '\r';
    printk_buf[len+1] = '\n';
    qosa_uart_write(QOSA_USB_PORT_NMEA, (qosa_uint8_t *)printk_buf, len+2);
    va_end(args);
    return count;
}


int printf(const char *fmt, ...)
{
    va_list args;
    int count;
    int len;

    memset(printk_buf, 0, sizeof(printk_buf));
    va_start(args, fmt);
    count = vsprintf(printk_buf, fmt, args);
    printk_buf[count]=0;
    len =  strlen(printk_buf);
    len = len > USB_UART_SEND_MAX ? USB_UART_SEND_MAX : len;
    printk_buf[len] = '\r';
    printk_buf[len+1] = '\n';
    qosa_uart_write(QOSA_USB_PORT_NMEA, (qosa_uint8_t *)printk_buf, len+2);
    va_end(args);
    return count;
}

void cx_gnss1_send(unsigned char *buffer,int len)
{
    qosa_uart_write(CX_MAIN_GNSS1_UART, (qosa_uint8_t *)buffer, len);
}

void cx_eg800z_aux_send(unsigned char *buffer,int len)
{
    qosa_uart_write(CX_EC800G_AUX_UART, (qosa_uint8_t *)buffer, len);
}




/*===========================================================================
 *  Static API Functions
 ===========================================================================*/
/**
 * @brief UART事件回调处理函数
 *
 * 该函数用于�?�理UART�?口的各�?�事件指示，包括接收数据、发送完成和发送缓冲区低水位等事件�?
 * 当事件发生时，会将事件信�?通过UART发送出去�?
 *
 * @param cb_param UART回调参数结构体指针，包含�?口号、事件ID和用户数�?等信�?
 */
static void gnss_uart_ind(qosa_uart_cb_param_t *cb_param)
{
    qosa_uart_port_number_e port = cb_param->port;
    qosa_uint32_t           event_id = cb_param->event_id;
    char                    data[128] = {0};
    qosa_snprintf(data, sizeof(data), "port=%d, event_id=%d, user_data=%s", port, event_id, (unsigned char *)cb_param->user_data);
    // 根据不同的UART事件类型进�?�相应�?�理
    if (cb_param->event_id & QOSA_UART_EVENT_RX_INDICATE)
    {
        static unsigned char gnss_rx_buf[CX_UART_RX_BUFF_SIZE];
        static qosa_uint32_t gnss_rx_pkt_cnt = 0;
        int available = qosa_uart_read_available(port);
        int read_len = 0;

        if (available <= 0)
        {
            mprintf("111[GNSS RX] port=%d event=0x%x available=%d\r\n", port, event_id, available);
            return;
        }

        read_len = qosa_uart_read(port, gnss_rx_buf, (unsigned int)MIN(available, CX_UART_RX_BUFF_SIZE));
        if (read_len <= 0)
        {
            mprintf("111[GNSS RX] port=%d event=0x%x read_len=%d (read fail)\r\n", port, event_id, read_len);
            return;
        }

        gnss_rx_buf[(read_len < CX_UART_RX_BUFF_SIZE) ? read_len : (CX_UART_RX_BUFF_SIZE - 1)] = '\0';
        gnss_rx_pkt_cnt++;

        if ((gnss_rx_pkt_cnt <= 3) || ((gnss_rx_pkt_cnt % 20) == 0))
        {
            mprintf("111[GNSS RX] port=%d event=0x%x pkt=%u read_len=%d read_str=%.96s\r\n",
                    port,
                    event_id,
                    gnss_rx_pkt_cnt,
                    read_len,
                    gnss_rx_buf);
        }

        GetrtkGpsLocation(gnss_rx_buf, read_len);

        // cx_mqtt_pub_sensor_data_update(gnss_rx_buf);

    }
    else if (cb_param->event_id & QOSA_UART_EVENT_TX_COMPLETE)
    {
        ;
    }
    else if (cb_param->event_id & QOSA_UART_EVENT_TX_LOW)
    {
        ;
    }
}

/*===========================================================================
 *  Static API Functions
 ===========================================================================*/
/**
 * @brief UART事件回调处理函数
 *
 * 该函数用于�?�理UART�?口的各�?�事件指示，包括接收数据、发送完成和发送缓冲区低水位等事件�?
 * 当事件发生时，会将事件信�?通过UART发送出去�?
 *
 * @param cb_param UART回调参数结构体指针，包含�?口号、事件ID和用户数�?等信�?
 */
static void ble_uart_ind(qosa_uart_cb_param_t *cb_param)
{
    qosa_uart_port_number_e port = cb_param->port;
    qosa_uint32_t           event_id = cb_param->event_id;
    char                    data[128] = {0};
    // mprintf("222[BLE UART] port=%d event=0x%x user_data=%s\r\n", port, event_id, (unsigned char *)cb_param->user_data);
    qosa_snprintf(data, sizeof(data), "port=%d, event_id=%d, user_data=%s", port, event_id, (unsigned char *)cb_param->user_data);
    // 根据不同的UART事件类型进�?�相应�?�理
    if (cb_param->event_id & QOSA_UART_EVENT_RX_INDICATE)
    {
        ble_uart_rx_callback(port, cb_param->user_data);
        ;
    }
    else if (cb_param->event_id & QOSA_UART_EVENT_TX_COMPLETE)
    {
        ;
    }
    else if (cb_param->event_id & QOSA_UART_EVENT_TX_LOW)
    {
        ;
    }
}

/*===========================================================================
 *  Static API Functions
 ===========================================================================*/
/**
 * @brief UART事件回调处理函数
 *
 * 该函数用于�?�理UART�?口的各�?�事件指示，包括接收数据、发送完成和发送缓冲区低水位等事件�?
 * 当事件发生时，会将事件信�?通过UART发送出去�?
 *
 * @param cb_param UART回调参数结构体指针，包含�?口号、事件ID和用户数�?等信�?
 */
static void ext_uart_ind(qosa_uart_cb_param_t *cb_param)
{
    qosa_uart_port_number_e port = cb_param->port;
    qosa_uint32_t           event_id = cb_param->event_id;
    char                    data[128] = {0};
    qosa_snprintf(data, sizeof(data), "port=%d, event_id=%d, user_data=%s", port, event_id, (unsigned char *)cb_param->user_data);
    // 根据不同的UART事件类型进�?�相应�?�理
    if (cb_param->event_id & QOSA_UART_EVENT_RX_INDICATE)
    {
        ;
    }
    else if (cb_param->event_id & QOSA_UART_EVENT_TX_COMPLETE)
    {
        ;
    }
    else if (cb_param->event_id & QOSA_UART_EVENT_TX_LOW)
    {
        ;
    }
}

static char wifi_r_data[WIFI_BUFFER_DATA_LEN + 10] = {0};
void bt_uart_rx_callback(void) {
    int read_len = 0;
    do{
        memset(wifi_r_data, 0, WIFI_BUFFER_DATA_LEN + 10);
        read_len = 0;
        read_len = qosa_uart_read(BLE_UART_PORT, (unsigned char *)wifi_r_data, WIFI_BUFFER_DATA_LEN);
        cx_bt_data_parse((uint8_t *)wifi_r_data, read_len);
    }while(read_len > 0);
}

void cx_uart_usb_notify_cb(qosa_uart_cb_param_t *cb_param)
{
    qosa_uart_port_number_e port = cb_param->port;
    if (cb_param->event_id & QOSA_UART_EVENT_RX_INDICATE)
    {
        /* USB ACM0: idx=1 (cmdprintf -> CX_EC800G_AUX_UART) */
        cx_uart_handle_rx(port, 1);
    }
}

static void cx_uart_nmea_notify_cb(qosa_uart_cb_param_t *cb_param)
{
    qosa_uart_port_number_e port = cb_param->port;

    if (cb_param->event_id & QOSA_UART_EVENT_RX_INDICATE)
    {
        /* USB NMEA: idx=0 (cmdprintf -> QOSA_USB_PORT_NMEA) */
        cx_uart_handle_rx(port, 0);
    }
}

void cx_uart_init(void)
{
    // int ret = 0;

    qosa_uart_status_monitor_t monitor = {0};

    qosa_uart_config_t usb_cfg = {0};
    usb_cfg.baudrate = QOSA_UART_BAUD_115200;
    usb_cfg.flow_ctrl = QOSA_FC_NONE;
    usb_cfg.data_bit = QOSA_UART_DATABIT_8;
    usb_cfg.stop_bit = QOSA_UART_STOP_1;
    usb_cfg.parity_bit = QOSA_UART_PARITY_NONE;

    qosa_uart_ioctl(QOSA_USB_PORT_ACM0, QOSA_UART_IOCTL_SET_DCB_CFG, (void *)&usb_cfg);
    
    monitor.callback = cx_uart_usb_notify_cb;
    monitor.event_mask = QOSA_UART_EVENT_RX_INDICATE | QOSA_UART_EVENT_TX_COMPLETE;
    monitor.user_data = "Hello, Uart!";
    qosa_uart_register_cb(QOSA_USB_PORT_ACM0, &monitor);

    /* 配置UART�?口引脚功�? */
    //qosa_pin_set_func(UNIR_UART1_TX_PIN,UNIR_UART1_PIN_FUNC);
    //qosa_pin_set_func(UNIR_UART1_RX_PIN,UNIR_UART1_PIN_FUNC);
    /* 打开UART�?�? */
    qosa_uart_open(QOSA_USB_PORT_ACM0);

    // NMEA UART
    qosa_uart_status_monitor_t monitor_nmea = {0};
    monitor_nmea.callback = cx_uart_nmea_notify_cb;
    monitor_nmea.event_mask = QOSA_UART_EVENT_RX_INDICATE | QOSA_UART_EVENT_TX_COMPLETE;
    monitor_nmea.user_data = "Hello, NMEA Uart!";
    qosa_uart_register_cb(QOSA_USB_PORT_NMEA, &monitor_nmea);
    qosa_uart_open(QOSA_USB_PORT_NMEA);

    // GNSS UART (外置 AT6558R, UART2/pin29,30)
    // 已切换为模组内置 GNSS(qcm_gnss API), 外置 UART2 GNSS 通路停用, 避免两个数据源同时写 gpsx
    (void)gnss_uart_ind; /* 保留回调实现, 切换回外置 GNSS 时移除本行并恢复下方 #if 0 块 */
#if 0
    qosa_uart_status_monitor_t monitor_gnss = {0};
    monitor_gnss.callback = gnss_uart_ind; /* 注册回调函数 */
    monitor_gnss.event_mask = QOSA_UART_EVENT_RX_INDICATE | QOSA_UART_EVENT_TX_COMPLETE;
    monitor_gnss.user_data = "Hello, GNSS Uart!";
    /* 注册UART事件回调 */
    qosa_uart_register_cb(GNSS_UART_PORT, &monitor_gnss);
    /* 配置UART通信参数：波特率、数�?位、停�?位、校验位、流�? */
    qosa_uart_config_t dcb_config_gnss = {0};
    dcb_config_gnss.baudrate = QOSA_UART_BAUD_9600;
    dcb_config_gnss.data_bit = QOSA_UART_DATABIT_8;
    dcb_config_gnss.flow_ctrl = QOSA_FC_NONE;
    dcb_config_gnss.parity_bit = QOSA_UART_PARITY_NONE;
    dcb_config_gnss.stop_bit = QOSA_UART_STOP_1;

    qosa_uart_ioctl(GNSS_UART_PORT, QOSA_UART_IOCTL_SET_DCB_CFG, (void *)&dcb_config_gnss);
    /* 配置UART�?口引脚功�? */
    qosa_pin_set_func(GNSS_UART2_TX_PIN,GNSS_UART2_PIN_FUNC);
    qosa_pin_set_func(GNSS_UART2_RX_PIN,GNSS_UART2_PIN_FUNC);
    /* 打开UART�?�? */
    qosa_uart_open(GNSS_UART_PORT);
#endif


    // BLE UART
    qosa_uart_status_monitor_t monitor_ble = {0};
    monitor_ble.callback = ble_uart_ind; /* 注册回调函数 */
    monitor_ble.event_mask = QOSA_UART_EVENT_RX_INDICATE | QOSA_UART_EVENT_TX_COMPLETE;
    monitor_ble.user_data = "Hello, BLE Uart!";
    /* 注册UART事件回调 */
    qosa_uart_register_cb(BLE_UART_PORT, &monitor_ble);
    /* 配置UART通信参数：波特率、数�?位、停�?位、校验位、流�? */
    qosa_uart_config_t dcb_config_ble = {0};
    dcb_config_ble.baudrate = QOSA_UART_BAUD_115200;
    dcb_config_ble.data_bit = QOSA_UART_DATABIT_8;
    dcb_config_ble.flow_ctrl = QOSA_FC_NONE;
    dcb_config_ble.parity_bit = QOSA_UART_PARITY_NONE;
    dcb_config_ble.stop_bit = QOSA_UART_STOP_1;

    qosa_uart_ioctl(BLE_UART_PORT, QOSA_UART_IOCTL_SET_DCB_CFG, (void *)&dcb_config_ble);
    /* 配置UART�?口引脚功�? */
    qosa_pin_set_func(BLE_UART0_TX_PIN,BLE_UART0_PIN_FUNC);
    qosa_pin_set_func(BLE_UART0_RX_PIN,BLE_UART0_PIN_FUNC);
    /* 打开UART�?�? */
    qosa_uart_open(BLE_UART_PORT);


    // EXT UART
    qosa_uart_status_monitor_t monitor_ext = {0};
    monitor_ext.callback = ext_uart_ind; /* 注册回调函数 */
    monitor_ext.event_mask = QOSA_UART_EVENT_RX_INDICATE | QOSA_UART_EVENT_TX_COMPLETE;
    monitor_ext.user_data = "Hello, EXT Uart!";
    /* 注册UART事件回调 */
    qosa_uart_register_cb(EXT_UART_PORT, &monitor_ext);
    /* 配置UART通信参数：波特率、数�?位、停�?位、校验位、流�? */
    qosa_uart_config_t dcb_config_ext = {0};
    dcb_config_ext.baudrate = QOSA_UART_BAUD_115200;
    dcb_config_ext.data_bit = QOSA_UART_DATABIT_8;
    dcb_config_ext.flow_ctrl = QOSA_FC_NONE;
    dcb_config_ext.parity_bit = QOSA_UART_PARITY_NONE;
    dcb_config_ext.stop_bit = QOSA_UART_STOP_1;

    qosa_uart_ioctl(EXT_UART_PORT, QOSA_UART_IOCTL_SET_DCB_CFG, (void *)&dcb_config_ext);
    /* 配置UART�?口引脚功�? */
    qosa_pin_set_func(EXT_UART1_TX_PIN,EXT_UART1_PIN_FUNC);
    qosa_pin_set_func(EXT_UART1_RX_PIN,EXT_UART1_PIN_FUNC);
    /* 打开UART�?�? */
    qosa_uart_open(EXT_UART_PORT);


    return ;
}

void cx_uart_br_config(int com,int br)
{
    int ret = 0;
    qosa_uart_config_t uart_cfg = {0};
    /***********************************************************
    Note start:
        1.If the BAUD rate is QOSA_UART_BAUD_AUTO,a string of 'at'should be sent at least once to identify the baud rate.
        2.Once the baud rate is identified, it cannot be changed unless restarted.
    ************************************************************/
    uart_cfg.baudrate = br;
    uart_cfg.flow_ctrl = QOSA_FC_NONE;
    uart_cfg.data_bit = QOSA_UART_DATABIT_8;
    uart_cfg.stop_bit = QOSA_UART_STOP_1;
    uart_cfg.parity_bit = QOSA_UART_PARITY_NONE;

    ret = qosa_uart_ioctl(com, QOSA_UART_IOCTL_SET_DCB_CFG, (void *)&uart_cfg);
    if (QOSA_UART_SUCCESS != ret)
    {
        mprintf("qosa_uart_ioctl SET_DCB_CFG fail\r\n");
    }

    mprintf("ret: 0x%x\r\n", ret);
}

void cx_uart_bitrate_check()
{
    int flag = 0;
    if((systemset.com1_bitrate < 9600) &&
        (systemset.com1_bitrate > QOSA_UART_BAUD_2000000))
    {
        systemset.com1_bitrate = 115200;
        flag = 1;
    }
    
    if((systemset.com2_bitrate < 9600) &&
        (systemset.com2_bitrate > QOSA_UART_BAUD_2000000))
    {
        systemset.com2_bitrate = 115200;
        flag = 1;
    }
    
    if((systemset.com3_bitrate < 9600) &&
        (systemset.com3_bitrate > QOSA_UART_BAUD_2000000))
    {
        systemset.com3_bitrate = 115200;
        flag = 1;
    }
    if(flag)
    {
        cx_save_flash_params(&systemset);
    }
}

void cx_uart_set_br(int uart_idx,int br) {
    qosa_uart_config_t dcb = {0};
	// ql_uart_get_dcbconfig(uart_idx, &dcb);
	mprintf("[%s][%d]baudrate:%d, data_bit:%d, stop_bit:%d, parity_bit:%d, flow_ctrl:%d \r\n", __func__, __LINE__, dcb.baudrate, dcb.data_bit, dcb.stop_bit, dcb.parity_bit, dcb.flow_ctrl);
	dcb.baudrate = br;
	// ql_uart_set_dcbconfig(uart_idx, &dcb);
    qosa_uart_ioctl(uart_idx, QOSA_UART_IOCTL_SET_DCB_CFG, (void *)&dcb);
}

void cx_uart_set_br_init(void) {
    /* 已切换为模组内置 GNSS, 外置 UART2 不再打开, 波特率设置空操作 */
#if 0
    if(GNSS_NORMAL == systemset.rtk_mode) {
        if(systemset.gnss_br == 0)
            cx_uart_set_br(GNSS_UART_PORT,9600);
        else
            cx_uart_set_br(GNSS_UART_PORT,115200);
    }else {
        cx_uart_set_br(GNSS_UART_PORT,115200);
    }
#endif
}
