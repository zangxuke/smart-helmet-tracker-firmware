#ifndef V7_DFU_H
#define V7_DFU_H

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

// ====================== 协议常量定义 (基于PDF文档) ======================
#define DFU_FRAME_HEADER_REQ     0xDF00
#define DFU_FRAME_HEADER_RESP    0xDF01
#define DFU_MAX_FRAGMENT_SIZE    232  // 每个片段最大232字节

// 请求命令码 (S2D)
typedef enum {
    REQ_GET_FW_INFO          = 0x00,
    REQ_GET_FW_UPDATE_STATUS = 0x02,
    REQ_UPLOAD_FW_FRAGMENT   = 0x20,
    REQ_CHECK_AND_APPLY      = 0x30,
    REQ_CANCEL_FW_UPDATE     = 0x3F
} dfu_req_code_t;

// 内部使用：开始升级命令 (Python代码中使用，PDF未明确)
#define REQ_START_UPDATE_BASE    0x10

// 响应命令码 (D2S)
typedef enum {
    RESP_FW_INFO             = 0x01,
    RESP_FW_UPDATE_STATUS    = 0x21,
    RESP_ERROR               = 0xEE
} dfu_resp_code_enum_t;

// 更新状态码 (D2S)
typedef enum {
    STATUS_OFF               = 0x00,
    STATUS_UPLOADING         = 0x01,
    STATUS_UPLOAD_COMPLETE   = 0x02,
    STATUS_APPLY_COMPLETE    = 0x03,
    STATUS_INTERNAL_ERROR    = 0xE0,
    STATUS_CRC_ERROR         = 0xEC,
    STATUS_WRONG_HW          = 0xED,
    STATUS_COMPATIBILITY_ERR = 0xEB
} dfu_update_status_enum_t;

// 固件类型
typedef enum {
    FW_TYPE_NONE        = 0,
    FW_TYPE_BOOTLOADER  = 1,
    FW_TYPE_APPLICATION = 2
} dfu_fw_type_t;

// ====================== 数据结构定义 ======================
#pragma pack(push, 1)

// 固件文件信息 (从.bin文件尾部72字节解析)
typedef struct {
    uint8_t  fw_type;     // 1: Bootloader, 2: Application
    uint16_t cbid;        // 模块CBID
    uint8_t  chip_id;     // 芯片ID
    uint32_t git_id;      // Git 提交ID
    uint32_t fw_size;     // 固件总大小 (字节)
    uint32_t crc32;       // 固件CRC32校验值
} dfu_firmware_info_t;

// 设备信息结构 (132字节)
typedef struct {
    // Bootloader 信息 (偏移 0-55)
    uint32_t boot_git_id;
    uint32_t boot_crc32;
    uint32_t boot_size;
    uint32_t boot_version;
    char     boot_name[40];

    // Application 信息 (偏移 56-111)
    uint32_t app_git_id;
    uint32_t app_crc32;
    uint32_t app_size;
    uint32_t app_version;
    char     app_name[40];

    // New/Update 区域信息 (偏移 112-131)
    uint8_t  _reserved[2];
    uint8_t  new_status;
    uint8_t  new_type;
    uint32_t new_git_id;
    uint32_t new_crc32;
    uint32_t new_size;
} dfu_device_info_t;

// 更新状态结构 (18字节)
typedef struct {
    uint8_t  status;      // 更新状态
    uint8_t  fw_type;     // 固件类型
    uint32_t git_id;      // Git ID
    uint32_t crc32;       // CRC32
    uint32_t total_size;  // 总大小
    uint32_t done_size;   // 已上传字节数
} dfu_update_status_t;

#pragma pack(pop)

// ====================== 状态机 ======================
typedef enum {
    DFU_STATE_IDLE,           // 空闲
    DFU_STATE_OPEN_FILE,      // 打开固件文件
    DFU_STATE_PARSE_HEADER,   // 解析文件头
    DFU_STATE_DISCOVER,       //设备发现
    DFU_STATE_GET_INFO,       // 获取设备信息
    DFU_STATE_START_UPDATE,   // 开始升级
    DFU_STATE_UPLOADING,      // 上传固件片段
    DFU_STATE_WAIT_APPLY,     // 等待应用
    DFU_STATE_VERIFY,         // 验证结果
    DFU_STATE_SUCCESS,        // 升级成功
    DFU_STATE_ERROR           // 升级失败
} dfu_state_t;

// ====================== DFU 引擎上下文 ======================
typedef struct {
    // 状态与配置
    dfu_state_t current_state;
    uint32_t    last_activity_time; // 用于超时判断
    const char* error_message;      // 错误描述
    uint8_t     retry_count;        // 重试次数
    uint8_t     max_retries;        // 最大重试次数

    // 固件信息
    dfu_firmware_info_t fw_info;    // 从文件解析的固件信息
    
    // 设备信息
    dfu_device_info_t   dev_info;     // 设备当前信息
    dfu_update_status_t update_status; // 升级过程状态

    // 通信参数
    uint16_t    current_cbid;    // 当前通信使用的CBID
    uint8_t     current_chip_id; // 当前通信使用的Chip ID
    uint32_t    current_git_id;  // 当前设备的Git ID (4字节整数)  ← 修改这里
    // 文件操作相关
    const char* filename;        // 固件文件名
    int         file_handle;     // qosa_vfs 文件描述符 (-1 表示无效)
    uint32_t    file_size;       // 文件总大小
    uint32_t    next_fragment_offset; // 下一个要上传的片段偏移

    // RAM 固件源 (fw_data 非空时优先于文件模式, 由调用方负责分配/释放)
    const uint8_t* fw_data;      // RAM 中的固件数据
    uint32_t       fw_len;       // RAM 固件长度
    uint32_t       fw_pos;       // RAM 模式当前读位置

    // 进度回调
    void (*progress_callback)(uint32_t done, uint32_t total); // 进度回调函数
    
    // 缓冲区 (小内存设计)
    uint8_t     tx_buffer[260];  // 发送缓冲区
    uint8_t     rx_buffer[260];  // 接收缓冲区
    uint8_t     fragment_buffer[DFU_MAX_FRAGMENT_SIZE]; // 片段缓冲区

    uint8_t  last_resp_code;
    uint16_t last_resp_cbid;
    uint8_t  last_resp_chip_id;
    const uint8_t* last_resp_data; // 指向数据区的指针
    uint16_t last_resp_data_len;
} dfu_context_t;

// ====================== 硬件抽象层接口 ======================
// 这些函数需要根据您的具体单片机平台实现
/**
 * @brief 发送数据到串口
 */
int dfu_hal_uart_send(const uint8_t* data, uint16_t len);

/**
 * @brief 从串口接收数据
 */
int dfu_hal_uart_receive(uint8_t* buffer, uint16_t max_len, uint16_t timeout_ms);

/**
 * @brief 毫秒级延时
 */
void dfu_hal_delay_ms(uint32_t ms);

/**
 * @brief 获取系统滴答时间
 */
uint32_t dfu_hal_get_tick_ms(void);

// ====================== DFU 核心接口 ======================
/**
 * @brief 初始化DFU引擎
 */
bool dfu_init(dfu_context_t* ctx, const char* filename);

/**
 * @brief 初始化DFU引擎 (RAM 固件源模式, 数据由调用方持有)
 */
bool dfu_init_mem(dfu_context_t* ctx, const uint8_t* data, uint32_t len);

/**
 * @brief DFU状态机主处理函数
 */
void dfu_process(dfu_context_t* ctx);

/**
 * @brief 让 V7 模块从业务(CFG控制台)模式切换到 OTA host 模式
 *
 * V7 的 UART 默认运行定位业务, 收到 DFU 帧会报 #CFG 错误。
 * 必须先发 "CFG OTA host=on" 让模块进入 DFU 会话, 再启动状态机。
 */
void dfu_enter_ota_mode(void);

/**
 * @brief 获取当前DFU状态
 */
dfu_state_t dfu_get_state(const dfu_context_t* ctx);

/**
 * @brief 获取错误描述
 */
const char* dfu_get_error(const dfu_context_t* ctx);

/**
 * @brief 设置进度回调函数
 */
void dfu_set_progress_callback(dfu_context_t* ctx, void (*callback)(uint32_t, uint32_t));

#endif // V7_DFU_H