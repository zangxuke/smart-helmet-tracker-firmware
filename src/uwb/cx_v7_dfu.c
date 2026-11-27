
#include <string.h>
#include <stdlib.h>

#include "qosa_virtual_file.h"
#include "qosa_sys.h"
#include "cx_uart.h"

#include "cx_v7_dfu.h"
#include "cx_v7_dfu_uart.h"

// ====================== 私有函数声明 ======================
static bool _parse_firmware_header(dfu_context_t* ctx);
static bool _send_request(dfu_context_t* ctx, uint8_t req_code, const uint8_t* payload, uint16_t payload_len);
static bool _receive_response(dfu_context_t* ctx, uint16_t timeout_ms);
static bool _parse_fw_info_response(dfu_context_t* ctx);
static bool _parse_update_status_response(dfu_context_t* ctx);
static void _purge_uart(uint16_t timeout_ms);
static uint16_t _crc16_ccitt(const uint8_t* data, uint16_t len);
static uint32_t _calculate_file_crc32(dfu_context_t* ctx);

// ====================== CRC16 实现 (完全对应Python中的get_crc16) ======================
static uint16_t _crc16_ccitt(const uint8_t* data, uint16_t len) {
    uint16_t crc = 0xffff;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc = crc << 1;
            }
        }
    }
    return crc & 0xffff;
}

// ====================== CRC32 实现 (完全对应Python中的get_crc32，使用查表法) ======================
static const uint32_t _crc32_table[256] = {
    0x00000000, 0x77073096, 0xEE0E612C, 0x990951BA,
    0x076DC419, 0x706AF48F, 0xE963A535, 0x9E6495A3,
    0x0EDB8832, 0x79DCB8A4, 0xE0D5E91E, 0x97D2D988,
    0x09B64C2B, 0x7EB17CBD, 0xE7B82D07, 0x90BF1D91,
    0x1DB71064, 0x6AB020F2, 0xF3B97148, 0x84BE41DE,
    0x1ADAD47D, 0x6DDDE4EB, 0xF4D4B551, 0x83D385C7,
    0x136C9856, 0x646BA8C0, 0xFD62F97A, 0x8A65C9EC,
    0x14015C4F, 0x63066CD9, 0xFA0F3D63, 0x8D080DF5,
    0x3B6E20C8, 0x4C69105E, 0xD56041E4, 0xA2677172,
    0x3C03E4D1, 0x4B04D447, 0xD20D85FD, 0xA50AB56B,
    0x35B5A8FA, 0x42B2986C, 0xDBBBC9D6, 0xACBCF940,
    0x32D86CE3, 0x45DF5C75, 0xDCD60DCF, 0xABD13D59,
    0x26D930AC, 0x51DE003A, 0xC8D75180, 0xBFD06116,
    0x21B4F4B5, 0x56B3C423, 0xCFBA9599, 0xB8BDA50F,
    0x2802B89E, 0x5F058808, 0xC60CD9B2, 0xB10BE924,
    0x2F6F7C87, 0x58684C11, 0xC1611DAB, 0xB6662D3D,
    0x76DC4190, 0x01DB7106, 0x98D220BC, 0xEFD5102A,
    0x71B18589, 0x06B6B51F, 0x9FBFE4A5, 0xE8B8D433,
    0x7807C9A2, 0x0F00F934, 0x9609A88E, 0xE10E9818,
    0x7F6A0DBB, 0x086D3D2D, 0x91646C97, 0xE6635C01,
    0x6B6B51F4, 0x1C6C6162, 0x856530D8, 0xF262004E,
    0x6C0695ED, 0x1B01A57B, 0x8208F4C1, 0xF50FC457,
    0x65B0D9C6, 0x12B7E950, 0x8BBEB8EA, 0xFCB9887C,
    0x62DD1DDF, 0x15DA2D49, 0x8CD37CF3, 0xFBD44C65,
    0x4DB26158, 0x3AB551CE, 0xA3BC0074, 0xD4BB30E2,
    0x4ADFA541, 0x3DD895D7, 0xA4D1C46D, 0xD3D6F4FB,
    0x4369E96A, 0x346ED9FC, 0xAD678846, 0xDA60B8D0,
    0x44042D73, 0x33031DE5, 0xAA0A4C5F, 0xDD0D7CC9,
    0x5005713C, 0x270241AA, 0xBE0B1010, 0xC90C2086,
    0x5768B525, 0x206F85B3, 0xB966D409, 0xCE61E49F,
    0x5EDEF90E, 0x29D9C998, 0xB0D09822, 0xC7D7A8B4,
    0x59B33D17, 0x2EB40D81, 0xB7BD5C3B, 0xC0BA6CAD,
    0xEDB88320, 0x9ABFB3B6, 0x03B6E20C, 0x74B1D29A,
    0xEAD54739, 0x9DD277AF, 0x04DB2615, 0x73DC1683,
    0xE3630B12, 0x94643B84, 0x0D6D6A3E, 0x7A6A5AA8,
    0xE40ECF0B, 0x9309FF9D, 0x0A00AE27, 0x7D079EB1,
    0xF00F9344, 0x8708A3D2, 0x1E01F268, 0x6906C2FE,
    0xF762575D, 0x806567CB, 0x196C3671, 0x6E6B06E7,
    0xFED41B76, 0x89D32BE0, 0x10DA7A5A, 0x67DD4ACC,
    0xF9B9DF6F, 0x8EBEEFF9, 0x17B7BE43, 0x60B08ED5,
    0xD6D6A3E8, 0xA1D1937E, 0x38D8C2C4, 0x4FDFF252,
    0xD1BB67F1, 0xA6BC5767, 0x3FB506DD, 0x48B2364B,
    0xD80D2BDA, 0xAF0A1B4C, 0x36034AF6, 0x41047A60,
    0xDF60EFC3, 0xA867DF55, 0x316E8EEF, 0x4669BE79,
    0xCB61B38C, 0xBC66831A, 0x256FD2A0, 0x5268E236,
    0xCC0C7795, 0xBB0B4703, 0x220216B9, 0x5505262F,
    0xC5BA3BBE, 0xB2BD0B28, 0x2BB45A92, 0x5CB36A04,
    0xC2D7FFA7, 0xB5D0CF31, 0x2CD99E8B, 0x5BDEAE1D,
    0x9B64C2B0, 0xEC63F226, 0x756AA39C, 0x026D930A,
    0x9C0906A9, 0xEB0E363F, 0x72076785, 0x05005713,
    0x95BF4A82, 0xE2B87A14, 0x7BB12BAE, 0x0CB61B38,
    0x92D28E9B, 0xE5D5BE0D, 0x7CDCEFB7, 0x0BDBDF21,
    0x86D3D2D4, 0xF1D4E242, 0x68DDB3F8, 0x1FDA836E,
    0x81BE16CD, 0xF6B9265B, 0x6FB077E1, 0x18B74777,
    0x88085AE6, 0xFF0F6A70, 0x66063BCA, 0x11010B5C,
    0x8F659EFF, 0xF862AE69, 0x616BFFD3, 0x166CCF45,
    0xA00AE278, 0xD70DD2EE, 0x4E048354, 0x3903B3C2,
    0xA7672661, 0xD06016F7, 0x4969474D, 0x3E6E77DB,
    0xAED16A4A, 0xD9D65ADC, 0x40DF0B66, 0x37D83BF0,
    0xA9BCAE53, 0xDEBB9EC5, 0x47B2CF7F, 0x30B5FFE9,
    0xBDBDF21C, 0xCABAC28A, 0x53B39330, 0x24B4A3A6,
    0xBAD03605, 0xCDD70693, 0x54DE5729, 0x23D967BF,
    0xB3667A2E, 0xC4614AB8, 0x5D681B02, 0x2A6F2B94,
    0xB40BBE37, 0xC30C8EA1, 0x5A05DF1B, 0x2D02EF8D
};

// ====================== 固件源统一访问 (RAM 优先, 兼容文件模式) ======================
static bool _fw_valid(dfu_context_t* ctx) {
    return (ctx->fw_data != NULL) || (ctx->file_handle >= 0);
}

static uint32_t _fw_size(dfu_context_t* ctx) {
    return (ctx->fw_data != NULL) ? ctx->fw_len : ctx->file_size;
}

static void _fw_seek(dfu_context_t* ctx, uint32_t offset) {
    if (ctx->fw_data != NULL) {
        ctx->fw_pos = offset;
    } else if (ctx->file_handle >= 0) {
        qosa_vfs_lseek(ctx->file_handle, offset, QOSA_VFS_SEEK_SET);
    }
}

static int _fw_read(dfu_context_t* ctx, uint8_t* buf, uint32_t len) {
    if (ctx->fw_data != NULL) {
        uint32_t avail = (ctx->fw_pos < ctx->fw_len) ? (ctx->fw_len - ctx->fw_pos) : 0;
        uint32_t n = (len < avail) ? len : avail;
        memcpy(buf, ctx->fw_data + ctx->fw_pos, n);
        ctx->fw_pos += n;
        return (int)n;
    }
    if (ctx->file_handle < 0) return -1;
    return qosa_vfs_read(ctx->file_handle, buf, len);
}

// 计算文件CRC32 (逐块计算，节省内存)
static uint32_t _calculate_file_crc32(dfu_context_t* ctx) {
    if (!_fw_valid(ctx) || _fw_size(ctx) < 4) {
        return 0xFFFFFFFF;
    }
    
    uint32_t crc = 0xFFFFFFFF;
    uint32_t bytes_processed = 0;
    /* 注意: fragment_buffer 只有 DFU_MAX_FRAGMENT_SIZE(232) 字节,
       块大小不可超过它, 否则越界写导致内存破坏复位 */
    uint32_t chunk_size = DFU_MAX_FRAGMENT_SIZE;
    
    // 将文件指针移动到开头
    _fw_seek(ctx, 0);
    
    // 计算除最后4字节CRC之外的所有数据
    while (bytes_processed < (_fw_size(ctx) - 4)) {
        uint32_t to_read = chunk_size;
        if (bytes_processed + to_read > (_fw_size(ctx) - 4)) {
            to_read = _fw_size(ctx) - 4 - bytes_processed;
        }
        
        // 读取文件块
        int read = _fw_read(ctx, ctx->fragment_buffer, to_read);
        if (read != to_read) {
            mprintf("[ERROR] Failed to read %u bytes at offset %u\n", to_read, bytes_processed);
            return 0xFFFFFFFF;
        }
        
        // 计算CRC
        for (uint32_t i = 0; i < read; i++) {
            crc = (crc >> 8) ^ _crc32_table[(crc ^ ctx->fragment_buffer[i]) & 0xFF];
        }
        
        bytes_processed += read;
    }
    
    return crc ^ 0xFFFFFFFF;
}

// ====================== 内部工具函数 ======================
static void _purge_uart(uint16_t timeout_ms) {
    uint32_t start_time = dfu_hal_get_tick_ms();
    uint8_t dummy[128];
    qosa_task_sleep_ms(timeout_ms);
    return;
    while ((dfu_hal_get_tick_ms() - start_time) < timeout_ms) {
        if (dfu_hal_uart_receive(dummy, 128, 1) <= 0) 
        {
            break;
        }
    }
}

// ====================== 内部工具函数 ======================
// 上传阶段日志降噪: 每片(232B)一条应答调试打印约3400行, 上传期间静默,
// 仅每5%打印一次进度。
static uint8_t s_dfu_quiet = 0;
static int     s_last_pct  = 100;

static void _purge_uart_clean() {
    uint8_t dummy[128];
    while (1) 
    {
        if (dfu_hal_uart_receive(dummy, 128, 1) <= 0) 
        {
            break;
        }
    }
}

// 发送请求帧 (生成与Python完全一致的ASCII命令字符串)
static bool _send_request(dfu_context_t* ctx, uint8_t req_code, const uint8_t* payload, uint16_t payload_len) {
    // 1. 确定通信参数 (对应Python中的参数处理逻辑)
    uint16_t cbid = ctx->current_cbid;
    uint8_t chip_id = ctx->current_chip_id;

    // 2. 构建消息体 (用于计算CRC)
    uint8_t msg[260]; // 足够大的缓冲区
    uint16_t msg_len = 4 + payload_len; // CBID(2) + ChipID(1) + ReqCode(1) + Payload
    msg[0] = (cbid >> 8) & 0xFF;
    msg[1] = cbid & 0xFF;
    msg[2] = chip_id;
    msg[3] = req_code;
    if (payload_len > 0) {
        memcpy(&msg[4], payload, payload_len);
    }
    
    // 在发送前打印命令（调试用）
    if (req_code == (REQ_START_UPDATE_BASE + ctx->fw_info.fw_type)) {
        mprintf("[DEBUG] Sending start update command with Git ID: ");
        for (int i = 0; i < 12 && i < payload_len; i++) {
            mprintf("%02X", payload[i]);
        }
        mprintf("\n");
    }
    
    // 3. 计算消息体的CRC16 (与Python的get_crc16一致)
    uint16_t crc = _crc16_ccitt(msg, msg_len);

    // 4. 构建完整的“DFU hex=” ASCII字符串
    char cmd_string[600]; // 缓冲区应足够大
    int pos = 0;
    
    // 添加固定前缀
    pos += sprintf(cmd_string, "DFU hex=");
    
    // 添加帧头 DF00
    pos += sprintf(cmd_string + pos, "DF00");
    
    // 添加PLEN (4位十六进制) ！！！注意：Python中 len(data) + 6
    uint16_t plen_value = msg_len + 2; // msg_len + CRC16(2)， 等价于 len(data)+6
    pos += sprintf(cmd_string + pos, "%04X", plen_value);
    
    // 添加消息体 (每个字节2位十六进制)
    for (int i = 0; i < msg_len; i++) {
        pos += sprintf(cmd_string + pos, "%02X", msg[i]);
    }
    
    // 添加CRC16 (4位十六进制)
    pos += sprintf(cmd_string + pos, "%04X", crc);
    
    // 添加回车换行
    pos += sprintf(cmd_string + pos, "\r\n");
    // 5. 通过串口发送这个字符串，并附加换行符 '\n' (与Python完全一致: self.port.write((self.req_string + "\n").encode("ascii")) )
    int bytes_to_send = pos;
    int sent = dfu_hal_uart_send((uint8_t*)cmd_string, bytes_to_send);
    if (sent == bytes_to_send) {
        return true;
    }
    return false;
}

// 辅助函数：从ASCII十六进制字符串转换到字节数组
static int _hex_string_to_bytes(const char* hex_str, uint8_t* byte_arr, int max_len) {
    int len = strlen(hex_str);
    if (len % 2 != 0 || len/2 > max_len) return 0;
    
    for (int i = 0; i < len; i += 2) {
        char byte_chars[3] = {hex_str[i], hex_str[i+1], '\0'};
        byte_arr[i/2] = (uint8_t)strtol(byte_chars, NULL, 16);
    }
    return len / 2;
}
// 修改后的接收逻辑
static bool _receive_response_once(dfu_context_t* ctx, uint16_t timeout_ms) {
    char rx_ascii_buffer[600];
    int received = 0;
    bool got_newline = false;  // 新增：标记是否收到换行符
    uint32_t start_time = dfu_hal_get_tick_ms();
    
    // 清空缓冲区
    rx_ascii_buffer[0] = '\0';
    
    // 循环读取，直到超时或缓冲区满
    while ((dfu_hal_get_tick_ms() - start_time) < timeout_ms && received < sizeof(rx_ascii_buffer) - 1) {
        uint8_t c;
        // 尝试读取一个字符
        int n = dfu_hal_uart_receive(&c, 1, 50);
        if (n > 0) {
            // 成功读取到一个字节
            if (c == '\n') {
                // 遇到换行符，一行结束
                rx_ascii_buffer[received] = '\0'; // 添加字符串结束符
                got_newline = true;  // 标记已收到完整行
                break;
            } else if (c != '\r') { // 忽略回车符
                // 存储字符
                rx_ascii_buffer[received++] = c;
            }
            // 收到有效数据，重置超时计时器
            start_time = dfu_hal_get_tick_ms();
        }else
        {
            qosa_task_sleep_ms(1);
        }
        // 如果 n == 0，表示本次读取超时，继续循环
    }
    
        rx_ascii_buffer[received] = '\0'; // 确保字符串终止
        if (!s_dfu_quiet) mprintf("[WARN] Response: %s\n", rx_ascii_buffer);

    // 检查是否成功接收到一行（以换行符结束）
    if (!got_newline) {
        rx_ascii_buffer[received] = '\0'; // 确保字符串终止
        mprintf("[WARN] Response timeout or incomplete. Received: %s\n", rx_ascii_buffer);
        return false;
    }

    // 调试：打印接收到的完整字符串
    if (!s_dfu_quiet) mprintf("[DEBUG] Full response line: %s\n", rx_ascii_buffer);
    
    // 解析：期望格式 "#DFU hex=DF01[PLEN(4HEX)][消息体(HEX)][CRC16(4HEX)]"
    const char* prefix = "#DFU hex=DF01";
    char* response_start = strstr(rx_ascii_buffer, prefix);
    if (response_start == NULL) {
        // 没有找到有效前缀，可能是其他串口输出（如调试信息）
        // 始终打印，便于定位升级过程中设备发出的干扰行
        mprintf("[WARN] No DFU prefix found, skipping line: %s\n", rx_ascii_buffer);
        return false; // 不是期望的响应格式
    }
    
    // 从找到的前缀处开始解析
    const char* msg_start = response_start + strlen(prefix);
    int total_hex_len = strlen(msg_start);
    if (total_hex_len < 8) { // 至少 PLEN(4) + CRC16(4)
        mprintf("[ERROR] Hex data too short: %s\n", msg_start);
        return false;
    }
    
    // 提取 PLEN
    char plen_hex[5] = {0};
    strncpy(plen_hex, msg_start, 4);
    uint16_t msg_len_with_crc = (uint16_t)strtol(plen_hex, NULL, 16);
    if (msg_len_with_crc < 2) {
        mprintf("[ERROR] Invalid PLEN: %s\n", plen_hex);
        return false;
    }
    uint16_t msg_len = msg_len_with_crc - 2; // 减去CRC16的2字节
    
    // 验证长度
    uint16_t expected_hex_len = 4 + msg_len * 2 + 4; // PLEN(4) + 消息体(字节*2) + CRC16(4)
    if (total_hex_len != expected_hex_len) {
        mprintf("[ERROR] Length mismatch. Expected %d hex chars, got %d. Data: %s\n", 
                expected_hex_len, total_hex_len, msg_start);
        return false;
    }
    
    // 提取消息体十六进制字符串和CRC16字符串
    char msg_hex[600] = {0};
    char crc_hex[5] = {0};
    strncpy(msg_hex, msg_start + 4, msg_len * 2);
    strncpy(crc_hex, msg_start + 4 + msg_len * 2, 4);
    crc_hex[4] = '\0';
    
    // 转换消息体十六进制字符串到字节数组
    uint8_t msg_bytes[260];
    int bytes_converted = _hex_string_to_bytes(msg_hex, msg_bytes, sizeof(msg_bytes));
    if (bytes_converted != msg_len) {
        mprintf("[ERROR] Hex to bytes conversion failed. Expected %d bytes, got %d.\n", msg_len, bytes_converted);
        return false;
    }
    
    // 计算并校验CRC16
    uint16_t crc_received = (uint16_t)strtol(crc_hex, NULL, 16);
    uint16_t crc_calculated = _crc16_ccitt(msg_bytes, msg_len);
    if (crc_received != crc_calculated) {
        mprintf("[ERROR] CRC mismatch. Received 0x%04X, Calculated 0x%04X\n", crc_received, crc_calculated);
        return false;
    }
    
    // 解析成功，将原始字节存入 ctx->rx_buffer 供后续解析函数使用
    ctx->rx_buffer[0] = 0xDF; // 帧头
    ctx->rx_buffer[1] = 0x01;
    ctx->rx_buffer[2] = (msg_len_with_crc >> 8) & 0xFF; // PLEN高位
    ctx->rx_buffer[3] = msg_len_with_crc & 0xFF;        // PLEN低位
    memcpy(&ctx->rx_buffer[4], msg_bytes, msg_len);
    
    // 解析消息体到上下文结构
    ctx->last_resp_cbid = (msg_bytes[0] << 8) | msg_bytes[1];
    ctx->last_resp_chip_id = msg_bytes[2];
    ctx->last_resp_code = msg_bytes[3];
    ctx->last_resp_data = &msg_bytes[4]; // 指向数据部分
    ctx->last_resp_data_len = msg_len - 4; // 数据长度 = 总长 - (CBID2 + ChipID1 + Code1)
    
    if (!s_dfu_quiet) mprintf("[DEBUG] Response parsed. Code=0x%02X, CBID=0x%04X, ChipID=%d, DataLen=%d\n",
            ctx->last_resp_code, ctx->last_resp_cbid, ctx->last_resp_chip_id, ctx->last_resp_data_len);
    
    return true;
}

// 与Python参考实现 request() 对齐: 读到非DFU响应行(设备自身日志/杂散数据)时
// 跳过该行继续读, 直到读到有效响应或整体超时, 避免单行噪声导致"片段上传无响应"中止
static bool _receive_response(dfu_context_t* ctx, uint16_t timeout_ms) {
    uint32_t start = dfu_hal_get_tick_ms();
    for (;;) {
        int32_t remaining = (int32_t)timeout_ms - (int32_t)(dfu_hal_get_tick_ms() - start);
        if (remaining <= 0) {
            return false;
        }
        if (_receive_response_once(ctx, (uint16_t)remaining)) {
            return true;
        }
    }
}

// 解析固件文件头 (读取最后72字节)
static bool _parse_firmware_header(dfu_context_t* ctx) {
    if (!ctx || !_fw_valid(ctx) || _fw_size(ctx) < 72) {
        mprintf("[ERROR] Cannot parse firmware header: invalid file\n");
        return false;
    }
    
    // 读取固件文件的最后72字节
    _fw_seek(ctx, _fw_size(ctx) - 72);
    uint8_t info[72];
    int read = _fw_read(ctx, info, 72);
    
    if (read != 72) {
        mprintf("[ERROR] Failed to read firmware header\n");
        return false;
    }
    
    // 验证魔数
    if (memcmp(info, "FIS\x00", 4) != 0) {
        mprintf("[ERROR] No FW Info (missing FIS\\x00)\n");
        return false;
    }
    
    // 验证信息大小 (72字节 = 18 * 4)
    if (info[4] != 18) {
        mprintf("[ERROR] Incorrect FW Info size\n");
        return false;
    }
    
    // 验证信息类型
    if (info[5] != 1) {
        mprintf("[ERROR] Incorrect FW Info type\n");
        return false;
    }
    
    // 解析固件类型
    uint8_t fw_type = info[6];
    if (fw_type != 1 && fw_type != 2) {
        mprintf("[ERROR] Incorrect FW type: 0x%02X\n", fw_type);
        return false;
    }
    
    // 解析CBID (大端序，偏移8-9)
    uint16_t cbid = (info[8] << 8) | info[9];
    
    // 解析Chip ID (偏移10)
    uint8_t chip_id = info[10];
    
    // 解析Git ID (大端序，偏移12-15)
    uint32_t git_id = (info[12] << 24) | (info[13] << 16) | (info[14] << 8) | info[15];
    
    // 解析固件大小 (大端序，偏移16-19)
    uint32_t fw_size = (info[16] << 24) | (info[17] << 16) | (info[18] << 8) | info[19];
    
    // 验证固件大小
    if (fw_size != _fw_size(ctx)) {
        mprintf("[ERROR] Size doesn't match: file=%u, header=%u\n", _fw_size(ctx), fw_size);
        return false;
    }
    
    // 计算CRC32 (整个文件减去最后4字节)
    _fw_seek(ctx, 0);
    uint32_t calculated_crc = 0xFFFFFFFF;
    uint8_t buffer[1024];
    uint32_t bytes_remaining = _fw_size(ctx) - 4;
    
    while (bytes_remaining > 0) {
        uint32_t to_read = (bytes_remaining < sizeof(buffer)) ? bytes_remaining : sizeof(buffer);
        int read_bytes = _fw_read(ctx, buffer, to_read);
        if (read_bytes != to_read) {
            mprintf("[ERROR] Failed to read file for CRC calculation\n");
            return false;
        }
        
        for (uint32_t i = 0; i < read_bytes; i++) {
            calculated_crc = (calculated_crc >> 8) ^ _crc32_table[(calculated_crc ^ buffer[i]) & 0xFF];
        }
        
        bytes_remaining -= read_bytes;
    }
    
    calculated_crc ^= 0xFFFFFFFF;
    
    // 获取文件中的CRC32 (最后4字节)
    _fw_seek(ctx, _fw_size(ctx) - 4);
    uint8_t crc_bytes[4];
    read = _fw_read(ctx, crc_bytes, 4);
    if (read != 4) {
        mprintf("[ERROR] Failed to read CRC from file\n");
        return false;
    }
    uint32_t file_crc = (crc_bytes[0] << 24) | (crc_bytes[1] << 16) | (crc_bytes[2] << 8) | crc_bytes[3];
    
    // 验证CRC32
    if (calculated_crc != file_crc) {
        mprintf("[ERROR] CRC32 doesn't match: calculated=0x%08X, file=0x%08X\n", calculated_crc, file_crc);
        return false;
    }
    
    // 保存解析结果
    ctx->fw_info.fw_type = fw_type;
    ctx->fw_info.cbid = cbid;
    ctx->fw_info.chip_id = chip_id;
    ctx->fw_info.git_id = git_id;
    ctx->fw_info.fw_size = fw_size;
    ctx->fw_info.crc32 = calculated_crc;
    
    mprintf("Firmware header parsed:\n");
    mprintf("  Type: %s (0x%02X)\n", 
            fw_type == 1 ? "Bootloader" : "Application", fw_type);
    mprintf("  CBID: 0x%04X\n", cbid);
    mprintf("  Chip: %d\n", chip_id);
    mprintf("  GitID: 0x%08X\n", git_id);
    mprintf("  Size: %u bytes\n", fw_size);
    mprintf("  CRC32: 0x%08X\n", calculated_crc);
    
    if (cbid == 0x0700) {
        mprintf("  Note: RTLS module firmware\n");
    }
    
    return true;
}

// 解析设备信息响应
static bool _parse_fw_info_response(dfu_context_t* ctx) {
    if (!ctx || ctx->last_resp_code != RESP_FW_INFO) {
        return false;
    }
    
    const uint8_t* msg = ctx->last_resp_data; // 指向响应数据载荷
    uint16_t data_len = ctx->last_resp_data_len;
    
    mprintf("[DEBUG] Parsing FW info. msg[3] (code) = 0x%02X\n", ctx->last_resp_code);
    mprintf("[DEBUG] Response data length: %d bytes\n", data_len);
    
    if (data_len < 132) {
        mprintf("[ERROR] FW info response too short: %d bytes\n", data_len);
        return false;
    }
    
    // ========== 关键修正：正确提取4字节Git ID ==========
    // 从设备响应日志看，Git ID位于偏移68-71
    // 格式: E9AE057BBAA723B600029014...
    
    // 方法1：直接从偏移68-71提取（最可靠）
    if (data_len >= 72) {
        ctx->current_git_id = (msg[56] << 24) | (msg[57] << 16) | (msg[58] << 8) | msg[59];
        mprintf("[INFO] Device Git ID from offset 68-71: 0x%08X\n", ctx->current_git_id);
    } else {
        ctx->current_git_id = 0;
        mprintf("[WARN] Cannot extract Git ID, response too short\n");
    }
    
    // ========== 修改结束 ==========
    
    // 继续解析其他设备信息...
    // Bootloader信息 (偏移 0-55)
    ctx->dev_info.boot_git_id = (msg[0] << 24) | (msg[1] << 16) | (msg[2] << 8) | msg[3];
    ctx->dev_info.boot_crc32 = (msg[4] << 24) | (msg[5] << 16) | (msg[6] << 8) | msg[7];
    ctx->dev_info.boot_size = (msg[8] << 24) | (msg[9] << 16) | (msg[10] << 8) | msg[11];
    ctx->dev_info.boot_version = (msg[12] << 24) | (msg[13] << 16) | (msg[14] << 8) | msg[15];
    
    int i;
    for (i = 0; i < 40 && msg[16 + i] != 0; i++) {
        ctx->dev_info.boot_name[i] = msg[16 + i];
    }
    ctx->dev_info.boot_name[i] = '\0';

    // Application信息 (偏移 56-111)
    ctx->dev_info.app_git_id = (msg[56] << 24) | (msg[57] << 16) | (msg[58] << 8) | msg[59];
    ctx->dev_info.app_crc32 = (msg[60] << 24) | (msg[61] << 16) | (msg[62] << 8) | msg[63];
    ctx->dev_info.app_size = (msg[64] << 24) | (msg[65] << 16) | (msg[66] << 8) | msg[67];
    ctx->dev_info.app_version = (msg[68] << 24) | (msg[69] << 16) | (msg[70] << 8) | msg[71];
    
    for (i = 0; i < 40 && msg[72 + i] != 0; i++) {
        ctx->dev_info.app_name[i] = msg[72 + i];
    }
    ctx->dev_info.app_name[i] = '\0';

    // New/Update区域信息 (偏移 112-131)
    ctx->dev_info.new_status = msg[114];
    ctx->dev_info.new_type = msg[115];
    ctx->dev_info.new_git_id = (msg[116] << 24) | (msg[117] << 16) | (msg[118] << 8) | msg[119];
    ctx->dev_info.new_crc32 = (msg[120] << 24) | (msg[121] << 16) | (msg[122] << 8) | msg[123];
    ctx->dev_info.new_size = (msg[124] << 24) | (msg[125] << 16) | (msg[126] << 8) | msg[127];

    return true;
}

// 解析更新状态响应
static bool _parse_update_status_response(dfu_context_t* ctx) {
    if (!ctx || ctx->last_resp_code != RESP_FW_UPDATE_STATUS) {
        mprintf("[ERROR] Invalid response code for update status: 0x%02X\n", 
                ctx->last_resp_code);
        return false;
    }
    
    const uint8_t* data = ctx->last_resp_data;
    uint16_t data_len = ctx->last_resp_data_len;
    
    if (data_len < 18) {
        mprintf("[ERROR] Update status response too short: %d bytes\n", data_len);
        return false;
    }
    
    // 安全地解析数据
    ctx->update_status.status = data[0];
    ctx->update_status.fw_type = data[1];
    ctx->update_status.git_id = (data[2] << 24) | (data[3] << 16) | (data[4] << 8) | data[5];
    ctx->update_status.crc32 = (data[6] << 24) | (data[7] << 16) | (data[8] << 8) | data[9];
    ctx->update_status.total_size = (data[10] << 24) | (data[11] << 16) | (data[12] << 8) | data[13];
    ctx->update_status.done_size = (data[14] << 24) | (data[15] << 16) | (data[16] << 8) | data[17];
    
    if (!s_dfu_quiet) mprintf("[DEBUG] Update status: status=0x%02X, git_id=0x%08X, done=%u/%u\n",
            ctx->update_status.status, ctx->update_status.git_id,
            ctx->update_status.done_size, ctx->update_status.total_size);
    
    return true;
}
static bool _verify_firmware_file(dfu_context_t* ctx) {
    if (!_fw_valid(ctx)) return false;
    
    // 重新计算文件CRC32
    uint32_t calculated_crc = _calculate_file_crc32(ctx);
    mprintf("[DEBUG] 重新计算文件CRC32: 0x%08X\n", calculated_crc);
    mprintf("[DEBUG] 固件头中的CRC32: 0x%08X\n", ctx->fw_info.crc32);
    
    if (calculated_crc != ctx->fw_info.crc32) {
        mprintf("[ERROR] 文件CRC32验证失败！\n");
        return false;
    }
    
    // 检查文件大小
    uint32_t file_size = _fw_size(ctx);
    if (file_size != ctx->fw_info.fw_size) {
        mprintf("[ERROR] 文件大小不匹配：头=%u, 实际=%u\n", 
                ctx->fw_info.fw_size, file_size);
        return false;
    }
    
    mprintf("[INFO] 固件文件验证通过\n");
    return true;
}
// ====================== 公开接口实现 ======================
bool dfu_init(dfu_context_t* ctx, const char* filename) {
    if (!ctx || !filename) {
        return false;
    }

    // 清空整个上下文结构
    memset(ctx, 0, sizeof(dfu_context_t));
    
    // 初始化各个字段
    ctx->current_state = DFU_STATE_IDLE;
    ctx->last_activity_time = dfu_hal_get_tick_ms();
    ctx->filename = filename;
    ctx->max_retries = 3;
    ctx->retry_count = 0;
    
    // 正确初始化Git ID字段（4字节整数）
    ctx->current_git_id = 0;  // 直接赋值为0，不要用memset
    
    // 初始化其他指针字段
    ctx->file_handle = -1;
    ctx->error_message = NULL;
    ctx->progress_callback = NULL;
    ctx->last_resp_data = NULL;
    ctx->last_resp_data_len = 0;
    
    return true;
}

bool dfu_init_mem(dfu_context_t* ctx, const uint8_t* data, uint32_t len) {
    if (!ctx || !data || len < 72) {
        return false;
    }

    memset(ctx, 0, sizeof(dfu_context_t));

    ctx->current_state = DFU_STATE_IDLE;
    ctx->last_activity_time = dfu_hal_get_tick_ms();
    ctx->filename = NULL;
    ctx->max_retries = 3;
    ctx->retry_count = 0;

    ctx->current_git_id = 0;

    ctx->file_handle = -1;
    ctx->fw_data = data;
    ctx->fw_len = len;
    ctx->fw_pos = 0;

    ctx->error_message = NULL;
    ctx->progress_callback = NULL;
    ctx->last_resp_data = NULL;
    ctx->last_resp_data_len = 0;

    s_dfu_quiet = 0;
    s_last_pct  = 100;

    return true;
}

// ====================== OTA 模式切换 ======================
// V7 模块 UART 默认跑定位业务(CFG控制台), 直接发 DFU 帧会报 #CFG 错误。
// 参考 new_g2 cx_uwb_control.c: 用文本命令 "CFG xxx\r\n" 控制模块。
#define DFU_CMD_UART_ON    "CFG UART cmd=on\r\n"
#define DFU_CMD_OTA_HOST   "CFG OTA host=on\r\n"

// 读取并打印模块当前的所有输出(应答/横幅)
static void _drain_uart_log(void) {
    uint8_t buf[128];
    int n;
    while ((n = dfu_hal_uart_receive(buf, sizeof(buf) - 1, 100)) > 0) {
        buf[n] = '\0';
        mprintf("[OTA-MODE] %s", (char*)buf);
    }
}

void dfu_enter_ota_mode(void) {
    mprintf("Switching V7 to OTA host mode...\n");

    // 1. 确保 UART 命令控制台开启 (new_g2 开机即发这条)
    dfu_hal_uart_send((const uint8_t*)DFU_CMD_UART_ON, sizeof(DFU_CMD_UART_ON) - 1);
    dfu_hal_delay_ms(300);
    _drain_uart_log();

    // 2. 请求进入 OTA host 模式
    dfu_hal_uart_send((const uint8_t*)DFU_CMD_OTA_HOST, sizeof(DFU_CMD_OTA_HOST) - 1);
    dfu_hal_delay_ms(300);
    _drain_uart_log();

    // 3. 模块可能复位/重新初始化, 等它稳定后清掉启动横幅
    dfu_hal_delay_ms(3000);
    _drain_uart_log();
    _purge_uart_clean();

    mprintf("OTA host mode entry sequence done\n\n");
}

void dfu_process(dfu_context_t* ctx) {
    if (!ctx) {
        mprintf("[ERROR] dfu_process called with NULL context\n");
        return;
    }
    
    if (ctx->current_state == DFU_STATE_IDLE || 
        ctx->current_state == DFU_STATE_SUCCESS || 
        ctx->current_state == DFU_STATE_ERROR) {
        return;
    }
    uint32_t now = dfu_hal_get_tick_ms();
    bool success = false;

    switch (ctx->current_state) {
        case DFU_STATE_OPEN_FILE:
            if (ctx->fw_data != NULL) {
                // RAM 固件源模式: 数据已在内存中
                ctx->fw_pos = 0;
                if (ctx->fw_len > 0) {
                    ctx->current_state = DFU_STATE_PARSE_HEADER;
                } else {
                    ctx->current_state = DFU_STATE_ERROR;
                    ctx->error_message = "Empty firmware buffer";
                }
                break;
            }
            ctx->file_handle = qosa_vfs_open(ctx->filename, QOSA_VFS_O_RDONLY);
            if (ctx->file_handle >= 0) {
                // 获取文件大小
                qosa_vfs_lseek(ctx->file_handle, 0, QOSA_VFS_SEEK_END);
                ctx->file_size = qosa_vfs_lseek(ctx->file_handle, 0, QOSA_VFS_SEEK_CUR);
                qosa_vfs_lseek(ctx->file_handle, 0, QOSA_VFS_SEEK_SET);
                
                if (ctx->file_size > 0) {
                    ctx->current_state = DFU_STATE_PARSE_HEADER;
                } else {
                    qosa_vfs_close(ctx->file_handle);
                    ctx->file_handle = -1;
                    ctx->current_state = DFU_STATE_ERROR;
                    ctx->error_message = "Empty firmware file";
                }
            } else {
                ctx->current_state = DFU_STATE_ERROR;
                ctx->error_message = "Failed to open firmware file";
            }
            break;

       case DFU_STATE_PARSE_HEADER:
            if (_parse_firmware_header(ctx)) {
                _verify_firmware_file(ctx);
                ctx->current_cbid = ctx->fw_info.cbid; 
                ctx->current_chip_id = ctx->fw_info.chip_id;
                
                mprintf("\n固件文件验证:\n");
                mprintf("  文件Git ID: 0x%08X\n", ctx->fw_info.git_id);
                mprintf("  文件CRC32: 0x%08X\n", ctx->fw_info.crc32);
                mprintf("  文件大小: %u 字节\n", ctx->fw_info.fw_size);
                
                // 检查CBID是否匹配
                if (ctx->fw_info.cbid != 0x0700) {
                    mprintf("[WARN] 固件CBID(0x%04X)不匹配设备CBID(0x0700)\n", ctx->fw_info.cbid);
                }
                
                // 检查固件类型
                if (ctx->fw_info.fw_type != 2) {
                    mprintf("[ERROR] 固件类型错误，期望Application(2)，实际:%d\n", ctx->fw_info.fw_type);
                    ctx->current_state = DFU_STATE_ERROR;
                    ctx->error_message = "固件类型不匹配";
                    break;
                }
                
                ctx->current_state = DFU_STATE_DISCOVER;
                ctx->retry_count = 0;
            } else {
                if (ctx->file_handle >= 0) {
                    qosa_vfs_close(ctx->file_handle);
                    ctx->file_handle = -1;
                }
                ctx->current_state = DFU_STATE_ERROR;
                ctx->error_message = "无效的固件文件格式";
            }
            break;
        case DFU_STATE_DISCOVER:
            _purge_uart(200);
            // 使用通用参数进行发现，与Python的 find_device() 一致: cbid=0, chip_id=1
            ctx->current_cbid = 0x0000;
            ctx->current_chip_id = 0x01;
            
            success = _send_request(ctx, 0x00, NULL, 0); // REQ_CODE 0x00 为发现请求
            if (success) {
                success = _receive_response(ctx, 1000);
                if (success) {
                    // 从响应中解析设备实际参数
                    // 响应数据在 ctx->rx_buffer 中，格式为 DF01...[CBID][ChipID][0x00]...
                    uint8_t* msg = &ctx->rx_buffer[4]; // 跳过 DF01 和 PLEN
                    ctx->current_cbid = (msg[0] << 8) | msg[1]; // 设备实际的CBID
                    ctx->current_chip_id = msg[2];              // 设备实际的ChipID
                    mprintf("Discovered device: CBID=0x%04X, ChipID=%d\n", ctx->current_cbid, ctx->current_chip_id);
                    
                    ctx->current_state = DFU_STATE_GET_INFO;
                    ctx->retry_count = 0;
                }
            }
            if (!success && ++ctx->retry_count >= ctx->max_retries) {
                ctx->current_state = DFU_STATE_ERROR;
                ctx->error_message = "Failed to discover device";
            }
            break;
        case DFU_STATE_GET_INFO:
            _purge_uart(200);
            success = _send_request(ctx, REQ_GET_FW_INFO, NULL, 0);
            if (success) {
                success = _receive_response(ctx, 1000) && _parse_fw_info_response(ctx);
            }
            
            if (success) {
                // 检查是否需要升级
                uint32_t dev_git_id = (ctx->fw_info.fw_type == FW_TYPE_APPLICATION) ? 
                                      ctx->dev_info.app_git_id : ctx->dev_info.boot_git_id;
                uint32_t dev_crc32  = (ctx->fw_info.fw_type == FW_TYPE_APPLICATION) ? 
                                      ctx->dev_info.app_crc32 : ctx->dev_info.boot_crc32;
                
                if (ctx->fw_info.git_id == dev_git_id && ctx->fw_info.crc32 == dev_crc32) {
                    ctx->current_state = DFU_STATE_SUCCESS; // 已经是最新版本
                } else {
                    ctx->current_state = DFU_STATE_START_UPDATE;
                }
                ctx->retry_count = 0;
            } else if (++ctx->retry_count >= ctx->max_retries) {
                ctx->current_state = DFU_STATE_ERROR;
                ctx->error_message = "Failed to get device info";
            }
            break;

        case DFU_STATE_START_UPDATE: {
            mprintf("Starting firmware update...\n");

            // 确保已成功获取设备信息
            if (ctx->dev_info.app_git_id == 0) { // 简单检查
                ctx->error_message = "Device info not available";
                ctx->current_state = DFU_STATE_ERROR;
                break;
            }

            // 构建 Start Update 命令的 payload (12字节)
            // 格式: [当前设备App GitID(4)][当前设备App CRC32(4)][新固件总大小(4)]
            
            uint8_t payload[12];
            // 1. 当前设备App的 Git ID
            payload[0] = (ctx->fw_info.git_id >> 24) & 0xFF;
            payload[1] = (ctx->fw_info.git_id >> 16) & 0xFF;
            payload[2] = (ctx->fw_info.git_id >> 8)  & 0xFF;
            payload[3] =  ctx->fw_info.git_id        & 0xFF;
            // 2. 当前设备App的 CRC32
            payload[4] = (ctx->fw_info.crc32 >> 24) & 0xFF;
            payload[5] = (ctx->fw_info.crc32 >> 16) & 0xFF;
            payload[6] = (ctx->fw_info.crc32 >> 8)  & 0xFF;
            payload[7] =  ctx->fw_info.crc32        & 0xFF;
            // 3. 新固件的总大小
            payload[8]  = (ctx->fw_info.fw_size >> 24) & 0xFF;
            payload[9]  = (ctx->fw_info.fw_size >> 16) & 0xFF;
            payload[10] = (ctx->fw_info.fw_size >> 8)  & 0xFF;
            payload[11] =  ctx->fw_info.fw_size        & 0xFF;
            
            // 调试输出
            mprintf("[DEBUG] 使用设备当前App Git ID进行Start Update: 0x%08X\n", ctx->dev_info.app_git_id);
            mprintf("[DEBUG] 固件文件Git ID为: 0x%08X\n", ctx->fw_info.git_id);
            mprintf("[DEBUG] Building start update command payload:\n");
            mprintf("  Git ID: 0x%08X\n", ctx->fw_info.git_id);
            mprintf("  CRC32: 0x%08X\n", ctx->fw_info.crc32);
            mprintf("  Size: %u bytes (0x%08X)\n", ctx->fw_info.fw_size, ctx->fw_info.fw_size);
            mprintf("  Command code: 0x%02X (0x10 + 0x%02X)\n", 
                    REQ_START_UPDATE_BASE + ctx->fw_info.fw_type, ctx->fw_info.fw_type);
            
            // 发送开始升级命令
            uint8_t start_cmd = REQ_START_UPDATE_BASE + ctx->fw_info.fw_type;
            bool send_ok = _send_request(ctx, start_cmd, payload, sizeof(payload));
            if (!send_ok) {
                ctx->error_message = "Failed to send start update command";
                ctx->current_state = DFU_STATE_ERROR;
                break;
            }
            
            // 模拟设备重启和串口重连（增强版）
            mprintf("[INFO] Command sent. Simulating device reset/reconnect (waiting 3s)...\n");
            
            // 彻底清空接收缓冲区
            _purge_uart_clean();
            dfu_hal_delay_ms(500);
            
            // 等待设备重启
            dfu_hal_delay_ms(3000);
            
            // 设备启动后可能输出启动信息，持续清空
            mprintf("[INFO] Clearing device boot output...\n");
            uint32_t purge_start = dfu_hal_get_tick_ms();
            while ((dfu_hal_get_tick_ms() - purge_start) < 2000) {
                _purge_uart(100);
                dfu_hal_delay_ms(50);
            }
            
            // 发送同步序列（增强版）
            mprintf("[INFO] Sending synchronization sequence...\n");
            for (int i = 0; i < 15; i++) {
                dfu_hal_uart_send((uint8_t*)"\n", 1);
                dfu_hal_delay_ms(50);
                _purge_uart(30);
            }
            
            // 最后稳定等待
            dfu_hal_delay_ms(500);
            mprintf("[INFO] Reconnection phase complete. Querying update status...\n");
            
            _purge_uart_clean();
            // 查询更新状态
            bool status_ok = _send_request(ctx, REQ_GET_FW_UPDATE_STATUS, NULL, 0);
            if (!status_ok) {
                ctx->error_message = "Failed to query update status after start";
                ctx->current_state = DFU_STATE_ERROR;
                break;
            }
            
            // 等待响应
            if (!_receive_response(ctx, 5000)) {
                ctx->error_message = "No response to update status query";
                ctx->current_state = DFU_STATE_ERROR;
                break;
            }
            
            // 解析状态响应
            if (!_parse_update_status_response(ctx)) {
                ctx->error_message = "Failed to parse update status response";
                ctx->current_state = DFU_STATE_ERROR;
                break;
            }
            
            // 检查状态
            if (ctx->update_status.status != STATUS_UPLOADING || ctx->update_status.done_size != 0) {
                ctx->error_message = "Device not ready for upload after start";
                ctx->current_state = DFU_STATE_ERROR;
                break;
            }
            
            mprintf("[INFO] Update started successfully. Ready to upload fragments.\n");
            // 最后稳定等待
            dfu_hal_delay_ms(500);
            ctx->next_fragment_offset = 0;
            s_last_pct  = 100;   // 强制第一片打印一次
            s_dfu_quiet = 1;     // 进入上传: 抑制每片应答调试打印
            ctx->current_state = DFU_STATE_UPLOADING;
            break;
        }

        case DFU_STATE_UPLOADING: {
            // 检查是否已完成上传
            if (ctx->update_status.done_size >= ctx->fw_info.fw_size) {
                s_dfu_quiet = 0;
                mprintf("\n上传完成。已传输 %u 字节。\n", ctx->update_status.done_size);
                ctx->current_state = DFU_STATE_WAIT_APPLY;
                break;
            }

            // 每 5% 打印一次调试信息, 其余分片静默
            int pct_now = (ctx->fw_info.fw_size > 0) ?
                          (int)((ctx->update_status.done_size * 100) / ctx->fw_info.fw_size) : 0;
            int log_step = (pct_now / 5 != s_last_pct / 5);
            if (log_step) {
                s_last_pct = pct_now;
                mprintf("[DEBUG] 用于签名的设备App Git ID: 0x%08X\n", ctx->dev_info.app_git_id);
                mprintf("[DEBUG] 用于签名的设备App CRC32: 0x%08X\n", ctx->dev_info.app_crc32);
                mprintf("[DEBUG] 对比-固件文件 Git ID: 0x%08X\n", ctx->fw_info.git_id);
                mprintf("[DEBUG] 用于签名的设备Git CRC32: 0x%08X\n", ctx->fw_info.crc32);
            }

            // 关键修正：使用设备返回的已上传字节数作为偏移量
            uint32_t current_offset = ctx->update_status.done_size;
            
            // 计算本次上传的片段大小
            uint32_t remaining = ctx->fw_info.fw_size - current_offset;
            uint32_t this_frag_size = (remaining > DFU_MAX_FRAGMENT_SIZE) ? DFU_MAX_FRAGMENT_SIZE : remaining;
            
            // 从固件源读取数据
            _fw_seek(ctx, current_offset);
            int read = _fw_read(ctx, ctx->fragment_buffer, this_frag_size);
            
            if (read != this_frag_size) {
                ctx->error_message = "从文件读取固件片段失败";
                ctx->current_state = DFU_STATE_ERROR;
                break;
            }
            
            // 构建上传片段命令的payload
            uint8_t payload[4 + 4 + 4 + DFU_MAX_FRAGMENT_SIZE];
            int payload_pos = 0;
            
            // 1. Git ID (4字节) - 必须与Start Update命令中的签名一致！
            payload[payload_pos++] = (ctx->fw_info.git_id >> 24) & 0xFF;
            payload[payload_pos++] = (ctx->fw_info.git_id >> 16) & 0xFF;
            payload[payload_pos++] = (ctx->fw_info.git_id >> 8) & 0xFF;
            payload[payload_pos++] = ctx->fw_info.git_id & 0xFF;

            // 2. CRC32 (4字节) - 必须与Start Update命令中的签名一致！
            payload[payload_pos++] = (ctx->fw_info.crc32 >> 24) & 0xFF;
            payload[payload_pos++] = (ctx->fw_info.crc32 >> 16) & 0xFF;
            payload[payload_pos++] = (ctx->fw_info.crc32 >> 8) & 0xFF;
            payload[payload_pos++] = ctx->fw_info.crc32 & 0xFF;
            
            // 3. 偏移量 (4字节，大端序) - 使用设备返回的done_size
            payload[payload_pos++] = (current_offset >> 24) & 0xFF;
            payload[payload_pos++] = (current_offset >> 16) & 0xFF;
            payload[payload_pos++] = (current_offset >> 8) & 0xFF;
            payload[payload_pos++] = current_offset & 0xFF;
            
            // 4. 固件数据
            memcpy(&payload[payload_pos], ctx->fragment_buffer, this_frag_size);
            payload_pos += this_frag_size;
            
            // 显示进度 (仅每5%一条)
            if (log_step) {
                mprintf("上传: %u/%u 字节 (%d%%)\n", current_offset, ctx->fw_info.fw_size, pct_now);
                mprintf("[DEBUG] 发送片段: 偏移 %u, 大小 %u, Git ID: 0x%08X\n",
                        current_offset, this_frag_size, ctx->fw_info.git_id);
            }
            
            // 发送上传片段命令
            bool send_ok = _send_request(ctx, REQ_UPLOAD_FW_FRAGMENT, payload, payload_pos);
            if (!send_ok) {
                ctx->error_message = "发送片段上传命令失败";
                ctx->current_state = DFU_STATE_ERROR;
                break;
            }
            
            // 等待响应
            if (!_receive_response(ctx, 15000)) {  // 增加到15秒超时
                ctx->error_message = "片段上传无响应";
                ctx->current_state = DFU_STATE_ERROR;
                break;
            }
            
            dfu_hal_delay_ms(1);
            // 解析状态响应
            if (!_parse_update_status_response(ctx)) {
                ctx->error_message = "解析更新状态失败";
                ctx->current_state = DFU_STATE_ERROR;
                break;
            }
            
            dfu_hal_delay_ms(1);
            // 检查状态
            // 检查状态
            if (ctx->update_status.status == STATUS_UPLOADING) {
                // 状态正常，仍在“上传中”，继续循环即可
                // 无需任何操作，状态机将在下一轮循环中继续处理
            } else if (ctx->update_status.status == STATUS_UPLOAD_COMPLETE) {
                // 状态为“上传完成”，正确切换至下一状态
                mprintf("[INFO] 固件上传完成。准备应用更新。\n");
                ctx->current_state = DFU_STATE_WAIT_APPLY;
            } else {
                // 其他状态码视为异常
                mprintf("\n片段上传后状态异常: 0x%02X\n", ctx->update_status.status);
                ctx->current_state = DFU_STATE_ERROR;
                break;
            }
            
            break;
        }

        case DFU_STATE_WAIT_APPLY: {
            uint8_t payload[8];
            payload[0] = (ctx->fw_info.git_id >> 24) & 0xFF;
            payload[1] = (ctx->fw_info.git_id >> 16) & 0xFF;
            payload[2] = (ctx->fw_info.git_id >> 8) & 0xFF;
            payload[3] = ctx->fw_info.git_id & 0xFF;
            payload[4] = (ctx->fw_info.crc32 >> 24) & 0xFF;
            payload[5] = (ctx->fw_info.crc32 >> 16) & 0xFF;
            payload[6] = (ctx->fw_info.crc32 >> 8) & 0xFF;
            payload[7] = ctx->fw_info.crc32 & 0xFF;

            success = _send_request(ctx, REQ_CHECK_AND_APPLY, payload, sizeof(payload));
            if (success) {
                // 关闭文件
                if (ctx->file_handle >= 0) {
                    qosa_vfs_close(ctx->file_handle);
                    ctx->file_handle = -1;
                }
                
                dfu_hal_delay_ms(3000); // 等待设备重启
                ctx->current_state = DFU_STATE_VERIFY;
                ctx->last_activity_time = dfu_hal_get_tick_ms();
                ctx->retry_count = 0;
            } else {
                if (++ctx->retry_count >= ctx->max_retries) {
                    ctx->current_state = DFU_STATE_ERROR;
                    ctx->error_message = "Failed to send apply command";
                }
            }
            break;
        }

        case DFU_STATE_VERIFY:
            _purge_uart(200);
            success = _send_request(ctx, REQ_GET_FW_INFO, NULL, 0);
            if (success && _receive_response(ctx, 2000) && _parse_fw_info_response(ctx)) {
                uint32_t dev_git_id = (ctx->fw_info.fw_type == FW_TYPE_APPLICATION) ? 
                                      ctx->dev_info.app_git_id : ctx->dev_info.boot_git_id;
                uint32_t dev_crc32  = (ctx->fw_info.fw_type == FW_TYPE_APPLICATION) ? 
                                      ctx->dev_info.app_crc32 : ctx->dev_info.boot_crc32;

                if (dev_git_id == ctx->fw_info.git_id && dev_crc32 == ctx->fw_info.crc32) {
                    ctx->current_state = DFU_STATE_SUCCESS;
                } else if ((now - ctx->last_activity_time) > 10000) {
                    ctx->current_state = DFU_STATE_ERROR;
                    ctx->error_message = "Verify timeout";
                }
            } else if ((now - ctx->last_activity_time) > 10000) {
                ctx->current_state = DFU_STATE_ERROR;
                ctx->error_message = "No response after apply";
            }
            break;

        default:
            break;
    }

    ctx->last_activity_time = now;
}

dfu_state_t dfu_get_state(const dfu_context_t* ctx) {
    return ctx ? ctx->current_state : DFU_STATE_ERROR;
}

const char* dfu_get_error(const dfu_context_t* ctx) {
    if (ctx && ctx->current_state == DFU_STATE_ERROR) {
        return ctx->error_message ? ctx->error_message : "Unknown error";
    }
    return NULL;
}

void dfu_set_progress_callback(dfu_context_t* ctx, void (*callback)(uint32_t, uint32_t)) {
    if (ctx) {
        ctx->progress_callback = callback;
    }
}