#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "qosa_sys.h"
#include "qosa_log.h"
#include "qosa_virtual_file.h"
#include "qosa_dev.h"
#include "qcm_file_api.h"

#include "cx_uart.h"

#include "cx_flash.h"
#include "cx_system.h"


//DISK info:
//"UFS:" for internal nor flash
//"SD:" for SD card
//"EXNAND:" for external nand flash

#define C_ROOT_PATH         "./"

#define FILEPATH            "./sys_config.bin"

//////////////////////////////////////////////////////////

void cx_list_dir(const char *file_path)
{
    static int s_list_depth = 0;
    QOSA_VFS_DIR             *dir = QOSA_NULL;                 // Directory handle
    struct qosa_vfs_dirent_t *entry = QOSA_NULL;               // Directory entry information storage
    struct qosa_vfs_stat_t    st = {0};                        // File status information storage
    qosa_int64_t              size = 0;                        // Directory total size storage
    qosa_int32_t              ret = 0;                         // Function return value
    char                      child[QOSA_VFS_PATH_MAX] = {0};  // Subdirectory absolute path

    // Open test directory "./testdir"
    dir = qosa_vfs_opendir(file_path);
    if (dir == QOSA_NULL)
    {
        mprintf("dir open err=%d\r\n", qosa_get_errno());
        return;
    }

    // Loop through each item in the directory
    while ((entry = qosa_vfs_readdir(dir)) != QOSA_NULL)
    {
        // Output the name of the current directory entry
        mprintf("%s\n", entry->d_name);

        // Check if it's a regular file
        if (entry->d_type == QOSA_VFS_DT_REG)
        {
            char path[1024] = {0};

            qosa_snprintf(path, sizeof(path), "%s/%s", file_path, entry->d_name);

            if (qosa_vfs_stat(path, &st) == -1)
            {
                mprintf("stat fail: %s\r\n", path);
            }
            else
            {
                mprintf("File name: %s\t", path);
                mprintf("File size: %ld bytes\t", (long)st.st_size);
                mprintf("File mode: %o\t", (int)st.st_mode);
            }
        }
        else if (entry->d_type == QOSA_VFS_DT_DIR)
        {
            qosa_memset(child, 0, sizeof(child));
            qosa_snprintf(child, sizeof(child), "%s/%s", file_path, entry->d_name);
            size = qosa_vfs_dir_total_size(child);
            mprintf("Dir name: [%s],[%s]\t", entry->d_name, child);
            qosa_int32_t high = 0;
            qosa_int32_t low = 0;
            high = ((size >> 32) & 0xFFFFFFFF);
            low = (size & 0xFFFFFFFF);
            mprintf("Dir size: %d,%d bytes\t", high, low);
            if (s_list_depth < 2)
            {
                s_list_depth++;
                cx_list_dir(child);
                s_list_depth--;
            }
        }
    }
    ret = qosa_vfs_closedir(dir);
    mprintf("close ret=%d\r\n", ret);

}

void cx_read_flash_params(_system_setings* sysset)
{
    int fp;
    fp = qosa_vfs_open(FILEPATH, QOSA_VFS_O_RDWR);
    if (fp < 0)
    {
        mprintf("qosa_vfs_open rb+ fail:%d\r\n",fp);
        fp = qosa_vfs_open(FILEPATH, QOSA_VFS_O_RDWR | QOSA_VFS_O_CREAT);
        if (fp < 0)
        {
            mprintf(" file wb+ cx_load_defualt_cfg\r\n");
            cx_load_defualt_cfg(0);
            qosa_vfs_lseek(fp, 0, QOSA_VFS_SEEK_SET);
            qosa_vfs_write(fp, sysset, sizeof(_system_setings));
            qosa_vfs_close(fp);
        }else
        {
            mprintf(" file wb+ cx_load_defualt_cfg\r\n");
        }
        cx_list_dir(C_ROOT_PATH);
    }
    else
    {
        qosa_vfs_lseek(fp, 0, QOSA_VFS_SEEK_SET);
        qosa_vfs_read(fp, sysset, sizeof(_system_setings));
        if(PARAM_VERSION != sysset->version)
        {
            mprintf(" version error\r\n");
            cx_load_defualt_cfg(1);
            qosa_vfs_lseek(fp, 0, QOSA_VFS_SEEK_SET);
            qosa_vfs_write(fp, sysset, sizeof(_system_setings));
        }
        /* fall 阈值补丁式初始化: 旧固件出厂时三个值均为 0 且从未被配置,
           升级后仅当三者全为 0 才写入默认阈值 30/20/50 并回存 Flash,
           服务端下发过非零值的设备保持下发值不变, 其他参数不受影响 */
        if (sysset->fall_h == 0 && sysset->fall_fs == 0 && sysset->fall_ac == 0)
        {
            sysset->fall_h = 30;
            sysset->fall_fs = 20;
            sysset->fall_ac = 50;
            qosa_vfs_lseek(fp, 0, QOSA_VFS_SEEK_SET);
            qosa_vfs_write(fp, sysset, sizeof(_system_setings));
            mprintf(" fall init 30,20,50\r\n");
        }
        /* MQTT重连参数补丁式初始化: 旧固件这些字段为 0 且从未被配置, 升级后写入
           new_g2 同款默认值; work/silent_reconnect_timeout 为 0 会参与取模(get reconnect
           周期), 必须先补齐避免除零。服务端下发过非零值的设备保持原值 */
        if ((sysset->work_reconnect_timeout == 0) ||
            (sysset->silent_reconnect_timeout == 0))
        {
            if (sysset->work_reconnect_timeout == 0)   sysset->work_reconnect_timeout = 120;
            if (sysset->silent_reconnect_timeout == 0) sysset->silent_reconnect_timeout = 600;
            if (sysset->min_csq_work_reconnect == 0)   sysset->min_csq_work_reconnect = 10;
            if (sysset->min_csq_silent_reconnect == 0) sysset->min_csq_silent_reconnect = 13;
            if (sysset->min_csq_resend == 0)           sysset->min_csq_resend = 15;
            qosa_vfs_lseek(fp, 0, QOSA_VFS_SEEK_SET);
            qosa_vfs_write(fp, sysset, sizeof(_system_setings));
            mprintf(" reconnect param init 120,600,10,13,15\r\n");
        }
        /* 静默超时默认值 300s -> 60s 迁移: 仅迁移从未被平台下发改过、仍为旧默认
           (300 或上一版误设的 30)的设备; 下发下限为 60s, 服务端下发过其他合法值
           的设备保持下发值不变 */
        if ((sysset->silent_timeout == 300) || (sysset->silent_timeout == 30))
        {
            sysset->silent_timeout = 60;
            qosa_vfs_lseek(fp, 0, QOSA_VFS_SEEK_SET);
            qosa_vfs_write(fp, sysset, sizeof(_system_setings));
            mprintf(" silent_timeout -> 60\r\n");
        }
        qosa_vfs_close(fp);
    }
}

void cx_save_flash_params(_system_setings* sysset)
{
    int fp;
    
    fp = qosa_vfs_open(FILEPATH, QOSA_VFS_O_RDWR);
    if (fp >= 0 )
    {
        qosa_vfs_lseek(fp, 0, QOSA_VFS_SEEK_SET);
        qosa_vfs_write(fp, sysset, sizeof(_system_setings));
        qosa_vfs_fsync(fp);
        qosa_vfs_close(fp);
    }else
    {
        mprintf("save file is error\r\n");
        cx_list_dir(C_ROOT_PATH);
    }
}
