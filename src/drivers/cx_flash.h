#ifndef __CX_FLASH_H__
#define __CX_FLASH_H__

#include "cx_system.h"

extern void cx_read_flash_params(_system_setings *sysset);
extern void cx_save_flash_params(_system_setings *sysset);

extern void cx_list_dir(const char *file_path);

#endif
