

/*================================================================
  Copyright (c) 2021, Quectel Wireless Solutions Co., Ltd. All rights reserved.
  Quectel Wireless Solutions Proprietary and Confidential.
=================================================================*/
    
/*=================================================================

						EDIT HISTORY FOR MODULE

This section contains comments describing changes made to the module.
Notice that changes are listed in reverse chronological order.

WHEN			  WHO		  WHAT, WHERE, WHY
------------	 -------	 -------------------------------------------------------------------------------

=================================================================*/


#ifndef _CX_FOTA_FTP_H__
#define _CX_FOTA_FTP_H__



#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef struct
{
    uint8_t FTP_SVR_ADDR[60];
    uint8_t FTP_SVR_PATH[60];
    uint8_t FTP_USER_NAME[60];
    uint8_t FTP_PASSWORD[60];
    uint8_t FTP_FILENAME[60];
} FOTAINFO;

extern FOTAINFO fotainfo;
extern void cx_fota_ftp_app(void);
extern int cx_fota_net_active(uint8_t sim_id, int pdp_id);

#ifdef __cplusplus
} /*"C" */
#endif

#endif /* _CX_SYSTEM_H__ */