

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


#ifndef _CX_UART_CMD_H__
#define _CX_UART_CMD_H__



#ifdef __cplusplus
extern "C" {
#endif

#include "ql_type.h"


extern void cx_uart_cmd_parse(char *r_data, int read_len,int index);

#ifdef __cplusplus
} /*"C" */
#endif

#endif /* _CX_SYSTEM_H__ */