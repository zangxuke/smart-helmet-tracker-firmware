/**  @file
  cx_led_task.h

  @brief
  This file handles LED indicator control for CX tracker application.
  Supports dual-color LED (green + red) for status indication:
  - Network searching (blink)
  - Data sending (short blink)
  - Battery level display (color coded)
*/

/*================================================================
  Copyright (c) 2020 Quectel Wireless Solution, Co., Ltd.  All Rights Reserved.
  Quectel Wireless Solution Proprietary and Confidential.
=================================================================*/

#ifndef CX_LED_TASK_H
#define CX_LED_TASK_H

#include "qosa_sys.h"

#ifdef __cplusplus
extern "C" {
#endif

/*========================================================================
 *  LED Status Flags (bitmask)
 *========================================================================*/

#define CX_LED_SEARCH_NET_FLAG          1           /* Bit 0: Network searching */
#define CX_LED_SEND_DATA_NET_FLAG       (1 << 1)    /* Bit 1: Sending data */
#define CX_LED_BAT_PLAY_FLAG            (1 << 2)    /* Bit 2: Battery level display */
#define CX_LED_LOWPOWER_FLAG            (1 << 3)    /* Bit 3: Low power warning */

/*========================================================================
 *  Variable Definition
 *========================================================================*/

extern qosa_msgq_t cx_led_queue;

/*========================================================================
 *  Function Definition
 *========================================================================*/

/**
 * Initialize LED task
 * Creates message queue and task for handling LED status indication
 */
extern void cx_led_task_init(void);

/**
 * Set LED status flag
 * @param status - One of CX_LED_SEARCH_NET_FLAG / CX_LED_SEND_DATA_NET_FLAG / CX_LED_BAT_PLAY_FLAG
 * @param flag   - 1=set, 0=clear
 */
extern void cx_set_led_status(int status, int flag);

/**
 * LED task main function
 * @param arg - Task argument pointer (unused)
 */
extern void cx_led_key_task_func(void *arg);

#ifdef __cplusplus
} /*"C" */
#endif

#endif /* CX_LED_TASK_H */
