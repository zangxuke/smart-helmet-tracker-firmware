/**  @file
  cx_key_task.h

  @brief
  This file is used to handle key events (SOS and AMR buttons) for CX tracker application.

*/

/*================================================================
  Copyright (c) 2020 Quectel Wireless Solution, Co., Ltd.  All Rights Reserved.
  Quectel Wireless Solution Proprietary and Confidential.
=================================================================*/
/*=================================================================

                        EDIT HISTORY FOR MODULE

This section contains comments describing changes made to the module.
Notice that changes are listed in reverse chronological order.

WHEN              WHO         WHAT, WHERE, WHY
------------     -------     -------------------------------------------------------------------------------

=================================================================*/


#ifndef CX_KEY_TASK_H
#define CX_KEY_TASK_H

#include "qosa_sys.h"

#ifdef __cplusplus
extern "C" {
#endif


/*========================================================================
 *  Variable Definition
 *========================================================================*/

/**
 * Key message queue handle
 * Used to pass messages between key interrupt handling and tasks
 */
extern qosa_msgq_t cx_key_queue;
extern qosa_msgq_t cx_replay_key_queue;
extern qosa_msgq_t cx_event_key_queue;
extern qosa_msgq_t cx_audio_key_queue;

/**
 * SOS key continuous press counter
 * Records the number of consecutive SOS key presses in a short time for debouncing and special function triggering
 */
extern unsigned key_sos_down_up_cnt;
extern qosa_uint8_t g_is_audio_on;

/*========================================================================
 *  Function Definition
 *========================================================================*/

/**
 * Initialize key processing task
 * Creates message queue and task for handling SOS and AMR button events
 */
extern void cx_key_task_init(void);

/**
 * Key task main function
 * @param arg - Task argument pointer (unused)
 */
extern void cx_key_task_func(void *arg);

#ifdef __cplusplus
} /*"C" */
#endif

#endif /* CX_KEY_TASK_H */
