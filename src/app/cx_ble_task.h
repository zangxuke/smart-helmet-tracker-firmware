#ifndef CX_BLE_TASK_H
#define CX_BLE_TASK_H 

#include "qosa_sys.h"
#include "cx_bt_zdzt.h"

#ifdef __cplusplus
extern "C" {
#endif


/*========================================================================
 *  Variable Definition
 *========================================================================*/

extern qosa_task_t ble_task;
extern qosa_msgq_t ble_queue;


/*========================================================================
 *  function Definition
 *========================================================================*/

extern int cx_ble_task_init(void);
extern void cx_ble_process_pthread(void *arg);

#ifdef __cplusplus
} /*"C" */
#endif

#endif // CX_BLE_TASK_H