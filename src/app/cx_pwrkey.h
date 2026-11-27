#ifndef CX_PWRKEY_H
#define CX_PWRKEY_H

#include "qosa_sys.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Initializes PWRKEY polling/long-press shutdown service.
 * Creates internal timers and starts polling.
 *
 * @return QOSA_OK on success, otherwise error code from qosa_timer_create/start.
 */
int cx_pwrkey_service_init(void);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* CX_PWRKEY_H */
