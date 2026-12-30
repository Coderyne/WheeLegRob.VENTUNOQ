#ifndef APP_STATUS_H
#define APP_STATUS_H

#ifdef __cplusplus
extern "C"
{
#endif

#include "tx_api.h"

/* 从 ThreadX 字节池分配线程栈。 */
UINT App_Status_Init(VOID *memory_ptr);

VOID App_Status_CDC_Activate(VOID *cdc_acm_instance);

VOID App_Status_CDC_Deactivate(VOID);

#ifdef __cplusplus
}
#endif

#endif
