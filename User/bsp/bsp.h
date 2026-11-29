#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* USER INCLUDE BEGIN */

/* USER INCLUDE END */

/* USER DEFINE BEGIN */
/* 虚拟串口收到一包数据后置位的任务标志 */
#define SIGNAL_BSP_USB_BUF_RECV (1u << 0)
/* USER DEFINE END */

#define BSP_OK (0)
#define BSP_ERR (-1)
#define BSP_ERR_NULL (-2)
#define BSP_ERR_INITED (-3)
#define BSP_ERR_NO_DEV (-4)
#define BSP_ERR_TIMEOUT (-5)

/* USER FUNCTION BEGIN */

/* USER FUNCTION END */

#ifdef __cplusplus
}
#endif
