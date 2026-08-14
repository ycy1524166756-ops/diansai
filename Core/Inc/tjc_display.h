#ifndef TJC_DISPLAY_H
#define TJC_DISPLAY_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

/* 初始化串口屏：开启接收中断，并让复位后的首屏进入page0。 */
void TJC_Init(UART_HandleTypeDef *huart);
/* 刷新测量数值；收到1T/3T命令后重画一次波形并保持。 */
void TJC_Update(void);

#ifdef __cplusplus
}
#endif

#endif
