#ifndef BSP_RC_T_H
#define BSP_RC_T_H
//加上这个，如果当前代码是由c++编译，那么__cplusplus宏就会被定义
#ifdef __cplusplus
extern "C" {
#endif
#include "main.h"
#include "usart.h"
extern void Double_Buffer_Init(UART_HandleTypeDef *huart,uint8_t *rx_buf1,uint8_t *rx_buf2,uint32_t rx_lenth);
extern void HAL_Double_Buffer_Init(UART_HandleTypeDef *huart,uint8_t *hal_rx_buf1,uint8_t *hal_rx_buf2,uint32_t hal_rx_lenth);
/* USART1(DBUS) 的 DMA 双缓冲启动，必须在 MX_DMA_Init / MX_USART1_UART_Init 之后调用 */
extern void Dji_N3_rc_Init(void);

#ifdef __cplusplus
}
#endif
#endif
