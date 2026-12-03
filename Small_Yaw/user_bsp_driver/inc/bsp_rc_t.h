#ifndef BSP_RC_T_H
#define BSP_RC_T_H
#include "main.h"
#include "usart.h"
extern void Double_Buffer_Init(UART_HandleTypeDef *huart,uint8_t *rx_buf1,uint8_t *rx_buf2,uint32_t rx_lenth);
extern void HAL_Double_Buffer_Init(UART_HandleTypeDef *huart,uint8_t *hal_rx_buf1,uint8_t *hal_rx_buf2,uint32_t hal_rx_lenth);

#endif
