#ifndef RC_DJI_N3_HPP
#define RC_DJI_N3_HPP
#include "main.h"
#include "usart.h"
#define HAL_RC_INIT 1
#define CMAKE_VERSION 1
#define N3_DATA_LENTH 21

#define N3_BUF_LENTH 42
//extern void User_UART_RX_Handler(UART_HandleTypeDef *what_huart);
//extern void Dji_N3_rtc_init(UART_HandleTypeDef *what_huart);
typedef struct
{
float temp;
}RC_dji_n3_data_t;

class RC_dji_n3_c
{
private :
    void Dji_N3_Decode(uint8_t *data_buf);
    UART_HandleTypeDef * target_uart;
public :
    void User_UART_RX_Handler(void);
    void Init(void);
    RC_dji_n3_c(UART_HandleTypeDef *what_huart);
    RC_dji_n3_data_t RC_dji_n3_data;
    /* data */
};

extern RC_dji_n3_c Centry_Dji_n3;
#endif
