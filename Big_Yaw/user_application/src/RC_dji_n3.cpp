#include "bsp_rc_t.h"
#include "RC_dji_n3.hpp"
//串口1
#if CMAKE_VERSION
uint8_t __attribute__ ((section(".RAM_D1"), aligned(32))) Dji_N3_rx_buf_1[N3_BUF_LENTH];
uint8_t __attribute__ ((section(".RAM_D1"), aligned(32))) Dji_N3_rx_buf_2[N3_BUF_LENTH];
#else

#endif
RC_dji_n3_c Centry_Dji_n3(&huart1);
/* 全局对象的构造函数由 __libc_init_array 在 main() 之前调用，
而串口外设的句柄在未初始化之前是完全能空的，在此之前初始化双缓冲区会直接进errorfault，
因此构造函数只传入对应串口的指针
 */
RC_dji_n3_c:: RC_dji_n3_c(UART_HandleTypeDef *what_huart)
{
    this->target_uart=what_huart;
}
void RC_dji_n3_c::Init(void)
{
    #if HAL_RC_INIT
    HAL_Double_Buffer_Init(this->target_uart,Dji_N3_rx_buf_1,Dji_N3_rx_buf_2,N3_BUF_LENTH);
    #else
    Double_Buffer_Init(this->target_uart,Dji_N3_rx_buf_1,Dji_N3_rx_buf_2,N3_BUF_LENTH);
    #endif
}
//用c的函数封装cpp
extern "C" void Dji_N3_rc_Init(void)
{
    Centry_Dji_n3.Init();
}
void RC_dji_n3_c::User_UART_RX_Handler(void)
{
	static uint16_t this_time_cnt_number=0;
    /* 外设初始化完成前收到中断直接丢弃，避免解引用空的 DMA 句柄 */
    if(this->target_uart == NULL || this->target_uart->hdmarx == NULL)
    {
        return;
    }
	//__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE)
	if(__HAL_UART_GET_FLAG(this->target_uart,UART_FLAG_IDLE))
	{
		/*DMA的控制寄存器： DMA_SxCR_CT位z在双缓冲模式下，DMA_SxCR_CT为1时，调用缓冲区2
		DMA_SxCR_CT为0时，调用缓冲区1
		*/
		//communication_frame_rate_update(DBUS_TOE);
		if((((DMA_Stream_TypeDef *)this->target_uart->hdmarx->Instance)->CR & DMA_SxCR_CT)==RESET)
		{
			//HAL_UART_AbortReceive();
			__HAL_DMA_DISABLE(this->target_uart->hdmarx);
				//	ppp++;
			((DMA_Stream_TypeDef *)this->target_uart->hdmarx->Instance)->CR |=DMA_SxCR_CT;
			//记录当次数据长度
			this_time_cnt_number=N3_BUF_LENTH-((DMA_Stream_TypeDef *)this->target_uart->hdmarx->Instance)->NDTR;
			//重新设定数据长度
			//__HAL_DMA_SET_COUNTER(huart5.hdmarx,SBUS_RX_BUF);
			((DMA_Stream_TypeDef *)this->target_uart->hdmarx->Instance)->NDTR=N3_BUF_LENTH;
			__HAL_DMA_ENABLE(this->target_uart->hdmarx);
			if(this_time_cnt_number==N3_DATA_LENTH)
			{
				SCB_InvalidateDCache_by_Addr((uint8_t*)Dji_N3_rx_buf_1, N3_BUF_LENTH);
                this->Dji_N3_Decode(Dji_N3_rx_buf_1);
			}
		}
		else
		{
			//HAL_UART_AbortReceive();
			__HAL_DMA_DISABLE(this->target_uart->hdmarx);
			((DMA_Stream_TypeDef *)this->target_uart->hdmarx->Instance)->CR &=(~DMA_SxCR_CT);
			//记录当次数据长度
			this_time_cnt_number=N3_BUF_LENTH-((DMA_Stream_TypeDef *)this->target_uart->hdmarx->Instance)->NDTR;
			//重新设定数据长度
			//__HAL_DMA_SET_COUNTER(huart5.hdmarx,SBUS_RX_BUF);
			((DMA_Stream_TypeDef *)this->target_uart->hdmarx->Instance)->NDTR=N3_BUF_LENTH;
			__HAL_DMA_ENABLE(this->target_uart->hdmarx);
			if(this_time_cnt_number==N3_DATA_LENTH)
			{
				SCB_InvalidateDCache_by_Addr((uint8_t *)Dji_N3_rx_buf_2, N3_BUF_LENTH);
                this->Dji_N3_Decode(Dji_N3_rx_buf_2);
			}
		}
	}
}
void RC_dji_n3_c::Dji_N3_Decode(uint8_t *data_buf)
{

}
extern "C" void USART1_IRQHandler(void)
{
    /* USER CODE BEGIN USART1_IRQn 0 */
    Centry_Dji_n3.User_UART_RX_Handler();
    /* USER CODE END USART1_IRQn 0 */
    HAL_UART_IRQHandler(&huart1);
    /* USER CODE BEGIN USART1_IRQn 1 */
    /* USER CODE END USART1_IRQn 1 */
}
// void Dji_n3_rc_Init()
// {

// }
