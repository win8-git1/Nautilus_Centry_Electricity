#include "bsp_rc_t.h"
/*
H7内存分区的首地址 我记不住，也没必要记住，这里写下来，使用时方便对照
//频率高，DMA不能访问
//正常定义是结构体一般在这里面
TCM : 紧密耦合内存
	ITCM   (指令)  : 0x0000 0000    大小 64kb
	DTCM  （数据） : 0x2000 0000    大小 128kb
//频率低   DMA能访问 DMA要搬运的数组一般定义在这里面
SRAM 
    AXI_SRAM  大小：128Kbytes 起始地址：0x2400 0000
    SRAM1     大小  16Kbytes  起始地址： 0x3000 0000 
	SRAM2     大小  16Kbytes 起始地址：0x3000 4000
	SRAM4     大小  16Kbytes，起始地址为0x3800 0000,
*/
/*
*
DMA自动把数据把内存中的数据跟外界进行交互，debug看到的是cpu实际读取的数据
*
*/
/*
*brief: 以c板的遥控器接收初始化和huC0Mo的示例教程编写，开启遥控器接收的DMA双缓冲区
*param1 :串口的句柄结构体
*param2 ：缓冲区1的首地址（数组)
*param2 ：缓冲区2的首地址（数组)
*param2 ： 接收缓冲区大小
*return :void 
*/
void Double_Buffer_Init(UART_HandleTypeDef *huart,uint8_t *rx_buf1,uint8_t *rx_buf2,uint32_t rx_lenth)
{
	huart->RxEventType=HAL_UART_RXEVENT_IDLE;
	huart->ReceptionType=HAL_UART_RECEPTION_TOIDLE;
	huart->RxXferSize=rx_lenth;
	//对uart的控制寄存3 的第6位 置1，使能DMA接收
	SET_BIT(huart->Instance->CR3,USART_CR3_DMAR);
	//对uart的控制寄存器1的第4位 置1，使能空闲中断(usart)
	//中断寄存器
	//huart->Instance->ISR
	SET_BIT(huart->Instance->CR1,USART_CR1_IDLEIE);
	//
	__HAL_UART_ENABLE_IT(huart,UART_IT_IDLE);
	/**
	 * 
	 *
	 * 这里使用HAL库一次封装的库函数__HAL_DMA_DISABLE来关闭DMA，查看该函数的定义后发现是将DMA 数据流 x 配置寄存器 (DMA_SxCR) 中的EN位置0，
	 * 用一个do while 来判断 CR寄存器中的EN位是否置0，如果置0，退出循环。
	***
	**/
	do
	{
		__HAL_DMA_DISABLE(huart->hdmarx);
	}while((( DMA_Stream_TypeDef *)(huart->hdmarx->Instance))->CR & DMA_SxCR_EN);
	//RDR寄存器：串口数据接收寄存器，这里将该寄存器的地址复制到dma外设寄存器的地址，DMA读取该地址，数据寄存器中的值搬运到内存缓冲区中
	(( DMA_Stream_TypeDef *)(huart->hdmarx->Instance))->PAR=(uint32_t)&huart->Instance->RDR;
	(( DMA_Stream_TypeDef *)(huart->hdmarx->Instance))->M0AR=(uint32_t)rx_buf1;
	(( DMA_Stream_TypeDef *)(huart->hdmarx->Instance))->M1AR=(uint32_t)rx_buf2;
	(( DMA_Stream_TypeDef *)(huart->hdmarx->Instance))->NDTR=rx_lenth;
	/*dma控制寄存器开启双缓冲区
	- 启用时，DMA使用两个内存缓冲区（M0AR和M1AR）进行数据传输
    - 禁用时，DMA只使用一个内存缓冲区（M0AR）
    */
	SET_BIT((( DMA_Stream_TypeDef *)(huart->hdmarx->Instance))->CR,DMA_SxCR_DBM);
	//
	do
	{
		__HAL_DMA_ENABLE(huart->hdmarx);
    }while(((( DMA_Stream_TypeDef *)(huart->hdmarx->Instance))->CR & DMA_SxCR_EN)==0);
}
//void usart1_init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)
//{

//    //enable the DMA transfer for the receiver and tramsmit request
//    //使能DMA串口接收和发送
//    SET_BIT(huart1.Instance->CR3, USART_CR3_DMAR);
//    SET_BIT(huart1.Instance->CR3, USART_CR3_DMAT);

//    //enalbe idle interrupt
//    //使能空闲中断
//    __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);

//    //disable DMA
//    //失效DMA
//    __HAL_DMA_DISABLE(&hdma_usart1_rx);
//    
//    while(hdma_usart1_rx.Instance->CR & DMA_SxCR_EN)
//    {
//        __HAL_DMA_DISABLE(&hdma_usart1_rx);
//    }

//    __HAL_DMA_CLEAR_FLAG(&hdma_usart1_rx, DMA_LISR_TCIF1);

//    hdma_usart1_rx.Instance->PAR = (uint32_t) & (USART1->DR);
//    //memory buffer 1
//    //内存缓冲区1
//    hdma_usart1_rx.Instance->M0AR = (uint32_t)(rx1_buf);
//    //memory buffer 2
//    //内存缓冲区2
//    hdma_usart1_rx.Instance->M1AR = (uint32_t)(rx2_buf);
//    //data length
//    //数据长度
//    __HAL_DMA_SET_COUNTER(&hdma_usart1_rx, dma_buf_num);

//    //enable double memory buffer
//    //使能双缓冲区
//    SET_BIT(hdma_usart1_rx.Instance->CR, DMA_SxCR_DBM);

//    //enable DMA
//    //使能DMA
//    __HAL_DMA_ENABLE(&hdma_usart1_rx);

//    //disable DMA
//    //失效DMA
//    __HAL_DMA_DISABLE(&hdma_usart1_rx);

//    while(hdma_usart1_rx.Instance->CR & DMA_SxCR_EN)
//    {
//        __HAL_DMA_DISABLE(&hdma_usart1_rx);
//    }

//    hdma_usart1_rx.Instance->PAR = (uint32_t) & (USART1->DR);

//}
/*
这里直接调用HAL库生成的双缓冲区函数来进行双缓冲区配置
*/
void HAL_Double_Buffer_Init(UART_HandleTypeDef *huart,uint8_t *hal_rx_buf1,uint8_t *hal_rx_buf2,uint32_t hal_rx_lenth)
{
	huart->ReceptionType=HAL_UART_RECEPTION_TOIDLE;
	huart->RxEventType=HAL_UART_RXEVENT_IDLE  ;
	huart->RxXferSize=hal_rx_lenth;
	SET_BIT(huart->Instance->CR3,USART_CR3_DMAR);
	SET_BIT(huart->Instance->CR1,USART_CR1_IDLEIE);
	__HAL_UART_ENABLE_IT(huart,UART_IT_IDLE);
	HAL_DMAEx_MultiBufferStart(huart->hdmarx,(uint32_t)&huart->Instance->RDR,(uint32_t)hal_rx_buf1,(uint32_t)hal_rx_buf2,hal_rx_lenth);
}
//void 
