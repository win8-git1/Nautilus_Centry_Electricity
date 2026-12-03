#include "ws2812.h"
#include "cmsis_os2.h"
#include "spi.h"
#define ONE_FRAME  0xF0
#define ZERO_FRAME 0xC0
//#define ONE_FRAME  0x78
//#define ZERO_FRAME 0x60
uint8_t read_key=0;

/* WS2812 一帧 = 24 字节 GRB 数据 + 100 字节低电平锁存，
   必须用【一次】DMA 连续发完，中途不能再起第二次传输。
   SPI6 走 BDMA，而 BDMA 只能访问 SRAM4(.RAM_D3)，所以整块缓冲必须放这里。
   另外 .RAM_D3 在链接脚本里是 NOLOAD，上电内容随机，每次都要显式写满。 */
__attribute__ ((section(".RAM_D3"), aligned(32))) uint8_t ws2813_tx_buf[24 + 100];

int dubug_ws2812=0;
uint8_t red_number=10;
uint8_t blue_number=40;
uint8_t green_number=35;
//BDMA_IFCR
#define KEY_CTRL
#undef  KEY_CTRL

void ws2812_show_number_DMA(uint8_t red,uint8_t green,uint8_t blue)
{
    uint32_t tickstart;

    /* 1) 24 字节 GRB 数据 */
	for(int i=0;i<8;i++)
    {
        ws2813_tx_buf[7-i]=(((green>>i)&0x01) ? ONE_FRAME : ZERO_FRAME)>>1;
        ws2813_tx_buf[15-i]=(((red>>i)&0x01)  ? ONE_FRAME : ZERO_FRAME)>>1;
        ws2813_tx_buf[23-i]=(((blue>>i)&0x01) ? ONE_FRAME : ZERO_FRAME)>>1;
    }

    /* 2) 100 字节锁存区必须显式清零（.RAM_D3 是 NOLOAD，上电是随机值） */
    for (int i = 24; i < (int)sizeof(ws2813_tx_buf); i++)
    {
        ws2813_tx_buf[i] = 0x00;
    }

    /* 3) 等上一帧发完，必须带超时。
          原来是无超时死等 hdmatx->State，DMA 一卡死 LED 任务就永远出不来。 */
    tickstart = HAL_GetTick();
    while (hspi6.State != HAL_SPI_STATE_READY)
    {
        if ((HAL_GetTick() - tickstart) > 10U)
        {
            return;
        }
    }
    /* 4) 一次 DMA 发完整帧（数据 + 锁存）。
          原代码连发两次 Transmit_DMA，第二次在 BUSY_TX 时直接返回，
          锁存帧根本没发出去，还会把 SPI 句柄状态搞坏。 */
    SCB_CleanDCache_by_Addr((uint8_t *)&ws2813_tx_buf,sizeof(ws2813_tx_buf));
    (void)HAL_SPI_Transmit_DMA(&hspi6, ws2813_tx_buf, (uint16_t)sizeof(ws2813_tx_buf));
}
//
void ws2812_Show_Number(uint8_t red,uint8_t green,uint8_t blue)
{
    uint8_t zero = 0x00;   /* 阻塞发送由 CPU 读取，放栈上没问题 */

	for(int i=0;i<8;i++)
    {
        ws2813_tx_buf[7-i]=(((green>>i)&0x01) ? ONE_FRAME : ZERO_FRAME)>>1;
        ws2813_tx_buf[15-i]=(((red>>i)&0x01)  ? ONE_FRAME : ZERO_FRAME)>>1;
        ws2813_tx_buf[23-i]=(((blue>>i)&0x01) ? ONE_FRAME : ZERO_FRAME)>>1;
	}
    while(hspi6.State !=HAL_SPI_STATE_READY)
    {
        ;
    }
	HAL_SPI_Transmit(&hspi6, ws2813_tx_buf,24,0xffff);
    for(int j=0;j<100;j++)
    {
		HAL_SPI_Transmit(&hspi6,&zero,1,0xffff);
    }
}
