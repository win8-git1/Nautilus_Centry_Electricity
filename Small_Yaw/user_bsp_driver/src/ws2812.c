/*
 * @Author: Nautilus_zhaolixiang 1637938206@qq.com
 * @Date: 2026-11-10 18:58:21
 * @LastEditors: Nautilus_zhaolixiang 1637938206@qq.com
 * @LastEditTime: 2026-12-17 21:09:13
 * @FilePath: \Small_Yaw\user_bsp_driver\src\ws2812.c
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#include "ws2812.h"
#include "cmsis_os2.h"
#include "spi.h"
#define ONE_FRAME  0xF0
#define ZERO_FRAME 0xC0
//#define ONE_FRAME  0x78
//#define ZERO_FRAME 0x60
uint8_t read_key=0;

__attribute__ ((section(".RAM_D3"), aligned(32))) uint8_t ws2813_tx_buf[24 + 100];

int dubug_ws2812=0;
uint8_t red_number=10;
uint8_t blue_number=40;
uint8_t green_number=35;
//BDMA_IFCR
#define KEY_CTRL 1

void ws2812_show_number_DMA(uint8_t red,uint8_t green,uint8_t blue)
{
    uint32_t tickstart;
    //24 字节 GRB 数据
	for(int i=0;i<8;i++)
    {
        ws2813_tx_buf[7-i]=(((green>>i)&0x01) ? ONE_FRAME : ZERO_FRAME)>>1;
        ws2813_tx_buf[15-i]=(((red>>i)&0x01)  ? ONE_FRAME : ZERO_FRAME)>>1;
        ws2813_tx_buf[23-i]=(((blue>>i)&0x01) ? ONE_FRAME : ZERO_FRAME)>>1;
    }

    //100 字节锁存区
    for (int i = 24; i < (int)sizeof(ws2813_tx_buf); i++)
    {
        ws2813_tx_buf[i] = 0x00;
    }

    tickstart = HAL_GetTick();
    if(hspi6.State != HAL_SPI_STATE_READY)
    {
        return;
    }
    SCB_CleanDCache_by_Addr((uint8_t *)&ws2813_tx_buf,sizeof(ws2813_tx_buf));
    HAL_SPI_Transmit_DMA(&hspi6, ws2813_tx_buf, (uint16_t)sizeof(ws2813_tx_buf));
}
//
void ws2812_Show_Number(uint8_t red,uint8_t green,uint8_t blue)
{
    uint8_t zero = 0x00;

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
