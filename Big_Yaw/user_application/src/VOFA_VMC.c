/*
 * @Author: 赵立祥
 * @Date: 2026-11-10 17:54:51
 * @LastEditors: zlaolixiang 1637938206@qq.com
 * @LastEditTime: 2026-12-29 21:59:10
 * @Telephone: 13356347292
 * @QQ: 1637938206
 * @Description: VOFA,USB和串口打印
 */
#include "VOFA_VMC.h"
#include "usart.h"
#include "cmsis_os2.h"
#include "Can_Receive.h"
#include "usbd_def.h"
#include "main.h"
#include "tim.h"
#include "ins_task.h"
#include "chassis_ctrl.h"
extern pid_alg chassis_ins;
__attribute__ ((section(".RAM_D1"), aligned(32))) vofa_tx_package_8_t package_8;
__attribute__ ((section(".RAM_D1"), aligned(32))) vofa_tx_package_4_t package_4;
__attribute__ ((section(".RAM_D1"), aligned(32))) vofa_tx_package_2_t package_2;
//
__attribute__ ((section(".RAM_D1"), aligned(32))) uint8_t serial_plot_tx_buf[64];
static inline void VOFA_Set_Tail(unsigned char *tail)
{
    tail[0] = 0x00;
    tail[1] = 0x00;
    tail[2] = 0x80;
    tail[3] = 0x7f;
}
static inline void Serial_plot_Set_Head(unsigned char *tail)
{
    tail[0] = 0XAA;
    tail[1] = 0XBB;
}
void Vofa_Init(void)
{
	VOFA_Set_Tail(package_2.tail);
	VOFA_Set_Tail(package_4.tail);
	VOFA_Set_Tail(package_8.tail);
	Serial_plot_Set_Head(serial_plot_tx_buf);
	HAL_TIM_Base_Start_IT(&htim17);
	HAL_TIM_Base_Start_IT(&htim16);
}
USBD_StatusTypeDef statue_usb;
HAL_StatusTypeDef print_state;
extern int key_flag;
float val=0;
void Start_Vofa_Task(void *argument)
{

	for(;;)
	{

		vTaskDelete(NULL);
		osDelay(1);
	}
}
int aaa=0;
//1ms为周期发
void User_Vofa_Transmit_callback(TIM_HandleTypeDef *htim)
{
	if(htim->Instance==TIM17)
	{
		aaa++;
		VOFA_Tx_Data_4(chassis_ins.tot_out,chassis_ins.fed,chassis_ins.set,0);
	}
}
//串口打印线发送
void VOFA_Tx_Data_2(float data1,float data2)
{
	package_2.channel[0]=data1;
	package_2.channel[1]=data2;
	SCB_CleanDCache_by_Addr((uint8_t *)&package_2,sizeof(package_2));
	print_state=(HAL_StatusTypeDef)HAL_UART_Transmit_DMA(&huart7,(uint8_t *)&package_2, sizeof(package_2));
}


void VOFA_Tx_Data_4(float data1,float data2,float data3,float data4)
{
	package_4.channel[0]=data1;
	package_4.channel[1]=data2;
	package_4.channel[2]=data3;
	package_4.channel[3]=data4;
	SCB_CleanDCache_by_Addr((uint8_t *)&package_4,sizeof(package_4));
	print_state=(HAL_StatusTypeDef)HAL_UART_Transmit_DMA(&huart7,(uint8_t *) &package_4, sizeof(package_4));
}
void VOFA_Tx_Data_8(float data1,float data2,float data3,float data4,float data5,float data6,float data7,float data8)
{
    package_8.channel[0]=data1;
	package_8.channel[1]=data2;
	package_8.channel[2]=data3;
	package_8.channel[3]=data4;
	package_8.channel[4]=data5;
	package_8.channel[5]=data6;
	package_8.channel[6]=data7;
	package_8.channel[7]=data8;
	SCB_CleanDCache_by_Addr((uint8_t *)&package_8,sizeof(package_8));
	print_state=(HAL_StatusTypeDef)HAL_UART_Transmit_DMA(&huart7,(uint8_t *) &package_8, sizeof(package_8));
}

/*usb虚拟串口发送*/
void VOFA_Tx_Data_2_USB(float data1,float data2)
{
	package_2.channel[0]=data1;
	package_2.channel[1]=data2;
	statue_usb=(USBD_StatusTypeDef)CDC_Transmit_HS((uint8_t *) &package_2, sizeof(package_2));
}

void VOFA_Tx_Data_4_USB(float data1,float data2,float data3,float data4)
{
	package_4.channel[0]=data1;
	package_4.channel[1]=data2;
	package_4.channel[2]=data3;
	package_4.channel[3]=data4;
	statue_usb=(USBD_StatusTypeDef)CDC_Transmit_HS((uint8_t *) &package_4, sizeof(package_4));
}

void VOFA_Tx_Data_8_USB(float data1,float data2,float data3,float data4,float data5,float data6,float data7,float data8)
{
    package_8.channel[0]=data1;
	package_8.channel[1]=data2;
	package_8.channel[2]=data3;
	package_8.channel[3]=data4;
	package_8.channel[4]=data5;
	package_8.channel[5]=data6;
	package_8.channel[6]=data7;
	package_8.channel[7]=data8;
	statue_usb=(USBD_StatusTypeDef)CDC_Transmit_HS((uint8_t *) &package_8, sizeof(package_8));
}
//
void Serial_Plot_Tx_Data_8_usb(float data1,float data2,float data3,float data4,float data5,float data6,float data7,float data8)
{
	memcpy(serial_plot_tx_buf+2,&data1,4);
	memcpy(serial_plot_tx_buf+6,&data2,4);
	memcpy(serial_plot_tx_buf+10,&data3,4);
	memcpy(serial_plot_tx_buf+14,&data4,4);
	memcpy(serial_plot_tx_buf+18,&data5,4);
	memcpy(serial_plot_tx_buf+22,&data6,4);
	memcpy(serial_plot_tx_buf+26,&data7,4);
	memcpy(serial_plot_tx_buf+30,&data8,4);
	statue_usb=(USBD_StatusTypeDef)CDC_Transmit_HS((uint8_t *) &serial_plot_tx_buf,34);
}
void Serial_Plot_Tx_Data_4_usb(float data1,float data2,float data3,float data4)
{
     memcpy(serial_plot_tx_buf+2,&data1,4);
	memcpy(serial_plot_tx_buf+6,&data2,4);
	memcpy(serial_plot_tx_buf+10,&data3,4);
	memcpy(serial_plot_tx_buf+14,&data4,4);
	statue_usb=(USBD_StatusTypeDef)CDC_Transmit_HS((uint8_t *) &serial_plot_tx_buf,18);
}
void Serial_Plot_Tx_Data_2_usb(float data1,float data2)
{
	memcpy(serial_plot_tx_buf+2,&data1,4);
	memcpy(serial_plot_tx_buf+6,&data2,4);
	statue_usb=(USBD_StatusTypeDef)CDC_Transmit_HS((uint8_t *) &serial_plot_tx_buf, 10);
}
void Serial_Plot_Tx_Data_12_usb(float data1,float data2,float data3,float data4,
							float data5,float data6,float data7,float data8,
							float data9,float data10,float data11,float data12
							)
{
	memcpy(serial_plot_tx_buf+2,&data1,4);
	memcpy(serial_plot_tx_buf+6,&data2,4);
	memcpy(serial_plot_tx_buf+10,&data3,4);
	memcpy(serial_plot_tx_buf+14,&data4,4);
	memcpy(serial_plot_tx_buf+18,&data5,4);
	memcpy(serial_plot_tx_buf+22,&data6,4);
	memcpy(serial_plot_tx_buf+26,&data7,4);
	memcpy(serial_plot_tx_buf+30,&data8,4);
	memcpy(serial_plot_tx_buf+34,&data9,4);
	memcpy(serial_plot_tx_buf+38,&data10,4);
	memcpy(serial_plot_tx_buf+42,&data11,4);
	memcpy(serial_plot_tx_buf+46,&data12,4);
	statue_usb=(USBD_StatusTypeDef)CDC_Transmit_HS((uint8_t *) &serial_plot_tx_buf, 50);
}
//
void Serial_Plot_Tx_Data_8(float data1,float data2,float data3,float data4,float data5,float data6,float data7,float data8)
{
	memcpy(serial_plot_tx_buf+2,&data1,4);
	memcpy(serial_plot_tx_buf+6,&data2,4);
	memcpy(serial_plot_tx_buf+10,&data3,4);
	memcpy(serial_plot_tx_buf+14,&data4,4);
	memcpy(serial_plot_tx_buf+18,&data5,4);
	memcpy(serial_plot_tx_buf+22,&data6,4);
	memcpy(serial_plot_tx_buf+26,&data7,4);
	memcpy(serial_plot_tx_buf+30,&data8,4);
	SCB_CleanDCache_by_Addr((uint8_t *)&serial_plot_tx_buf,sizeof(serial_plot_tx_buf));
	print_state=(HAL_StatusTypeDef)HAL_UART_Transmit_DMA(&huart7,(uint8_t *) &serial_plot_tx_buf,34);
}
void Serial_Plot_Tx_Data_4(float data1,float data2,float data3,float data4)
{
    memcpy(serial_plot_tx_buf+2,&data1,4);
	memcpy(serial_plot_tx_buf+6,&data2,4);
	memcpy(serial_plot_tx_buf+10,&data3,4);
	memcpy(serial_plot_tx_buf+14,&data4,4);
	SCB_CleanDCache_by_Addr((uint8_t *)&serial_plot_tx_buf,sizeof(serial_plot_tx_buf));
	print_state=(HAL_StatusTypeDef)HAL_UART_Transmit_DMA(&huart7,(uint8_t *) &serial_plot_tx_buf,18);
}
void Serial_Plot_Tx_Data_2(float data1,float data2)
{
	memcpy(serial_plot_tx_buf+2,&data1,4);
	memcpy(serial_plot_tx_buf+6,&data2,4);
	SCB_CleanDCache_by_Addr((uint8_t *)&serial_plot_tx_buf,sizeof(serial_plot_tx_buf));
	print_state=(HAL_StatusTypeDef)HAL_UART_Transmit_DMA(&huart7,(uint8_t *) &serial_plot_tx_buf,10);
}
void Serial_Plot_Tx_Data_12(float data1,float data2,float data3,float data4,
							float data5,float data6,float data7,float data8,
							float data9,float data10,float data11,float data12
							)
{
	memcpy(serial_plot_tx_buf+2,&data1,4);
	memcpy(serial_plot_tx_buf+6,&data2,4);
	memcpy(serial_plot_tx_buf+10,&data3,4);
	memcpy(serial_plot_tx_buf+14,&data4,4);
	memcpy(serial_plot_tx_buf+18,&data5,4);
	memcpy(serial_plot_tx_buf+22,&data6,4);
	memcpy(serial_plot_tx_buf+26,&data7,4);
	memcpy(serial_plot_tx_buf+30,&data8,4);
	memcpy(serial_plot_tx_buf+34,&data9,4);
	memcpy(serial_plot_tx_buf+38,&data10,4);
	memcpy(serial_plot_tx_buf+42,&data11,4);
	memcpy(serial_plot_tx_buf+46,&data12,4);
	SCB_CleanDCache_by_Addr((uint8_t *)&serial_plot_tx_buf,sizeof(serial_plot_tx_buf));
	print_state=(HAL_StatusTypeDef)HAL_UART_Transmit_DMA(&huart7,(uint8_t *) &serial_plot_tx_buf,50);
}
