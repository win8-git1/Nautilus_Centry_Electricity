/*
 * @Author: 赵立祥
 * @Date: 2026-11-10 17:54:51
 * @LastEditors: 赵立祥
 * @LastEditTime: 2026-11-23 23:44:08
 * @Telephone: 13356347292
 * @QQ: 1637938206
 * @Description: Do not edit
 */
#include "Can_Receive.h"
#include "bsp_can.h"
#include "fdcan.h"
/*

*/
void Can_filter_init(void)
{
    //can1:fifo0:
	FDCAN_FilterTypeDef FDCAN1_filiter_handle;
	FDCAN_FilterTypeDef FDCAN1_extend_filter_handle;
    FDCAN1_filiter_handle.IdType=FDCAN_STANDARD_ID;//   标准id
    FDCAN1_filiter_handle.FilterIndex=0; //过滤器编号，0~MAX MAX的值在初始化里面设置
    FDCAN1_filiter_handle.FilterConfig=FDCAN_FILTER_TO_RXFIFO0; //将数据存到fifo0
	FDCAN1_filiter_handle.FilterType=FDCAN_FILTER_MASK;//设置过滤模式，这里s掩码模式，不同模式下ID1，ID2的功能不一样
   // HAL_FDCAN_ConfigInterruptLines
	/*
	掩码规则：（FilterID2 & rx_id）==（FilterID2 & FilterID1)
	FilterID2只要配置为0，则不会硬件过滤任何id，我们采用软件手动过滤方式
	*/
    FDCAN1_filiter_handle.FilterID1=0x000000;
    FDCAN1_filiter_handle.FilterID2=0x000000;

	FDCAN1_extend_filter_handle.IdType=FDCAN_EXTENDED_ID;//   扩展ID
    FDCAN1_extend_filter_handle.FilterIndex=0;
    FDCAN1_extend_filter_handle.FilterType=FDCAN_FILTER_MASK;
    FDCAN1_extend_filter_handle.FilterConfig=FDCAN_FILTER_TO_RXFIFO0;
    FDCAN1_extend_filter_handle.FilterID1=0x000000;
    FDCAN1_extend_filter_handle.FilterID2=0x000000;
	//全局过滤器配置
	HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
	if(	HAL_FDCAN_ConfigFilter(&hfdcan1,&FDCAN1_filiter_handle) != HAL_OK)//几乎所有的HAL库函数的返回值都是HAL_StatusTypeDef的递归类型，可以有选择地根据去进行错误保护或者调试
	{
		Error_Handler();
	}
	if(	HAL_FDCAN_ConfigFilter(&hfdcan1,&FDCAN1_extend_filter_handle) != HAL_OK)//几乎所有的HAL库函数的返回值都是HAL_StatusTypeDef的递归类型，可以有选择地根据去进行错误保护或者调试
	{
		Error_Handler();
	}
    // HAL_FDCAN_EnableTxDelayCompensation(&hfdcan1);
    // HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan1,10,10);
   // HAL_FDCAN_ConfigInterruptLines(&hfdcan1,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,FDCAN_INTERRUPT_LINE0);
    HAL_FDCAN_ActivateNotification(&hfdcan1,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,0);
    HAL_FDCAN_Start(&hfdcan1);

    //这里的中断类型是fifo接受到新数据时触发，fifo满了之后但你没有取走数据，则不会接受新数据，则不会触发中断，
    //can2:fifo1
    FDCAN_FilterTypeDef FDCAN2_filiter_handle;
	FDCAN_FilterTypeDef FDCAN2_extend_filter_handle;
	//过滤标准帧
    FDCAN2_filiter_handle.IdType=FDCAN_STANDARD_ID;//   标准id
    FDCAN2_filiter_handle.FilterIndex=0;
    FDCAN2_filiter_handle.FilterType=FDCAN_FILTER_MASK;
    FDCAN2_filiter_handle.FilterConfig=FDCAN_FILTER_TO_RXFIFO1;
    FDCAN2_filiter_handle.FilterID1=0x000000;
    FDCAN2_filiter_handle.FilterID2=0x000000;
	//过滤扩展帧
	FDCAN2_extend_filter_handle.IdType=FDCAN_EXTENDED_ID;//   标准id
    FDCAN2_extend_filter_handle.FilterIndex=0;
    FDCAN2_extend_filter_handle.FilterType=FDCAN_FILTER_MASK;
    FDCAN2_extend_filter_handle.FilterConfig=FDCAN_FILTER_TO_RXFIFO1;
    FDCAN2_extend_filter_handle.FilterID1=0x000000;
    FDCAN2_extend_filter_handle.FilterID2=0x000000;

    HAL_FDCAN_ConfigGlobalFilter( &hfdcan2,FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
    if( HAL_FDCAN_ConfigFilter(&hfdcan2,&FDCAN2_filiter_handle)!= HAL_OK )
	{
		Error_Handler();
	}
	if( HAL_FDCAN_ConfigFilter(&hfdcan2,&FDCAN2_extend_filter_handle)!= HAL_OK )
	{
		Error_Handler();
	}
    // HAL_FDCAN_EnableTxDelayCompensation(&hfdcan2);
    // HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan2,10,10);
   //	HAL_FDCAN_ConfigInterruptLines(&hfdcan2,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,FDCAN_INTERRUPT_LINE1);
    HAL_FDCAN_ActivateNotification(&hfdcan2,FDCAN_IT_RX_FIFO1_NEW_MESSAGE,0);
    HAL_FDCAN_Start(&hfdcan2);

    //can3:fifo0
    FDCAN_FilterTypeDef FDCAN3_filiter_handle;
	FDCAN_FilterTypeDef FDCAN3_extend_filter_handle;
    FDCAN3_filiter_handle.IdType=FDCAN_STANDARD_ID;//   标准id
    FDCAN3_filiter_handle.FilterIndex=0;
    FDCAN3_filiter_handle.FilterType=FDCAN_FILTER_MASK;
    FDCAN3_filiter_handle.FilterConfig=FDCAN_FILTER_TO_RXFIFO0;
    FDCAN3_filiter_handle.FilterID1=0x000000;
    FDCAN3_filiter_handle.FilterID2=0x000000;

	FDCAN3_extend_filter_handle.IdType=FDCAN_EXTENDED_ID;//   扩展ID
    FDCAN3_extend_filter_handle.FilterIndex=0;
    FDCAN3_extend_filter_handle.FilterType=FDCAN_FILTER_MASK;
    FDCAN3_extend_filter_handle.FilterConfig=FDCAN_FILTER_TO_RXFIFO0;
    FDCAN3_extend_filter_handle.FilterID1=0x000000;
    FDCAN3_extend_filter_handle.FilterID2=0x000000;

    HAL_FDCAN_ConfigGlobalFilter(&hfdcan3,FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
	if( HAL_FDCAN_ConfigFilter(&hfdcan3,&FDCAN3_filiter_handle) != HAL_OK)
	{
		Error_Handler();
	}
	if( HAL_FDCAN_ConfigFilter(&hfdcan3,&FDCAN3_extend_filter_handle)!= HAL_OK )
	{
		Error_Handler();
	}
  //  HAL_FDCAN_ConfigInterruptLines(&hfdcan3,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,FDCAN_INTERRUPT_LINE0);
    HAL_FDCAN_ActivateNotification(&hfdcan3,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,0);
    HAL_FDCAN_EnableTxDelayCompensation(&hfdcan3);
    HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan3,17,17);
     //5M速率以上该配置必须开！！,在FDCANStart之前开
     /*从CSDN上面看了很多文章，都没有说这个offset为什么这样配
     基本公式是： offset= 数据段预分频* 相位缓冲段 ,第二个参数和第一个保持一致我的数据段预分频是1，seg1是17*/
    HAL_FDCAN_Start(&hfdcan3);
    //
    Can_Tx_Init(&can1_tx_handle,&hfdcan1);
    Can_Tx_Init(&can2_tx_handle,&hfdcan2);
    Can_Tx_Init(&can3_tx_handle,&hfdcan3);
    //
    Object_Head_Init(&Steer_Motor_current.basic_can_head,7);
    Object_Head_Init(&speed_Motor_current.basic_can_head,0X200);
    Object_Head_Init(&Big_Yaw_Motor_Torque.basic_can_head,1);
    Object_Head_Init(&super_cap_tx.basic_can_head,4);
    Object_Fdcan_Head_Init(&board_to_board_data.fd_can_head,0x300);
}
