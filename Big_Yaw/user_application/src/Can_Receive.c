/*
 * @Author: 赵立祥
 * @Date: 2026-11-16 14:20:31
 * @LastEditors: Nautilus_zhaolixiang 1637938206@qq.com
 * @LastEditTime: 2026-12-13 21:34:38
 * @Telephone: 13356347292
 * @QQ: 1637938206
 * @Description: H7can总线收发封装库，支持freertos队列入队和战队统一的can信号收发形式
 *
 *  Copyright (c) 2026 by 赵立祥, All Rights Reserved.
 */
#include "Can_Receive.h"
#include "bsp_transmit.h"
#include "string.h"
#include "SuperCAP.h"
#include "FreeRTOS.h"
#include "tim.h"
#include "detect.h"
uint8_t can1_rx_buf_stand[8];
uint8_t can3_rx_buf_stand[8];
uint8_t can2_rx_buf_stand[8];
uint8_t can1_rx_buf_fd[64];
uint8_t can3_rx_buf_fd[64];
uint8_t can2_rx_buf_fd[64];
/*以下为变量定义区*/
fdcan_tx_message_handel can1_tx_handle;
//can2
fdcan_tx_message_handel can2_tx_handle;
//can3
fdcan_tx_message_handel can3_tx_handle;
//
QueueHandle_t can1_tx_queue;
QueueHandle_t can2_tx_queue;
QueueHandle_t can3_tx_queue;
//
void Can_Tx_Init(fdcan_tx_message_handel *the_can_handle,FDCAN_HandleTypeDef * the_can)
{
	the_can_handle->hfdcan=the_can;
	the_can_handle->basic_can_head.IdType=FDCAN_STANDARD_ID;
	the_can_handle->basic_can_head.TxFrameType=FDCAN_DATA_FRAME;
	the_can_handle->basic_can_head.DataLength=FDCAN_DLC_BYTES_8;
	the_can_handle->basic_can_head.ErrorStateIndicator=FDCAN_ESI_ACTIVE;
	the_can_handle->basic_can_head.BitRateSwitch=FDCAN_BRS_OFF;
	the_can_handle->basic_can_head.FDFormat=FDCAN_CLASSIC_CAN;
	the_can_handle->basic_can_head.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
	the_can_handle->basic_can_head.MessageMarker=0;
	//	以下为fdcan模式下的仲裁场和控制场的配置

    the_can_handle->fd_can_head.IdType=FDCAN_STANDARD_ID;  //标准ID  or  扩展ID
    the_can_handle->fd_can_head.TxFrameType=FDCAN_DATA_FRAME;     //数据帧 /  远程帧
    the_can_handle->fd_can_head.DataLength=FDCAN_DLC_BYTES_64;                    //单帧大小 DLC
    the_can_handle->fd_can_head.ErrorStateIndicator=FDCAN_ESI_ACTIVE;    //不知，不管他,问了一下AI 这个只有在FD帧格式下有用
    the_can_handle->fd_can_head.BitRateSwitch=FDCAN_BRS_ON;           //是否开启波特率切换
    the_can_handle->fd_can_head.FDFormat=FDCAN_FD_CAN;     //经典CAN 还是 CAN_FD
    the_can_handle->fd_can_head.TxEventFifoControl=FDCAN_NO_TX_EVENTS;   //是否记录发送信息
    the_can_handle->fd_can_head.MessageMarker=0; //跟上面的连锁，上面关闭则该项无意义
	memset(the_can_handle->tx_buf_can_fd,0,sizeof(the_can_handle->tx_buf_can_fd));

	memset(the_can_handle->tx_buf_can_stand,0,sizeof(the_can_handle->tx_buf_can_stand));

}
//创建的can发送队列
void Creat_can_tx_queue(void)
{
	taskENTER_CRITICAL(); // 进入临界区
	//标准帧
    can1_tx_queue = xQueueCreate(CAN1_TX_QUEUE_LENTH, sizeof(stand_can_frame_t));
    can2_tx_queue = xQueueCreate(CAN2_TX_QUEUE_LENTH, sizeof(stand_can_frame_t));
	//FD帧
    can3_tx_queue = xQueueCreate(CAN3_TX_QUEUE_LENTH, sizeof(FD_can_frame_t));
   taskEXIT_CRITICAL(); //退出临界区
    if (can1_tx_queue == NULL || can2_tx_queue == NULL || can3_tx_queue == NULL)
	{
		Error_Handler();
	}
	else
	{
		xEventGroupSetBits(system_event,CAN_QUEUE_IF_CREATED);
	}
}
int if_tx=0;
void Can_Timer_Callback(TIM_HandleTypeDef *htim)
{
	if(htim->Instance==TIM16)
	{
		if_tx++;
		CAN1_Timer_Callback();
		CAN2_Timer_Callback();
		CAN3_Timer_Callback();
	}
}
void CAN1_Timer_Callback(void)
{
    stand_can_frame_t SendCanTxMsg;
	if(HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1)==0)
	{
		return;
	}
	//
    if (xQueueReceiveFromISR(can1_tx_queue, &SendCanTxMsg, 0)) //
    {
        //
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &SendCanTxMsg.basic_can_head, SendCanTxMsg.tx_buf_can_stand) != HAL_OK)
        {
            if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &SendCanTxMsg.basic_can_head, SendCanTxMsg.tx_buf_can_stand) != HAL_OK)
            {
                HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &SendCanTxMsg.basic_can_head, SendCanTxMsg.tx_buf_can_stand);
            }
        }
    }
}
void CAN2_Timer_Callback(void)
{
    stand_can_frame_t SendCanTxMsg;
	if(HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2)==0)
	{
		return;
	}
	//
    if (xQueueReceiveFromISR(can2_tx_queue, &SendCanTxMsg, 0)) //
    {
        //
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &SendCanTxMsg.basic_can_head, SendCanTxMsg.tx_buf_can_stand) != HAL_OK)
        {
            if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &SendCanTxMsg.basic_can_head, SendCanTxMsg.tx_buf_can_stand) != HAL_OK)
            {
                HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &SendCanTxMsg.basic_can_head, SendCanTxMsg.tx_buf_can_stand);
            }
        }
    }
}
void CAN3_Timer_Callback(void)
{
    FD_can_frame_t SendCanTxMsg;
	//判断发送队列里是否还有空位
	if(HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan3)==0)
	{
		return;
	}
	//
    if (xQueueReceiveFromISR(can3_tx_queue, &SendCanTxMsg, 0)) //
    {
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &SendCanTxMsg.fd_can_head, SendCanTxMsg.tx_buf_can_fd) != HAL_OK)
        {
            if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &SendCanTxMsg.fd_can_head, SendCanTxMsg.tx_buf_can_fd) != HAL_OK)
            {
                HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &SendCanTxMsg.fd_can_head, SendCanTxMsg.tx_buf_can_fd);
            }
        }
    }
}
void  Push_StandCan_Frame_To_Queue(stand_can_frame_t *object_motor ,uint8_t CAN_NUMBER)
{
	switch (CAN_NUMBER)
	{
		case CAN1_NUMBER:
		{
			xQueueSend(can1_tx_queue,object_motor,0);
			break;
		}
        case CAN2_NUMBER:
		{
			xQueueSend(can2_tx_queue,object_motor,0);
			break;
		}
		case CAN3_NUMBER:
		{
			//该代码配成了FDCAN，不匹配，直接返回
			return ;
		}
		default:
		{
			return ;
		}
	}
}
void  Push_FD_Can_Frame_To_Queue(FD_can_frame_t *object_motor ,uint8_t CAN_NUMBER)
{
	switch (CAN_NUMBER)
	{
		case CAN3_NUMBER:
		{
			xQueueSend(can3_tx_queue,object_motor,0);
			return ;
		}
		default:
		{
			return ;
		}
	}
}
void Push_Dji_Motor_current_to_queue(uint8_t CAN_NUMBER,uint16_t ID_range,int16_t v1,int16_t v2,int16_t v3,int16_t v4)
{
	stand_can_frame_t the_can_handle;
	the_can_handle.basic_can_head.Identifier=ID_range;
	the_can_handle.basic_can_head.IdType=FDCAN_STANDARD_ID;
	the_can_handle.basic_can_head.TxFrameType=FDCAN_DATA_FRAME;
	the_can_handle.basic_can_head.DataLength=FDCAN_DLC_BYTES_8;
	the_can_handle.basic_can_head.ErrorStateIndicator=FDCAN_ESI_ACTIVE;
	the_can_handle.basic_can_head.BitRateSwitch=FDCAN_BRS_OFF;
	the_can_handle.basic_can_head.FDFormat=FDCAN_CLASSIC_CAN;
	the_can_handle.basic_can_head.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
	the_can_handle.basic_can_head.MessageMarker=0;

	the_can_handle.tx_buf_can_stand[0] = (v1>>8)&0xff;
	the_can_handle.tx_buf_can_stand[1] =    (v1)&0xff;
	the_can_handle.tx_buf_can_stand[2] = (v2>>8)&0xff;
	the_can_handle.tx_buf_can_stand[3] =    (v2)&0xff;
	the_can_handle.tx_buf_can_stand[4] = (v3>>8)&0xff;
	the_can_handle.tx_buf_can_stand[5] =    (v3)&0xff;
	the_can_handle.tx_buf_can_stand[6] = (v4>>8)&0xff;
	the_can_handle.tx_buf_can_stand[7] =    (v4)&0xff;
	Push_StandCan_Frame_To_Queue(&the_can_handle,CAN_NUMBER);
}
void Push_DM_Motor_MIT_To_queue(uint8_t CAN_NUMBER,uint16_t ID_range,float _pos, float _vel, float _KP, float _KD, float _torq)
{
	uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
    pos_tmp = float_to_uint(_pos,  P_MIN,  P_MAX, 16);
    vel_tmp = float_to_uint(_vel,  V_MIN,  V_MAX, 12);
    kp_tmp  = float_to_uint(_KP,  KP_MIN, KP_MAX, 12);
    kd_tmp  = float_to_uint(_KD,  KD_MIN, KD_MAX, 12);
    tor_tmp = float_to_uint(_torq, T_MIN,  T_MAX, 12);
    //避免参数过大电机进入保护模式
    if(_torq>=33)
      _torq = 33.0f;
    if(_torq<=-33)
      _torq = -33.0f;
	stand_can_frame_t the_can_handle;
	the_can_handle.basic_can_head.Identifier=ID_range;
	the_can_handle.basic_can_head.IdType=FDCAN_STANDARD_ID;
	the_can_handle.basic_can_head.TxFrameType=FDCAN_DATA_FRAME;
	the_can_handle.basic_can_head.DataLength=FDCAN_DLC_BYTES_8;
	the_can_handle.basic_can_head.ErrorStateIndicator=FDCAN_ESI_ACTIVE;
	the_can_handle.basic_can_head.BitRateSwitch=FDCAN_BRS_OFF;
	the_can_handle.basic_can_head.FDFormat=FDCAN_CLASSIC_CAN;
	the_can_handle.basic_can_head.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
	the_can_handle.basic_can_head.MessageMarker=0;
    the_can_handle.tx_buf_can_stand[0] = (pos_tmp >> 8);
    the_can_handle.tx_buf_can_stand[1] = pos_tmp;
    the_can_handle.tx_buf_can_stand[2] = (vel_tmp >> 4);
    the_can_handle.tx_buf_can_stand[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
    the_can_handle.tx_buf_can_stand[4] = kp_tmp;
    the_can_handle.tx_buf_can_stand[5] = (kd_tmp >> 4);
    the_can_handle.tx_buf_can_stand[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
    the_can_handle.tx_buf_can_stand[7] = tor_tmp;

	Push_StandCan_Frame_To_Queue(&the_can_handle,CAN_NUMBER);
}
void Push_DM_Motor_Enable_To_queue(uint8_t CAN_NUMBER,uint8_t ID_range)
{
	stand_can_frame_t the_can_handle;
	the_can_handle.basic_can_head.Identifier=ID_range;
	the_can_handle.basic_can_head.IdType=FDCAN_STANDARD_ID;
	the_can_handle.basic_can_head.TxFrameType=FDCAN_DATA_FRAME;
	the_can_handle.basic_can_head.DataLength=FDCAN_DLC_BYTES_8;
	the_can_handle.basic_can_head.ErrorStateIndicator=FDCAN_ESI_ACTIVE;
	the_can_handle.basic_can_head.BitRateSwitch=FDCAN_BRS_OFF;
	the_can_handle.basic_can_head.FDFormat=FDCAN_CLASSIC_CAN;
	the_can_handle.basic_can_head.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
	the_can_handle.tx_buf_can_stand[0] = 0xFF;
	the_can_handle.tx_buf_can_stand[1] = 0xFF;
	the_can_handle.tx_buf_can_stand[2] = 0xFF;
    the_can_handle.tx_buf_can_stand[3] = 0xFF;
	the_can_handle.tx_buf_can_stand[4] = 0xFF;
	the_can_handle.tx_buf_can_stand[5] = 0xFF;
	the_can_handle.tx_buf_can_stand[6] = 0xFF;
	the_can_handle.tx_buf_can_stand[7] = 0xFC;
	Push_StandCan_Frame_To_Queue(&the_can_handle,CAN_NUMBER);
}
void Push_DM_Motor_Disable_To_queue(uint8_t CAN_NUMBER,uint8_t ID_range)
{
	stand_can_frame_t the_can_handle;
	the_can_handle.basic_can_head.Identifier=ID_range;
	the_can_handle.basic_can_head.IdType=FDCAN_STANDARD_ID;
	the_can_handle.basic_can_head.TxFrameType=FDCAN_DATA_FRAME;
	the_can_handle.basic_can_head.DataLength=FDCAN_DLC_BYTES_8;
	the_can_handle.basic_can_head.ErrorStateIndicator=FDCAN_ESI_ACTIVE;
	the_can_handle.basic_can_head.BitRateSwitch=FDCAN_BRS_OFF;
	the_can_handle.basic_can_head.FDFormat=FDCAN_CLASSIC_CAN;
	the_can_handle.basic_can_head.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
	the_can_handle.tx_buf_can_stand[0] = 0xFF;
	the_can_handle.tx_buf_can_stand[1] = 0xFF;
	the_can_handle.tx_buf_can_stand[2] = 0xFF;
    the_can_handle.tx_buf_can_stand[3] = 0xFF;
	the_can_handle.tx_buf_can_stand[4] = 0xFF;
	the_can_handle.tx_buf_can_stand[5] = 0xFF;
	the_can_handle.tx_buf_can_stand[6] = 0xFF;
	the_can_handle.tx_buf_can_stand[7] = 0xFD;
	Push_StandCan_Frame_To_Queue(&the_can_handle,CAN_NUMBER);
}
void Push_DM_Pos_ctrl_To_queue(uint8_t CAN_NUMBER,uint16_t id_range, float _pos, float _vel)
{
    uint8_t *pbuf,*vbuf;
    pbuf=(uint8_t*)&_pos;
    vbuf=(uint8_t*)&_vel;
	stand_can_frame_t the_can_handle;
    the_can_handle.basic_can_head.Identifier= 0x100 + id_range;
	the_can_handle.basic_can_head.IdType=FDCAN_STANDARD_ID;
	the_can_handle.basic_can_head.TxFrameType=FDCAN_DATA_FRAME;
	the_can_handle.basic_can_head.DataLength=FDCAN_DLC_BYTES_8;
	the_can_handle.basic_can_head.ErrorStateIndicator=FDCAN_ESI_ACTIVE;
	the_can_handle.basic_can_head.BitRateSwitch=FDCAN_BRS_OFF;
	the_can_handle.basic_can_head.FDFormat=FDCAN_CLASSIC_CAN;
	the_can_handle.basic_can_head.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
	the_can_handle.tx_buf_can_stand[0] = *pbuf;
	the_can_handle.tx_buf_can_stand[1] = *(pbuf+1);
	the_can_handle.tx_buf_can_stand[2] = *(pbuf+2);
	the_can_handle.tx_buf_can_stand[3] = *(pbuf+3);
	the_can_handle.tx_buf_can_stand[4] = *vbuf;
	the_can_handle.tx_buf_can_stand[5] = *(vbuf+1);
	the_can_handle.tx_buf_can_stand[6] = *(vbuf+2);
	the_can_handle.tx_buf_can_stand[7] = *(vbuf+3);
	Push_StandCan_Frame_To_Queue(&the_can_handle,CAN_NUMBER);
}
//大yaw9个电机
dj_motor_measure_t speed_motor_3508[4];
dj_motor_measure_t steer_motor_6020[4];
Dm_Motor_measure_t yaw_motor_4310;
/*以下为电机接收数据中断回调函数*/
//
uint8_t tx_data[64];
int iii=0;
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	FDCAN_RxHeaderTypeDef  fdcan1_fifo_Rxhead;
	FDCAN_RxHeaderTypeDef  fdcan3_fifo_Rxhead;
	//FDCAN_IT_RX_FIFO0_NEW_MESSAGE 中断使能寄存器的某一位
	//RxFifo0ITs 是读取的整个中断状态寄存器的值，我们判断FDCAN_IT_RX_FIFO0_NEW_MESSAGE 位是否被置1，来确定是否触发相应中断
	//这里标志位HAL已经帮我们清除了，通常不需要自己清除 ！！！！！
	if( (RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET) //先看fifo是否接受到数据，再看是can1还是can3
	{
		if(hfdcan->Instance==FDCAN1)
		{
			#if CAN1_STAND_MODE
			HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0,&fdcan1_fifo_Rxhead,can1_rx_buf_stand);
			#else
			HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0,&fdcan1_fifo_Rxhead,can1_rx_buf_fd);
			#endif
			if(fdcan1_fifo_Rxhead.IdType==FDCAN_STANDARD_ID)
			{
				switch(fdcan1_fifo_Rxhead.Identifier)
				{
					case SPEED_MOTOR_FR :
					{
						communication_frame_rate_update(CHASSIS_MOTOR1_TOE);
						Get_Dj_Motor_Measure(&speed_motor_3508[SPEED_FR],can1_rx_buf_stand);
						break;
					}
					case SPEED_MOTOR_FL :
					{
					    communication_frame_rate_update(CHASSIS_MOTOR2_TOE);
						Get_Dj_Motor_Measure(&speed_motor_3508[SPEED_FL],can1_rx_buf_stand);
						break;
					}
					case SPEED_MOTOR_RR :
					{
						communication_frame_rate_update(CHASSIS_MOTOR3_TOE);
						Get_Dj_Motor_Measure(&speed_motor_3508[SPEED_RR],can1_rx_buf_stand);
						break;
					}
					case SPEED_MOTOR_RL :
					{
						communication_frame_rate_update(CHASSIS_MOTOR4_TOE);
						Get_Dj_Motor_Measure(&speed_motor_3508[SPEED_RL],can1_rx_buf_stand);
						break;
					}
					case BIG_YAW_RX_ID :
					{
						communication_frame_rate_update(BIG_YAW_GIMBAL_MOTOR_TOE);
						get_DM4310_moto_measure(&yaw_motor_4310,can1_rx_buf_stand);
						break;
					}
					default:
					{
						break;
					}
				}
		    }
			else
			{

			}
		}
		else if(hfdcan->Instance==FDCAN3)
		{
			#if CAN3_STAND_MODE
			HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0,&fdcan3_fifo_Rxhead,can3_rx_buf_stand);
			#else
			HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0,&fdcan3_fifo_Rxhead,can3_rx_buf_fd);
			#endif
		    if(fdcan3_fifo_Rxhead.IdType==FDCAN_STANDARD_ID)
            {
				switch(fdcan3_fifo_Rxhead.Identifier)
				{
					case YAW_BOARD_RX_ID :
					{
						Big_Yaw_Rx_Buf_Decode(&Big_Yaw_Rx_Message,can3_rx_buf_fd,fdcan3_fifo_Rxhead.DataLength);
						break;
					}
					default:
					{

						break;
					}
				}
		    }
		}
    }
}
int llllp=0;
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
    FDCAN_RxHeaderTypeDef temp_rx_head;
	if((RxFifo1ITs&FDCAN_IT_RX_FIFO1_NEW_MESSAGE) != RESET) //检测接受标志位是否被置1
    {
		if(hfdcan->Instance==FDCAN2)
		{
			llllp++;
			#if CAN2_STAND_MODE
			HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO1,&temp_rx_head,can2_rx_buf_stand);//进行数据接受
			#else
		    HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO1,&temp_rx_head,can2_rx_buf_fd);//进行数据接受
			#endif
			if(temp_rx_head.IdType==FDCAN_STANDARD_ID)
			{
				switch(temp_rx_head.Identifier)
				{
					case STEER_MOTOR_FR :
					{
						communication_frame_rate_update(STEER_MOTOR1_TOE);
						Get_Dj_Motor_Measure(&steer_motor_6020[STEER_FR],can2_rx_buf_stand);
						break;
					}
					case STEER_MOTOR_FL :
					{
						communication_frame_rate_update(STEER_MOTOR2_TOE);
						Get_Dj_Motor_Measure(&steer_motor_6020[STEER_FL],can2_rx_buf_stand);
						break;
					}
					case STEER_MOTOR_RR :
					{
						communication_frame_rate_update(STEER_MOTOR3_TOE);
						Get_Dj_Motor_Measure(&steer_motor_6020[STEER_RR],can2_rx_buf_stand);
						break;
					}
					case STEER_MOTOR_RL :
					{
						communication_frame_rate_update(STEER_MOTOR4_TOE);
						Get_Dj_Motor_Measure(&steer_motor_6020[STEER_RL],can2_rx_buf_stand);
						break;
					}
					case 0x211:
					{

						SuperCAP.cap_v = (float)(can2_rx_buf_stand[0]<<8|can2_rx_buf_stand[1])/10.0f;
						SuperCAP.If_wireless_wrong = can2_rx_buf_stand[2];
						SuperCAP.wireless_state = can2_rx_buf_stand[3];
			//                        SuperCAP.cap_c = (float)((int16_t)(rx_data[2]<<8|rx_data[3]))/100.0f;
						SuperCAP.cap_wrong_code = can2_rx_buf_stand[4];
						SuperCAP.cap_state = (cap_state_t)can2_rx_buf_stand[5];
			//                        SuperCAP.dcdc_c = (float)((int16_t)(rx_data[4]<<8|rx_data[5]))/100.0f;
						SuperCAP.real_power = (float)((int16_t)(can2_rx_buf_stand[6]<<8|can2_rx_buf_stand[7]))/10.0f;
						if(SuperCAP.cap_wrong_code!=0)
							;
						break;
					}
					default:
					{
						break;
					}
				}
		    }
		}
    }
}
/*以下为各电机发送电流函数*/
//DJI电机
void jd_set_motor_current(fdcan_tx_message_handel *hfdcan_handle,uint32_t motor_id ,int16_t v1,int16_t v2,int16_t v3,int16_t v4)
{
    hfdcan_handle->basic_can_head.Identifier=motor_id;

	hfdcan_handle-> tx_buf_can_stand[0] = (v1>>8)&0xff;
	hfdcan_handle-> tx_buf_can_stand[1] =    (v1)&0xff;
	hfdcan_handle-> tx_buf_can_stand[2] = (v2>>8)&0xff;
	hfdcan_handle-> tx_buf_can_stand[3] =    (v2)&0xff;
	hfdcan_handle-> tx_buf_can_stand[4] = (v3>>8)&0xff;
	hfdcan_handle-> tx_buf_can_stand[5] =    (v3)&0xff;
	hfdcan_handle-> tx_buf_can_stand[6] = (v4>>8)&0xff;
	hfdcan_handle-> tx_buf_can_stand[7] =    (v4)&0xff;
    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan_handle->hfdcan,&hfdcan_handle->basic_can_head, hfdcan_handle->tx_buf_can_stand);
}
//
HAL_StatusTypeDef state;
void MIT_ctrl_motor(fdcan_tx_message_handel*hfdcan_handle,uint16_t id_range, float _pos, float _vel, float _KP, float _KD, float _torq)
{
    uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
    pos_tmp = float_to_uint(_pos,  P_MIN,  P_MAX, 16);
    vel_tmp = float_to_uint(_vel,  V_MIN,  V_MAX, 12);
    kp_tmp  = float_to_uint(_KP,  KP_MIN, KP_MAX, 12);
    kd_tmp  = float_to_uint(_KD,  KD_MIN, KD_MAX, 12);
    tor_tmp = float_to_uint(_torq, T_MIN,  T_MAX, 12);
    //避免参数过大电机进入保护模式
    if(_torq>=33)
      _torq = 33.0f;
    if(_torq<=-33)
      _torq = -33.0f;
    hfdcan_handle->basic_can_head.Identifier=id_range;
    hfdcan_handle->tx_buf_can_stand[0] = (pos_tmp >> 8);
    hfdcan_handle->tx_buf_can_stand[1] = pos_tmp;
    hfdcan_handle->tx_buf_can_stand[2] = (vel_tmp >> 4);
    hfdcan_handle->tx_buf_can_stand[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
    hfdcan_handle->tx_buf_can_stand[4] = kp_tmp;
    hfdcan_handle->tx_buf_can_stand[5] = (kd_tmp >> 4);
    hfdcan_handle->tx_buf_can_stand[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
    hfdcan_handle->tx_buf_can_stand[7] = tor_tmp;

    state = HAL_FDCAN_AddMessageToTxFifoQ(hfdcan_handle->hfdcan,&hfdcan_handle->basic_can_head, hfdcan_handle->tx_buf_can_stand);
}
/**
 * @description: 位置速度模式发送函数
 * @param {CAN_HandleTypeDef*} hcan
 * @param {uint16_t} id_range
 * @param {float} _pos
 * @param {float} _vel
 * @return {*}
 */
void Pos_ctrl_motor(fdcan_tx_message_handel *hfdcan_handle,uint16_t id_range, float _pos, float _vel)
{
    uint8_t *pbuf,*vbuf;
    pbuf=(uint8_t*)&_pos;
    vbuf=(uint8_t*)&_vel;

    hfdcan_handle->basic_can_head.Identifier= 0x100 + id_range;

    hfdcan_handle->tx_buf_can_stand[0] = *pbuf;
    hfdcan_handle->tx_buf_can_stand[1] = *(pbuf+1);
    hfdcan_handle->tx_buf_can_stand[2] = *(pbuf+2);
    hfdcan_handle->tx_buf_can_stand[3] = *(pbuf+3);
    hfdcan_handle->tx_buf_can_stand[4] = *vbuf;
    hfdcan_handle->tx_buf_can_stand[5] = *(vbuf+1);
    hfdcan_handle->tx_buf_can_stand[6] = *(vbuf+2);
    hfdcan_handle->tx_buf_can_stand[7] = *(vbuf+3);
    HAL_FDCAN_AddMessageToTxFifoQ( hfdcan_handle->hfdcan, &hfdcan_handle->basic_can_head,hfdcan_handle->tx_buf_can_stand);
}

/**
 * @description: 速度模式发送函数
 * @param {CAN_HandleTypeDef*} hcan
 * @param {uint16_t} id_range
 * @param {float} _vel
 * @return {*}
 */
void Vel_ctrl_motor(fdcan_tx_message_handel *hfdcan_handle,uint16_t id_range, float _vel)
{
    uint8_t *vbuf;
    vbuf=(uint8_t*)&_vel;


	hfdcan_handle->basic_can_head.Identifier= 0x200 + id_range;
	hfdcan_handle->basic_can_head.DataLength=FDCAN_DLC_BYTES_4;

    hfdcan_handle->tx_buf_can_stand[0] = *vbuf;
    hfdcan_handle->tx_buf_can_stand[1] = *(vbuf+1);
    hfdcan_handle->tx_buf_can_stand[2] = *(vbuf+2);
    hfdcan_handle->tx_buf_can_stand[3] = *(vbuf+3);

    HAL_FDCAN_AddMessageToTxFifoQ( hfdcan_handle->hfdcan, &hfdcan_handle->basic_can_head,hfdcan_handle->tx_buf_can_stand);
  	hfdcan_handle->basic_can_head.DataLength=FDCAN_DLC_BYTES_8;
}
/**
 * @description: 使能DM4310电机
 * @param {CAN_HandleTypeDef*} hcan
 * @param {uint16_t} id_range
 * @return {*}
 */
void Enable_DM4310_motor(fdcan_tx_message_handel *hfdcan_handle,uint16_t id_range)
{

	hfdcan_handle->basic_can_head.Identifier=id_range;
	hfdcan_handle->tx_buf_can_stand[0] = 0xFF;
	hfdcan_handle->tx_buf_can_stand[1] = 0xFF;
    hfdcan_handle->tx_buf_can_stand[3] = 0xFF;
	hfdcan_handle->tx_buf_can_stand[4] = 0xFF;
	hfdcan_handle->tx_buf_can_stand[5] = 0xFF;
	hfdcan_handle->tx_buf_can_stand[6] = 0xFF;
	hfdcan_handle->tx_buf_can_stand[7] = 0xFC;

	HAL_FDCAN_AddMessageToTxFifoQ(hfdcan_handle->hfdcan, &hfdcan_handle->basic_can_head, hfdcan_handle->tx_buf_can_stand);
}

/**
 * @description: 失能DM4310电机
 * @param {CAN_HandleTypeDef*} hcan
 * @param {uint16_t} id_range
 * @return {*}
 */
void Disable_DM4310_motor(fdcan_tx_message_handel *hfdcan_handle,uint16_t id_range)
{

	hfdcan_handle->basic_can_head.Identifier=id_range;
	hfdcan_handle->tx_buf_can_stand[0] = 0xFF;
	hfdcan_handle->tx_buf_can_stand[1] = 0xFF;
    hfdcan_handle->tx_buf_can_stand[3] = 0xFF;
	hfdcan_handle->tx_buf_can_stand[4] = 0xFF;
	hfdcan_handle->tx_buf_can_stand[5] = 0xFF;
	hfdcan_handle->tx_buf_can_stand[6] = 0xFF;
	hfdcan_handle->tx_buf_can_stand[7] = 0xFD;

	HAL_FDCAN_AddMessageToTxFifoQ(hfdcan_handle->hfdcan, &hfdcan_handle->basic_can_head, hfdcan_handle->tx_buf_can_stand);
}
void DMmotor_Clear_WrongID(fdcan_tx_message_handel *hfdcan_handle,uint16_t id_range)
{
	hfdcan_handle->basic_can_head.Identifier = id_range;
	hfdcan_handle->tx_buf_can_stand[0] = 0xFF;
	hfdcan_handle->tx_buf_can_stand[1] = 0xFF;
	hfdcan_handle->tx_buf_can_stand[2] = 0xFF;
	hfdcan_handle->tx_buf_can_stand[3] = 0xFF;
	hfdcan_handle->tx_buf_can_stand[4] = 0xFF;
	hfdcan_handle->tx_buf_can_stand[5] = 0xFF;
	hfdcan_handle->tx_buf_can_stand[6] = 0xFF;
	hfdcan_handle->tx_buf_can_stand[7] = 0xFB;
	HAL_FDCAN_AddMessageToTxFifoQ(hfdcan_handle->hfdcan, &hfdcan_handle->basic_can_head, hfdcan_handle->tx_buf_can_stand);
}
void Add_Dji_Motor_data_To_Quenue()
{

}
/**以下为电机接收数据函数**/
void Get_Dj_Motor_Measure(dj_motor_measure_t *motor,uint8_t *rx_buf)
{
    motor->ecd=(uint16_t)(rx_buf[1] | rx_buf[0]<<8);
    motor->speed_rpm=(int16_t)(rx_buf[3] | rx_buf[2]<<8);
    motor->given_current=(int16_t)(rx_buf[5] | rx_buf[4]<<8);
    motor->temperate=(uint8_t)rx_buf[6];
    if((motor->ecd-motor->last_ecd )>4096)
    {
        motor->round_cnt--;
    }
    else if((motor->ecd-motor->last_ecd )<-4096)
    {
        motor->round_cnt++;
    }
    motor->total_ecd = motor->round_cnt * 8192 + motor->ecd - motor->offset_ecd;
	motor->total_angle = motor->total_ecd * 360 / 8192;
    //
    motor->last_ecd=motor->ecd;
}
void get_DM4310_moto_measure(Dm_Motor_measure_t *ptr, uint8_t RXdata[8])
{
	  ptr->ERR = RXdata[0] >> 4;
    int p_int = (RXdata[1] << 8) | RXdata[2];
    int v_int = (RXdata[3] << 4) | (RXdata[4] >> 4);
    int t_int = ((RXdata[4] & 0xF) << 8) | RXdata[5];

	  ptr->POS_int = DM4310_P_to_POS(p_int);
    ptr->POS     = uint_to_float(p_int, P_MIN, P_MAX, 16); // (-12.5,12.5)
    ptr->Angle   = ptr->POS_int * 57.29577f;
    ptr->VEL     = uint_to_float(v_int, V_MIN, V_MAX, 12); // (-45.0,45.0)
    ptr->Torque  = uint_to_float(t_int, T_MIN, T_MAX, 12); // (-18.0,18.0)
    ptr->T_MOS   = RXdata[6];
    ptr->T_Rotor = RXdata[7];

	if(ptr->last_pos < -11 && ptr->POS > 11)
		ptr->round_cnt --;
	else if(ptr->last_pos > 11 && ptr->POS < -11)
		ptr->round_cnt ++;
	ptr->offset_pos = ptr->round_cnt * 0.1327408;  //2*(PI*4-P_MAX);

	ptr->last_pos = ptr->POS;
}
// void Get_Unitree_Motor_Measure(uint8_t ID, uint8_t mode,int16_t Torque,int16_t txpect_speed,int16_t expect_pos)
// {
// 	uint8_t  tx_buf_can_stand[17];
// 	tx_buf_can_stand[0]= UNITTREE_FRAME_HEAD_ONE;
// 	tx_buf_can_stand[1]= UNITTREE_FRAME_HEAD_TWO;
// 	tx_buf_can_stand[2]= ((ID<<4 )|(mode<<1)) &0xfe;
// 	tx_buf_can_stand[3]= (Torque>>8);
// 	tx_buf_can_stand[4]= (Torque & 0xff);
// 	tx_buf_can_stand[5]= (txpect_speed>>8);
// 	tx_buf_can_stand[6]= (txpect_speed & 0xff);
// 	tx_buf_can_stand[7]= (expect_pos>>8);
// 	tx_buf_can_stand[8]= (expect_pos & 0xff);

// }
/**
 * @description:
 * @param {int} x_int
 * @return {*}
 */
float DM4310_P_to_POS(int x_int)
{
	float P_out = ((float)x_int) / 10430.21904f - 3.1415927f;
	return P_out;
}
/**
 * @description: 整数等比例转换成浮点数据
 * @param {int} x_int
 * @param {float} x_min
 * @param {float} x_max
 * @param {int} bits
 * @return {*}
 */
float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    /// converts unsigned int to float, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

/**
 * @description: 浮点数据等比例转换成整数
 * @param {float} x
 * @param {float} x_min
 * @param {float} x_max
 * @param {int} bits
 * @return {*}
 */
int float_to_uint(float x, float x_min, float x_max, int bits)
{
    /// Converts a float to an unsigned int, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x-offset)*((float)((1<<bits)-1))/span);
}
