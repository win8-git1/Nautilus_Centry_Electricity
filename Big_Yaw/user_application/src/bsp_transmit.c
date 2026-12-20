/*
 * @Author: 赵立祥
 * @Date: 2026-11-10 17:54:51
 * @LastEditors: Nautilus_zhaolixiang 1637938206@qq.com
 * @LastEditTime: 2026-12-06 12:47:53
 * @Telephone: 13356347292
 * @QQ: 1637938206
 * @Description: Do not edit
 */
#include "bsp_transmit.h"
#include "cmsis_os.h"
#include "usbd_cdc_if.h"
#include "Can_Receive.h"
#include "navigation.h"
#include "referee.h"
#include "detect.h"
#include "ins_task.h"
#include "system_data_updata.h"
#include "VOFA_VMC.h"
#define BIG_YAW_TX_DATA_LEN 26
//__attribute__ ((section(".RAM_D1"), aligned(32)))
uint8_t board_to_board_rx_buf[BIG_YAW_RX_LENTH]={0};
//__attribute__ ((section(".RAM_D1"), aligned(32)))
 uint8_t board_to_board_tx_buf[BIG_YAW_TX_LENTH]={0};
big_yaw_rx_message_t Big_Yaw_Rx_Message={0};
big_yaw_tx_message_t Big_Yaw_Tx_Message={0};

HAL_StatusTypeDef can_board_to_board_state;
uint32_t now_time=0;
void Start_Transmit_Task(void  * argument)
{
	/* USER CODE BEGIN Start_Transmit_Task */
	Creat_can_tx_queue();
	Vofa_Init();
	Transmit_Data_Init(&can3_tx_handle,&Big_Yaw_Tx_Message);
	/* Infinite loop */
	for(;;)
	{
		now_time=HAL_GetTick();
		//板间通信
		Big_Yaw_tx_run(&Big_Yaw_Tx_Message,board_to_board_tx_buf);
		osDelay(1);
	}
	/* USER CODE END Start_Transmit_Task */
}
void Can_Transmit()
{
	Big_Yaw_tx_run(&Big_Yaw_Tx_Message,board_to_board_tx_buf);
}

/****以下为板间通信发送函数***/
void Transmit_Data_Init(fdcan_tx_message_handel * what_can,big_yaw_tx_message_t * tx_message)
{
	memset(what_can->tx_buf_can_fd,0,sizeof(what_can->tx_buf_can_fd));
	memset(what_can->tx_buf_can_stand,0,sizeof(what_can->tx_buf_can_stand));
	what_can->hfdcan=&hfdcan3;
	memset(tx_message,0,sizeof(* tx_message));
	tx_message->yaw_val=INS.Yaw;
	tx_message->pitch_val=INS.Pitch;
}

float speed;
uint16_t heat=0;
//uinty
void Big_Yaw_tx_run(big_yaw_tx_message_t * tx_message,uint8_t * tx_buf)
{
	if( tx_message==NULL || tx_buf==NULL)
	{
		return;
	}
	Get_Big_Yaw_Tx_Message(tx_message);
	memcpy(tx_buf,      &tx_message->rc_yaw_channel,     2);
	memcpy(tx_buf + 2,  &tx_message->rc_pitch_channel,   2);
	memcpy(tx_buf + 4,  &tx_message->bullet_speed,       4);
	memcpy(tx_buf + 8,  &tx_message->mode_tx.tx_package, 2);
	memcpy(tx_buf + 10, &tx_message->pitch_val,          4);
	memcpy(tx_buf + 14, &tx_message->yaw_val,            4);
	memcpy(tx_buf + 18, &tx_message->shoot_heat_limit,   2);
	memcpy(tx_buf + 20, &tx_message->shoot_heat_val_now, 2);
	memcpy(tx_buf + 22, &tx_message->shoot_cooling_val,  2);
	memcpy(tx_buf + 24, &tx_message->shoot_number,       2);

	FDcan_Tx_data_run(YAW_BOARD_TX_ID,tx_buf);
}
void Get_Big_Yaw_Tx_Message(big_yaw_tx_message_t * tx_message)
{
	//发弹数据
	tx_message->shoot_cooling_val=robot_status.shooter_barrel_cooling_value;
	tx_message->shoot_heat_limit=robot_status.shooter_barrel_heat_limit;
	tx_message->shoot_heat_val_now=power_heat_data.shooter_17mm_barrel_heat;
	tx_message->bullet_speed=shoot_data.initial_speed;
	tx_message->rc_yaw_channel=rc_ctrl.rc.ch[2];
	tx_message->rc_pitch_channel=rc_ctrl.rc.ch[3];
	tx_message->yaw_val=INS.Yaw;
	tx_message->pitch_val=INS.Pitch;
	tx_message->mode_tx.AGV_MODE_T.Big_Yaw_state=AGV_system.big_yaw_handle.BIG_YAW_AGV_STATE;
	tx_message->mode_tx.AGV_MODE_T.ctrl_mode=AGV_system.AGV_mode_switch;
	tx_message->mode_tx.AGV_MODE_T.Small_yaw_stste=AGV_system.small_yaw_stste;
	tx_message->mode_tx.AGV_MODE_T.SHOOT_STATE_TX=AGV_system.Shoot_Handle.SHOOT_STATE;
	tx_message->mode_tx.AGV_MODE_T.wheel_state=rc_ctrl.rc.WHEEL_STATE;
	tx_message->mode_tx.AGV_MODE_T.TRIGGER_STATE=AGV_system.Shoot_Handle.TRIG_MODE;
	if(angle_judge.if_chassis_back==true)
	{
		tx_message->mode_tx.AGV_MODE_T.chassis_if_back_center=true;
	}
	else
	{
		tx_message->mode_tx.AGV_MODE_T.chassis_if_back_center=false;
	}
	if(toe_is_error(DBUS_TOE)==false)
	{
		tx_message->mode_tx.AGV_MODE_T.if_small_yaw_enable=true;
	}
	else
	{
		tx_message->mode_tx.AGV_MODE_T.if_small_yaw_enable=false;
	}
}
void FDcan_Tx_data_run(uint32_t tx_id,uint8_t *tx_buf_fdcan)
{
	FD_can_frame_t the_can_handle;
	memset(the_can_handle.tx_buf_can_fd,0,sizeof(the_can_handle.tx_buf_can_fd));
	if(tx_buf_fdcan==NULL)
	{
		return;
	}
	the_can_handle.fd_can_head.IdType=FDCAN_STANDARD_ID;  //标准ID  or  扩展ID
    the_can_handle.fd_can_head.TxFrameType=FDCAN_DATA_FRAME;     //数据帧 /  远程帧
    the_can_handle.fd_can_head.DataLength=FDCAN_DLC_BYTES_64;                    //单帧大小 DLC
    the_can_handle.fd_can_head.ErrorStateIndicator=FDCAN_ESI_ACTIVE;    //不知，不管他,问了一下AI 这个只有在FD帧格式下有用
    the_can_handle.fd_can_head.BitRateSwitch=FDCAN_BRS_ON;           //是否开启波特率切换
    the_can_handle.fd_can_head.FDFormat=FDCAN_FD_CAN;     //经典CAN 还是 CAN_FD
    the_can_handle.fd_can_head.TxEventFifoControl=FDCAN_NO_TX_EVENTS;   //是否记录发送信息
    the_can_handle.fd_can_head.MessageMarker=0; //跟上面的连锁，上面关闭则该项无意义
	the_can_handle.fd_can_head.Identifier=tx_id;
	memcpy(the_can_handle.tx_buf_can_fd,tx_buf_fdcan,BIG_YAW_TX_DATA_LEN);
	Push_FD_Can_Frame_To_Queue(&the_can_handle,CAN3_NUMBER);
}

/****以下为版间通信接收函数**/
void Big_Yaw_Rx_Buf_Decode(big_yaw_rx_message_t * rx_message,uint8_t * rx_buf,uint32_t rx_lenth)
{
	if(rx_buf==NULL || rx_message==NULL)
	{
		return;
	}
	temp_data_u16 small_yaw_ecd_temp,front_ecd_temp,state_rx_temp;
	temp_data_fp32 enemy_distance_temp;
	rx_message->data_lenth=rx_lenth;
	if(rx_message->data_lenth==FDCAN_DLC_BYTES_64)
	{
		communication_frame_rate_update(BOARD_TO_BOARD_TOE);
		for(int i=0;i<2;i++)
		{
			small_yaw_ecd_temp.seg_buf[i]=rx_buf[i];
			front_ecd_temp.seg_buf[i]=rx_buf[2+i];
			state_rx_temp.seg_buf[i]=rx_buf[8+i];
		}
		for(int i=0;i<4;i++)
		{
			enemy_distance_temp.seg_buf[i]=rx_buf[4+i];
		}
		rx_message->stste_rx_package.rx_buf=state_rx_temp.real_data ;
		rx_message->FOLD_GIMBAL_STATE=rx_message->stste_rx_package.rx_mode.GIMBAL_FOLD_STATE;
		rx_message->VISION_STATE=rx_message->stste_rx_package.rx_mode.GIMBAL_VISION_STATE;
		rx_message->REAL_TIME_FOLD_STATE=rx_message->stste_rx_package.rx_mode.REAL_TIME_FOLD_STATE;
		rx_message->NOW_FOLD_TARGET=rx_message->stste_rx_package.rx_mode.NOW_FOLD_TARGET;
		rx_message->Small_Yaw_ecd=small_yaw_ecd_temp.real_data;
		rx_message->small_yaw_front_ecd=front_ecd_temp.real_data;
		rx_message->enemy_distance=enemy_distance_temp.real_data;
	}
	else
	{

	}
}
