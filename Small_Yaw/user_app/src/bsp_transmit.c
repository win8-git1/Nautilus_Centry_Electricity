#include "bsp_transmit.h"
#include "cmsis_os2.h"
#include "usbd_cdc_if.h"
#include "Can_Receive.h"
#include "detect.h"
#include "ins_task.h"
#include "detect.h"
#include "Nautilus_Vision.h"
#include "VOFA_VMC.h"
#include "Can_Transmit.h"
#include  "system.h"
uint8_t board_to_board_rx_buf[SMALL_YAW_RX_LENTH]={0};
uint8_t board_to_board_tx_buf[SMALL_YAW_TX_LENTH]={0};
small_yaw_rx_message_t small_Yaw_Rx_Message;
small_yaw_tx_message_t small_Yaw_Tx_Message;
HAL_StatusTypeDef can_board_to_board_state;
void Start_Transmit_Task(void const * argument)
{
	/* USER CODE BEGIN Start_Transmit_Task */
	Vofa_Init();
	/* Infinite loop */
	for(;;)
	{
		wust_send_data(&wust_vision_tx);
    	Small_Yaw_Tx_Message(board_to_board_tx_buf,&small_Yaw_Tx_Message);
		osDelay(1);
	}
	/* USER CODE END Start_Transmit_Task */
}
void Small_Yaw_Rx_Message_Decode(small_yaw_rx_message_t * rx_Message,uint8_t *rx_buf,uint32_t frame_data_lenth)
{
	if(rx_Message==NULL || rx_buf==NULL)
	{
		return;
	}
	//弹速
	temp_data_fp32 temp_bullet_speed,temp_yaw,temp_pitch;
	temp_data_16 temp_yaw_channel,temp_pitch_channel;
	temp_data_u16 temp_cool,temp_heat,temp_heat_limit,temp_shoot_num,mode_rx_temp;
	if(frame_data_lenth==FDCAN_DLC_BYTES_64)
	{
		communication_frame_rate_update(BOARD_TO_BOARD_TOE);
		for(int i=0;i<4;i++)
		{
			temp_bullet_speed.seg_buf[i]=rx_buf[i+4];
			temp_pitch.seg_buf[i]=rx_buf[i+10];
			temp_yaw.seg_buf[i]=rx_buf[i+14];
		}
		for(int j=0;j<2;j++)
		{
			temp_yaw_channel.seg_buf[j]=rx_buf[j];
			temp_pitch_channel.seg_buf[j]=rx_buf[j+2];
			temp_cool.seg_buf[j]=rx_buf[j+22];
			temp_heat.seg_buf[j]=rx_buf[j+20];
			temp_shoot_num.seg_buf[j]=rx_buf[j+24];
			temp_heat_limit.seg_buf[j]=rx_buf[j+18];
			mode_rx_temp.seg_buf[j]=rx_buf[j+8];
		}
		rx_Message->yaw_val=temp_yaw.real_data;
		rx_Message->pitch_val=temp_pitch.real_data;

		rx_Message->rc_yaw_channel     = temp_yaw_channel.real_data;
        rx_Message->rc_pitch_channel   = temp_pitch_channel.real_data;
        rx_Message->mode_rx.rx_package = mode_rx_temp.real_data;

        rx_Message->bullet_speed       = temp_bullet_speed.real_data;

        rx_Message->shoot_cooling_val  = temp_cool.real_data;
        rx_Message->shoot_heat_limit   = temp_heat_limit.real_data;
        rx_Message->shoot_heat_val_now = temp_heat.real_data;
        rx_Message->shoot_number       = temp_shoot_num.real_data;

	//	rx_Message->
	}
	else
	{

	}
}
void Small_Yaw_Tx_Message(uint8_t *can_tx_buf,small_yaw_tx_message_t *tx_message)
{
	if(tx_message==NULL)
	{
		return ;
	}
	tx_message->Small_Yaw_ecd=yaw_motor_6020.ecd;
	tx_message->small_yaw_front_ecd=SMALL_YAW_FRONT_POS;
	tx_message->TX_STATE.tx_mode.GIMBAL_FOLD_STATE=(uint8_t)FOLD_GIMBAL_STATE.FOLD_STATE;
	tx_message->TX_STATE.tx_mode.GIMBAL_VISION_STATE=(uint8_t)small_yaw.gimbal_vision.VISION_STATE;
	tx_message->TX_STATE.tx_mode.NOW_FOLD_TARGET=FOLD_GIMBAL_STATE.REAL_TIME_TARGET;
	tx_message->TX_STATE.tx_mode.REAL_TIME_FOLD_STATE=FOLD_GIMBAL_STATE.REAL_TIME_STATE;
	tx_message->enemy_distance=wust_vision_rx.armor_dist;
	memcpy(can_tx_buf,&tx_message->Small_Yaw_ecd,2);
	memcpy(can_tx_buf+2,&tx_message->small_yaw_front_ecd,2);
	memcpy(can_tx_buf+4,&tx_message->enemy_distance,4);
	memcpy(can_tx_buf+8,&tx_message->TX_STATE.tx_buf,2);
	FDcan_Tx_data_run(YAW_BOARD_TX_ID,can_tx_buf);
}
void FDcan_Tx_data_run(uint32_t tx_id,uint8_t *tx_buf_fdcan)
{
	FD_can_frame_t the_can_handle;
	the_can_handle.fd_can_head.IdType=FDCAN_STANDARD_ID;  //标准ID  or  扩展ID
    the_can_handle.fd_can_head.TxFrameType=FDCAN_DATA_FRAME;     //数据帧 /  远程帧
    the_can_handle.fd_can_head.DataLength=FDCAN_DLC_BYTES_64;                    //单帧大小 DLC
    the_can_handle.fd_can_head.ErrorStateIndicator=FDCAN_ESI_ACTIVE;    //不知，不管他,问了一下AI 这个只有在FD帧格式下有用
    the_can_handle.fd_can_head.BitRateSwitch=FDCAN_BRS_ON;           //是否开启波特率切换
    the_can_handle.fd_can_head.FDFormat=FDCAN_FD_CAN;     //经典CAN 还是 CAN_FD
    the_can_handle.fd_can_head.TxEventFifoControl=FDCAN_NO_TX_EVENTS;   //是否记录发送信息
    the_can_handle.fd_can_head.MessageMarker=0; //跟上面的连锁，上面关闭则该项无意义
	the_can_handle.fd_can_head.Identifier=tx_id;
	memcpy(the_can_handle.tx_buf_can_fd,tx_buf_fdcan,TX_FRAME_LENTH);
	Push_FD_Can_Frame_To_Queue(&the_can_handle,CAN3_NUMBER);
}
