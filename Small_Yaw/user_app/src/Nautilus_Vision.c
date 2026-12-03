/**
  ************************************* Copyright ****************************** 
  * FileName   : Nautilus_Vision.c   
  * Version    : v1.0		
  * Author     : 王子佩
  * last_Author: 周灿
  * Number     : 18602780430 	
  * Date       : 2023-12-26         
  * Description:    
  * Function List:  
  	1. ....
  	   <version>: 		
  <modify staff>:
  		  <data>:
   <description>:  
  	2. ...
  ******************************************************************************
 *
*******************************************************************/

#include "Nautilus_Vision.h"
#include "detect.h"
#include  "ins_task.h"
#include "usart.h"
//#include "gimbal.h"
#include <stdlib.h>
#include "usbd_cdc_if.h"
#include "cmsis_os.h"
#include "usb_device.h"
#include "user_lib.h"
#include "CAN_receive.h"
#include "crc8_crc16.h"
#include "kalman.h"
#include "bsp_dwt.h"
#include "system.h"
#include <math.h>
#include "stdbool.h"
#include "bsp_transmit.h"
//#include "Small_Yaw.h"

//小yaw正方向
#define ECD_DIFF_ANGLE 1
//#undef ECD_DIFF_ANGLE
Vision_rx_Data_t Rx_Vision;
Vision_state_t Vision_state;

//first_order_filter_type_t vision_filter_yaw;
//first_order_filter_type_t vision_filter_pitch;
uint8_t Tj_Tx_data[43];
uint8_t Tj_Rx_data[29];
TJ_Vision_Rx_t TJ_Vision_Rx;
TJ_Vision_Tx_t TJ_Vision_Tx;
/**
  * @Name    TJ_Vision_Tx
  * @brief   发送数据处理
  * @param   data: [输入/出] 
  * @Data    2024-03-11
*/
uint8_t uuuuu;
void TJ_Tx_Handle(TJ_Vision_Tx_t *data)
{
  data->head[0]='S';
  data->head[1]='P';
  data->Vision_Tx_gimbal_mode=gimbal_armor;
  data->q[0]=INS.q[0];
  data->q[1]=INS.q[1];
  data->q[2]=INS.q[2];
  data->q[3]=INS.q[3];
  data->yaw=INS.Yaw*0.01745f;
  data->yaw_vel=INS.Gyro[2];
  data->pitch=INS.Roll*0.01745f;
  data->pitch_vel=INS.Gyro[1];
  data->fire_speed=22.5f;
  data->fire_count=0;//control_data.shoot_num;
  
}
int usb_stste=0;
USBD_StatusTypeDef USBD_StatusTypeDef_t;

  void Tj_Send_Data(TJ_Vision_Tx_t *data)
{
  TJ_Tx_Handle(data);
  
  
  memcpy(Tj_Tx_data    ,&data->head,2);
  memcpy(Tj_Tx_data + 2 , &data->Vision_Tx_gimbal_mode,1);
  
  memcpy(Tj_Tx_data + 3 , &data->q[0] ,4);
  memcpy(Tj_Tx_data + 7 , &data->q[1] ,4);
  memcpy(Tj_Tx_data + 11 ,&data->q[2] ,4);
  memcpy(Tj_Tx_data + 15 ,&data->q[3] ,4);
  memcpy(Tj_Tx_data + 19 ,&data->yaw  ,4 );
  memcpy(Tj_Tx_data + 23 ,&data->yaw_vel  ,4 );
  memcpy(Tj_Tx_data + 27 ,&data->pitch  , 4);
  memcpy(Tj_Tx_data  + 31 ,&data->pitch_vel  ,4 );
  memcpy(Tj_Tx_data + 35 ,&data->fire_speed  ,4 );
  memcpy(Tj_Tx_data + 39 ,&data->fire_count  ,2 );
  
  append_CRC16_check_sum(Tj_Tx_data,43);
  
 usb_stste= CDC_Transmit_HS(Tj_Tx_data, sizeof(Tj_Tx_data));
	
}

uint8_t rx_buff[29];
uint16_t get_crc16;
uint8_t if_crc_ture;
int jgjgf;
temp_data_u16 target_distance;
void Tj_Receive_Data(TJ_Vision_Rx_t *data,uint8_t *buff,uint32_t Len)
{
  
  for(int i=0;i<29;i++)
  {
     rx_buff[i]=buff[i];
  }
  
	data->head[0]=buff[0];
  data->head[1]=buff[1];
  
  if(data->head[0]=='S'&&data->head[1]=='P')
  {
    jgjgf++;
     communication_frame_rate_update(VISION_TOE);
     
     
     get_crc16=verify_CRC16_check_sum(buff,31);
     
     temp_data_fp32 yaw,yaw_speed,yaw_acc,pitch,pitch_speed,pitch_acc;
     
     temp_data_u16 crc_16;
     target_distance.seg_buf[0]=buff[27];
     target_distance.seg_buf[1]=buff[28];
     crc_16.seg_buf[0]=buff[29];
     crc_16.seg_buf[1]=buff[30];

     if(crc_16.real_data==get_crc16)
     {
       if_crc_ture=1;
     }
     else if_crc_ture=0;
     
     for(int i=0;i<4;i++)
     {
     
       yaw.seg_buf[i]=buff[i+3];
       yaw_speed.seg_buf[i]=buff[i+7];
       yaw_acc.seg_buf[i]=buff[i+11];
       pitch.seg_buf[i]=buff[i+15];
       pitch_speed.seg_buf[i]=buff[i+19];
       pitch_acc.seg_buf[i]=buff[i+23];
       
     }
    
     data->Vision_gimbal_mode=(Vision_gimbal_mode_t)buff[2];
     
     
     data->yaw=yaw.real_data*57.3f;
     data->yaw_vel=yaw_speed.real_data;
     data->yaw_acc=yaw_acc.real_data;
     data->pitch=pitch.real_data*57.3f;
     data->pitch_vel=pitch_speed.real_data;
     data->pitch_acc=pitch_acc.real_data;
     data->yaw_add = data->yaw - INS.Yaw;
     data->target_distance = (target_distance.real_data);
    
    
    if(data->Vision_gimbal_mode==0)
    {
      data->yaw=INS.Yaw/57.3f;
    }
    
    if(data->yaw_add>180.0f)
    {
      data->yaw_add-=360.0f;
    }
    else if(data->yaw_add<-180.0f)
    {
     data->yaw_add+=360.0f;
    }
     
     data->total_yaw=data->yaw_add+INS.YawTotalAngle;
  }
}



void tj_vision_handle(TJ_Vision_Rx_t *data)
{
  
  
  
}


/*****武科视觉通信协议*******/
int tx_cnt=0;
int usb_state;
uint8_t wust_tx_data[wust_Tx_count];
wust_vision_tx_t wust_vision_tx;
USBD_StatusTypeDef USBD_StatusTypeDef_t;
//uint8_t count_wust;
int16_t wust_tx_temp_ecd=0;
float big_small_yaw_diff_angle=0;
//现在小yaw坐标系下的大yaw欧拉角值
float big_yaw_ins_val_in_small_yaw_system;
void wust_send_data(wust_vision_tx_t *data )
{
	tx_cnt++;
	wust_tx_temp_ecd=yaw_motor_6020.ecd ;
	//逆时针为正方向时小yaw相对和大yaw正对时角度的差角
	big_small_yaw_diff_angle=(((wust_tx_temp_ecd-YAW_FRONT_ECD)/8191.0f)*360.0f);
	if(big_small_yaw_diff_angle>180.0f)
	{
		big_small_yaw_diff_angle-=360.0f;
	}
	else if(big_small_yaw_diff_angle<-180.0f)
	{
		big_small_yaw_diff_angle+=360.0f;
	}
	float temp_data=0;
	temp_data=INS.Yaw-big_small_yaw_diff_angle;
	//
	if(temp_data>180.0f)
	{
		temp_data-=360.0f;
	}
	else if(temp_data<-180.0f)
	{
		temp_data+=360.0f;
	}
	//
	#if ECD_DIFF_ANGLE 
	big_yaw_ins_val_in_small_yaw_system=temp_data;
	#else
    big_yaw_ins_val_in_small_yaw_system=0;
	#endif
	data->cmd_id = 2;
	data->time_stamp_pc= HAL_GetTick();
	data->time_stamp_receive_micro=HAL_GetTick();
	data->time_stamp_send_micro=HAL_GetTick();
	data->yaw = INS.Yaw;
	data->pitch = INS.Pitch;
	data->roll = INS.Roll;
	data->yaw_vel = INS.Gyro[2];
	data->pitch_vel = INS.Gyro[1];
	data->roll_vel = INS.Gyro[0];
  
  data->v_x=0;
  data->v_y=0;
  data->v_z=0;
	if(small_Yaw_Rx_Message.bullet_speed>20)
	{
		  data->bullet_speed =small_Yaw_Rx_Message.bullet_speed;

	}
	else
	{
		 data->bullet_speed=22.5;
	}
//    if(control_data.if_shoot_dafu==1)
//    {
//        data->AGV_mode=2;
//    }
//    else
//    {
        //0打车   
        data->AGV_mode=0;
  //  }
	data->big_yaw_in_world=big_yaw_ins_val_in_small_yaw_system;
	//data->big_yaw_in_world=0;
  data->bullute_cnt=0;//control_data.shoot_num;
  data->operator_pitch_offset=0.0;
  data->operator_yaw_offset=0.0;
//	
//  if(control_data.robot_color == red)
//  {
//    data->detect_color=1;
//  }
//  else 
//  {
//    data->detect_color=0;
//  }
  
  
  memcpy(wust_tx_data   ,&data->cmd_id,1);
  memcpy(wust_tx_data+1 ,&data->time_stamp_send_micro,4);
//  memcpy(wust_tx_data+5 ,&data->time_stamp_pc,4);
//  memcpy(wust_tx_data+9 ,&data->time_stamp_receive_micro,4);
  
  memcpy(wust_tx_data+5, &data->yaw,4);
  memcpy(wust_tx_data+9, &data->pitch ,4);
  memcpy(wust_tx_data+13, &data->roll ,4);
  //
  memcpy(wust_tx_data+17, &data->yaw_vel,4);
  memcpy(wust_tx_data+21, &data->pitch_vel,4);
  memcpy(wust_tx_data+25, &data->roll_vel ,4);
  //
  memcpy(wust_tx_data+29, &data->v_x,4);
  memcpy(wust_tx_data+33, &data->v_y,4);
  memcpy(wust_tx_data+37, &data->v_z,4);
  
  memcpy(wust_tx_data+41, &data->bullet_speed  ,4);
  
  
  memcpy(wust_tx_data+45, &data->detect_color ,1);
  
//  memcpy(wust_tx_data+54, &data->bullute_cnt ,4);
//  memcpy(wust_tx_data+58, &data->operator_yaw_offset ,4);
//  memcpy(wust_tx_data+62, &data->operator_pitch_offset,4);
  memcpy(wust_tx_data+46, &data->AGV_mode,1);
  memcpy(wust_tx_data+47, &data->big_yaw_in_world,4);
//   memcpy(wust_tx_data+47, &data->big_yaw_in_world,4);
//memset(&wust_tx_data,0,sizeof(wust_tx_data));
//wust_tx_data[0] = 2;
  
 usb_state = CDC_Transmit_HS(wust_tx_data,51);
  
  
}

wust_vision_rx_t wust_vision_rx;

int buff_count;
int buf_len;
uint16_t lost_cnt=0; 
bool if_target_no_change=true;
void wust_receive_data(wust_vision_rx_t *data,uint8_t *buff,uint32_t Len)
{
	temp_data_fp32 pitch_rec,yaw_rec,target_yaw_rec,target_pitch_rec,enable_yaw,enable_pitch,v_yaw,v_pitch,a_yaw,a_pitch,armor_dist,time_tampe;
	buff_count++;
	buf_len = Len;
	
	for(int i=0;i<4;i++)
   {
	  time_tampe.seg_buf[i]=buff[1+i];
     pitch_rec.seg_buf[i]=buff[i+7];
     yaw_rec.seg_buf[i]=buff[i+11];
     
     target_yaw_rec.seg_buf[i]=buff[i+15];
     target_pitch_rec.seg_buf[i]=buff[i+19];
     
     enable_yaw.seg_buf[i]=buff[i+23];
     enable_pitch.seg_buf[i]=buff[i+27];
     
     v_yaw.seg_buf[i]=buff[i+31];
     v_pitch.seg_buf[i]=buff[i+35];
     
     a_yaw.seg_buf[i]=buff[i+39];
     a_pitch.seg_buf[i]=buff[i+43];//46
     armor_dist.seg_buf[i]=buff[i+47];
     
   }
   data->time_stamp = time_tampe.real_data;
   
   data->appear= buff[5];
   data->shoot_rate=buff[6];
   //data->shoot_rate=0;
   data->cmd_id=buff[0];
   data->detect_color=buff[51];
   data->target_id=buff[52];
    data->source_camera=buff[53];
  // data->armor_dist=buff[49];
//   data->target_id = buff[48];
//   data->source_camera = buff[49];
   data->back_state = 0;
   //老协议没有感知相机，没识别直接给3
//   if(data->appear==1)
//   {
//	   data->source_camera=0;
//   }
//   else
//   {
//	   data->source_camera=3;
//   }
   if(data->appear==1)
   {
		if(data->target_id==6)
		{
		    data->if_shoot_outpost=true;
		}	
		else
		{
		    data->if_shoot_outpost=false;
		}
   }
   else
   {
	   data->if_shoot_outpost=false;
   }
   data->pitch =pitch_rec.real_data;
   data->yaw = yaw_rec.real_data;
   data->target_yaw = target_yaw_rec.real_data;
   data->target_pitch =target_pitch_rec.real_data;
   data->enable_yaw_diff = enable_yaw.real_data;
   data->enable_pitch_diff = enable_pitch.real_data;
   data->v_yaw = v_yaw.real_data;
   data->v_pitch = v_pitch.real_data;
   data->a_yaw = a_yaw.real_data;
   data->a_pitch = a_pitch.real_data;
   data->armor_dist=armor_dist.real_data;
   communication_frame_rate_update(VISION_TOE);
   data->yaw_vel_rad_s=data->v_yaw/180.0f*PI;
   data->yaw_accel_rad_s2=data->a_yaw/180.0f*PI;
//   data->camera_id=buff[42];
   data->yaw_add = data->yaw -INS.Yaw;
   
    if(data->yaw_add>180.0f)
    {
      data->yaw_add-=360.0f;
    }
    else if(data->yaw_add<-180.0f)
    {
		data->yaw_add+=360.0f;
    }
	//在通信有的情况下判断是否两次传的值相同，
	if(data->last_total_yaw==data->yaw_total_target && data->last_pitch==data->pitch)
	{
		lost_cnt++;
	}
	else
	{
		lost_cnt=0;
	}
	if(lost_cnt>2000)
	{
		if_target_no_change=true;
	}
	else
	{
		if_target_no_change=false;
	}
	if(data->appear==1)
	{
		data->yaw_total_target = data->yaw_add + INS.YawTotalAngle;
	}
	else
	{
		data->yaw_total_target = INS.YawTotalAngle;
	}
	//切打前哨和打车
	data->last_total_yaw=data->yaw_total_target;
	data->last_pitch=data->pitch;
}
