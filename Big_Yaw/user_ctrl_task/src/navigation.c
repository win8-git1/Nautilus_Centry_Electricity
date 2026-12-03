

/*导航信息处理*/
#define DECISION_TEST
#undef DECISION_TEST
// #include "Odometer.h"
#include "ins_task.h"
#include "navigation.h"
#include <stdlib.h>
#include "usbd_cdc_if.h"
#include "usb_device.h"
#include "detect.h"
#include "bsp_transmit.h"
#include "referee.h"
#include "CAN_receive.h"
location_t location =
 {
        .Sx = 0,
        .Sy = 0,
        .Sx_set = 0,
        .Sy_set = 0,
        .yaw_update = 0,
};

// 如果红色开始建图
/*
1如果车体是红色的，那么发过去的坐标都不需要转换
2如果车体是蓝色的，那么发过去的坐标需要经过一个坐标系转换后才可以发过去
3接收到云台手的坐标也是对的，不需要经过任何转换
*/
/*如果蓝色开始建图
1如果车体是红色的，那么发过去的坐标需要转换、
2如果车体是蓝色的，那么发过去的需要转换
3云台手的标点需要经过完整的坐标系转换才能正常
*/

navigation_rx_t navigation_rx;
navigation_tx_t navigation_tx;
Decision_tx_t Decision_tx;

uint8_t Navigate_Tx_buff[navigation_tx_len];
uint8_t Decisin_Tx_buff[decision_tx_len];
int navi_tx_count;
int navigation_seq=0;
uint8_t last_point_get;
uint16_t opopok;
uint8_t navi_state_get;
// uint8_t buff_const;
// uint8_t buff_head;
uint8_t buff_count[100];
int i_count = 0;
int olklk;
uint8_t rx;
decision_datat_handle_t decision_datat_handle;
// uint8_t rx_data_navi[24]={0};
float now_v_x;
float now_v_y;
void navigation_rx_handle(uint8_t *buff, uint32_t Len, navigation_rx_t *data)
{

	if (buff == NULL)
	{
	    rx++;
		return;
	}
	navigation_seq++;
	if (buff[0] == CONST_HEAD0 && buff[Len - 1] == CONST_END0)
	{
		navi_tx_count = 0;

		temp_data_fp32 Vx, Vy, yaw, Sx, Sy,tunnel_yaw,navi_yaw;
		communication_frame_rate_update(NAVIGATION_TOE);
		for (int i = 0; i < 4; i++)
		{
			Vx.seg_buf[i] = buff[i + 1];
			Vy.seg_buf[i] = buff[i + 5];
			yaw.seg_buf[i] = buff[i + 9];
			Sx.seg_buf[i] = buff[i + 13];
			Sy.seg_buf[i] = buff[i + 17];
			tunnel_yaw.seg_buf[i] = buff[i+26];
			navi_yaw.seg_buf[i]=buff[i+32];
		}
		data->If_get_path = buff[21];
		data->get_goal = buff[22];
		data->if_arrived=buff[23];
		data->close_flag=buff[24];
		data->need_tunnel=buff[25];
		data->if_on_attack = buff[30];
		//data->sentry_attitude_switch=buff[31];
		data->tunnel_yaw_error=tunnel_yaw.real_data;
		//data->navigate_yaw_target=navi_yaw.real_data;
		//data->if_will_activate_dafu=buff[36];
		data->seq=buff[36];
		data->navi_vx = Vx.real_data;
		i_count++;
		now_v_x=Vx.real_data;
		data->navi_vy = Vy.real_data;
		now_v_y=Vy.real_data;
		//      data->navi_vx=0;
		//      data->navi_vy=0;
		data->navi_yaw_diff = tunnel_yaw.real_data * 57.3f;
		data->current_x = Sx.real_data;
		data->current_y = Sy.real_data;

		if (data->navi_yaw_diff > 180.0f)
		{
			data->navi_yaw_diff -= 360;
		}
		else if (data->navi_yaw_diff < -180.0f)
		{
			data->navi_yaw_diff += 360;
		}

		if (fabs(data->navi_yaw_diff) < 30)
		{
			data->navi_yaw_diff = 0;
		}
		navi_tx_count = 0;
		data->navigate_yaw_target = INS.YawTotalAngle + (data->navi_yaw_diff);
		//
		data->yaw_tar=INS.Yaw+(data->navi_yaw_diff);
		if(data->yaw_tar>180.0f)
		{
			data->yaw_tar-=360.0f;
		}
		else if(data->yaw_tar< -180.0f)
		{
			data->yaw_tar+=360.0f;
		}
    }
}

uint8_t last_point;
uint8_t clear_count;
USBD_StatusTypeDef IOIOL;
uint8_t data_test[4];


float transform_angle=0.0f;
float dist_x=0.0f;
float dist_y=0.0f;
float diff_yaw=0.0f;

float transform_x=0.0f;
float transform_y=0.0f;
int sdfg=0;
void Navigation_Tx_Send(navigation_tx_t *data)
{
	//transform_angle = receive_gimbal_data.current_transform_angle * 2 * 3.14 / 360;
	// dist_x = -receive_gimbal_data.armor_dist * cos(transform_angle);
	// dist_y = -receive_gimbal_data.armor_dist * sin(transform_angle);

	data->nav_cmd_id = navigation_nav_id;
	if(game_state.game_progress!=0x04)
	{
		map_command.target_position_x=0;
		map_command.target_position_y=0;
		map_command.cmd_keyboard='E';
		sdfg++;
	}
	if(robot_status.robot_id==7)
	{
		 data->navi_set_x_pos=map_command.target_position_x;
		 data->navi_set_y_pos=map_command.target_position_y;
	}
	else if(robot_status.robot_id==107)//blue
	{
		data->navi_set_x_pos=28-map_command.target_position_x;
		data->navi_set_y_pos=15-map_command.target_position_y;
	}
	data->current_yaw = INS.Yaw;
	data->current_pitch = INS.Roll;
	// if( receive_gimbal_data.vision_state == vision_frount)
	// {
	// 	data->enemy_pose.if_on_vision=1;
	// }
	// else
	// {
	// 	data->enemy_pose.if_on_vision=0;
	// }
	data->enemy_pose.enemy_pos_x = dist_x;
	data->enemy_pose.enemy_pos_y = dist_y;
	Navigate_Tx_buff[0] = CONST_HEAD0;
	Navigate_Tx_buff[1] = 0x01;
	//  memcmp(Navigate_Tx_buff + 1, &data->nav_cmd_id,1);
	memcpy(Navigate_Tx_buff + 2, &data->navi_set_x_pos, 4);
	memcpy(Navigate_Tx_buff + 6, &data->navi_set_y_pos, 4);
	memcpy(Navigate_Tx_buff + 10, &data->current_yaw, 4);
	memcpy(Navigate_Tx_buff + 14, &data->current_pitch, 4);
	memcpy(Navigate_Tx_buff + 18, &data->enemy_pose.if_on_vision, 1);
	memcpy(Navigate_Tx_buff + 19, &data->enemy_pose.enemy_id, 1);
	memcpy(Navigate_Tx_buff + 20, &data->enemy_pose.enemy_pos_x, 2);
	memcpy(Navigate_Tx_buff + 22, &data->enemy_pose.enemy_pos_y, 2);
	Navigate_Tx_buff[navigation_tx_len - 1] = CONST_END0;
	IOIOL = (USBD_StatusTypeDef)CDC_Transmit_HS(Navigate_Tx_buff, navigation_tx_len);
}
uint16_t decision_HP=400;
uint16_t test_enemy_outpost_hp=1500;
uint16_t test_we_outpost_hp=1500;
uint16_t test_we_base_hp=5000;
uint8_t  test_game_proces=4;
uint16_t t17_mm_allowance=500;
int ppppppp;
void Decision_Tx_Send(Decision_tx_t *data)
{
	data->decision_cmd_id = navigation_decision_id;
	// memcpy(&data->sentry_decision_data, &decision.Judge_condition, sizeof(sentry_decision_data_t));
	memset(&data->sentry_decision_data,0,sizeof(sentry_decision_data_t));
	#ifdef DECISION_TEST
	data->game_remain_time=(420-(HAL_GetTick()/1000)%420);
	data->game_state =test_game_proces;
	data->projectile_allowance_17mm=t17_mm_allowance;
	data->current_hp = decision_HP;
	data->my_base_hp=test_we_base_hp;
    data->we_outpost_hp=test_we_outpost_hp;
	data->enemy_outpost_hp=test_enemy_outpost_hp;
	#else
	data->game_remain_time=game_state.stage_remain_time;
	data->projectile_allowance_17mm=projectile_allowance.projectile_allowance_17mm;
	data->current_hp = robot_status.current_HP;
	data->my_base_hp = game_robot_HP.we_base_HP;
	data->game_state = game_state.game_progress;
	if(robot_status.robot_id>=100)
	{
		data->we_outpost_hp=game_robot_HP.outpost_B_HP;
	}
	else
	{
				data->we_outpost_hp=game_robot_HP.outpost_R_HP;
	}
   // data->enemy_outpost_hp=game_robot_HP.enemy_outpost_HP;
	#endif
	//


	 if(game_state.game_progress!=0x04)
	{
		decision_datat_handle.if_get_manual_msg=0;
		decision_datat_handle.if_get_radar_msg=0;
	}
	data->if_get_manual_msg=decision_datat_handle.if_get_manual_msg;//decision.if_get_map_msg;
	data->if_get_radar_msg =decision_datat_handle.if_get_radar_msg;//decision.if_get_radar_msg;
	//

	data->remaining_energy_flags =0;

	//是否获取到云台手消息

	data->enemy_hero_y=0;
	data->enemy_hero_x=0;
	data->real_sentry_attitude_switch = sentry_info.state_info.state_bits.sentry_posture;
	//
	Decisin_Tx_buff[0] = CONST_HEAD0;
	Decisin_Tx_buff[1] = 0x02;
	//  memcmp(Decisin_Tx_buff + 1, &data->decision_cmd_id,1);
	memcpy(Decisin_Tx_buff + 2, &data->sentry_decision_data.sentry_decision_data_1,1);
	memcpy(Decisin_Tx_buff + 3, &data->sentry_decision_data.sentry_decision_data_2,1);
	memcpy(Decisin_Tx_buff + 4, &data->sentry_decision_data.sentry_decision_data_3,1);
	memcpy(Decisin_Tx_buff + 5, &data->sentry_decision_data.sentry_decision_data_4,1);
	memcpy(Decisin_Tx_buff + 6, &data->game_remain_time,2);
	memcpy(Decisin_Tx_buff + 8, &data->game_state,1);
	memcpy(Decisin_Tx_buff + 9, &data->projectile_allowance_17mm,2);
	memcpy(Decisin_Tx_buff + 11, &data->current_hp,2);
	memcpy(Decisin_Tx_buff + 13, &data->my_base_hp,2);
	memcpy(Decisin_Tx_buff + 15, &data->we_outpost_hp,2);
	memcpy(Decisin_Tx_buff + 17, &data->enemy_outpost_hp,2);
	memcpy(Decisin_Tx_buff + 19, &data->enemy_hero_x,2);
	memcpy(Decisin_Tx_buff + 21, &data->enemy_hero_y,2);
	memcpy(Decisin_Tx_buff + 23, &data->real_sentry_attitude_switch,1);
	memcpy(Decisin_Tx_buff + 24, &data->remaining_energy_flags,1);
	memcpy(Decisin_Tx_buff + 25, &data->if_get_manual_msg,1);
    memcpy(Decisin_Tx_buff + 26, &data->if_get_radar_msg,1);
	Decisin_Tx_buff[decision_tx_len - 1] = CONST_END0;
	//  memcpy(TX_Buff + 17, &data->sentry_decision_data.sentry_decision_data_1, 1);
	//  memcpy(TX_Buff + 18, &data->sentry_decision_data.sentry_decision_data_2, 1);
	//  memcpy(TX_Buff + 19, &data->sentry_decision_data.sentry_decision_data_3, 1);
	//  memcpy(TX_Buff + 20, &data->sentry_decision_data.sentry_decision_data_4, 1);
	//  memcpy(TX_Buff + 21, &data->game_remain_time, 2);
	//  memcpy(TX_Buff + 23, &data->game_state, 1);
	IOIOL =(USBD_StatusTypeDef) CDC_Transmit_HS(Decisin_Tx_buff, decision_tx_len);
//
}

void Serial_Data_Handle()
{
}
