#include "trigger.h"
#include "cmsis_os.h"
#include "math.h"
#include "stdlib.h"
#include "detect.h"
#include "system.h"
#include "bsp_transmit.h"
#include "string.h"
#include "Nautilus_Vision.h"
#define HEAT_CONTROL 1
#if HEAT_CONTROL
#endif
#define OUT_LIMIT_TIME 700
//锟斤拷锟斤拷锟斤拷锟??
#define ALLOWED_ERROR 1500
#define ONE_ANGLE  (8192*4)
#define TRIGGER_BACK_ANGLE  (8192)
#define RAPID_SPEED 4000
#define MAX_CURRENT 120
#define TRIGGER_START
//#undef TRIGGER_START
#define STATE_MACHINE_ALTER
pid_alg idle_mode_v_a;
pid_alg idle_mode_x_v;
//单发pid
pid_alg singal_mode_x_v;
pid_alg singal_mode_v_a;
//连发pid
pid_alg torrent_mode_v_a;
//反拨pid
pid_alg back_pos_circle;
pid_alg back_vel_circle;
//拨弹盘结构体
trigger_t  Trigger_s;
int ppppp=0;
uint32_t SWITCH_TIME=0;
int singal_time_cnt;
void Start_Trigger_Task(void const * argument)
{
	triggr_init(&Trigger_s);
    for(;;)
    {
		trigger_state_judge(&Trigger_s);
		#ifdef TRIGGER_START
	    trigger_calculate(&Trigger_s);
		#else
		set_motor_current(&hcan2,0x200,0,0,0,0);
		#endif
		osDelay(1);
    }
	
}
void trigger_state_judge(trigger_t *Trigger_s)
{
	//
	if(small_Yaw_Rx_Message.mode_rx.AGV_MODE_T.SHOOT_STATE_TX==SHOOT_DISABLE || toe_is_error(BOARD_TO_BOARD_TOE)==true)
	{
		//摩擦轮没开，拨盘也不能开
		Trigger_s->TRIGGER_STATE=TRIGGER_IDLE;
	}
	else
	{
	    switch(small_Yaw_Rx_Message.mode_rx.AGV_MODE_T.TRIGGER_STATE)
		{
			case TRIGGER_RC :
			{
				Trigger_RC_State_Choose(Trigger_s);
				break;
			}
			case TRIGGER_VISION :
			{
				Trigger_Vision_State_Choose(Trigger_s);
				break;
			}
			case TRIGGER_DISABLE :
			{
				Trigger_s->TRIGGER_STATE=TRIGGER_IDLE;
				break;
			}
			default :
			{
			    Trigger_s->TRIGGER_STATE=TRIGGER_IDLE;
				break;
			}
		}
		
	}
	Trigger_s->LAST_TRIGGER_STATE=Trigger_s->TRIGGER_STATE;
}
void Trigger_Vision_State_Choose(trigger_t *Vision_Choose)
{
    Vision_Fire_Conttrol(&fire_control);
	
	switch(Vision_Choose->TRIGGER_STATE)
	{
		case TRIGGER_IDLE :
		{
			if(Vision_Choose->VISION_MODE==SHOOT_DAFU)
			{
				if(fire_control.if_vision_allow_fire==true)
				{
					if(HAL_GetTick()-SWITCH_TIME>500)
					{
						Vision_Choose->TRIGGER_STATE=SINGAL_MODE;
					}
					else
					{
						Vision_Choose->TRIGGER_STATE=TRIGGER_IDLE;
					}
				}
				else
				{
					Vision_Choose->TRIGGER_STATE=TRIGGER_IDLE;
				}
			}
			else //if(Vision_Choose->VISION_MODE==SHOOT_ARMER)
			{
				if(fire_control.if_vision_allow_fire==true)
				{
					Vision_Choose->TRIGGER_STATE=RAPID_MODE;
				}
				else
				{
					Vision_Choose->TRIGGER_STATE=TRIGGER_IDLE;
				}
			}
			break;
		}
		case SINGAL_MODE :
		{
			singal_to_idle(Vision_Choose);
			break;
		}
		case RAPID_MODE :
		{
			if(fire_control.if_vision_allow_fire==true)
			{
				Vision_Choose->TRIGGER_STATE=RAPID_MODE;
			}
			else
			{
				Vision_Choose->TRIGGER_STATE=TRIGGER_IDLE;
			}
			break;
		}
		default :
		{
			Vision_Choose->TRIGGER_STATE=TRIGGER_IDLE;
		}
	}
}
void Trigger_RC_State_Choose(trigger_t *RC_Choose)
{
	switch(RC_Choose->TRIGGER_STATE)
	{
		case TRIGGER_IDLE :
		{
			if(small_Yaw_Rx_Message.mode_rx.AGV_MODE_T.wheel_state==DOWN_SHORT)
			{
				RC_Choose->TRIGGER_STATE=SINGAL_MODE;
			}
			else if (small_Yaw_Rx_Message.mode_rx.AGV_MODE_T.wheel_state==DOWN_LONG)
			{
				RC_Choose->TRIGGER_STATE=RAPID_MODE;
			}
			else
			{
				RC_Choose->TRIGGER_STATE=TRIGGER_IDLE;
			}
			break;
		}
		case SINGAL_MODE :
		{
		    singal_to_idle(RC_Choose);
			break;
		}
		case RAPID_MODE :
		{
			if(small_Yaw_Rx_Message.mode_rx.AGV_MODE_T.wheel_state==DOWN_LONG)
			{
				RC_Choose->TRIGGER_STATE=RAPID_MODE;
			}
			else
			{
				RC_Choose->TRIGGER_STATE=TRIGGER_IDLE;
			}
			break;
		}
		default :
		{
			RC_Choose->TRIGGER_STATE=TRIGGER_IDLE;
			break;
		}
	}
}
void Heat_Control(trigger_t *Trigger_S)
{
	//10，30，90
	if(small_Yaw_Rx_Message.shoot_cooling_val<30)
	{
		Trigger_S->rapid_mode.shoot_freq= con_freq_10;
		Trigger_S->shoot_remain_limit = trig_10_power_limit;
	}
	else if(small_Yaw_Rx_Message.shoot_cooling_val==30)
	{
		Trigger_S->rapid_mode.shoot_freq = con_freq_12;
		Trigger_S->shoot_remain_limit = trig_30_power_limit ;
	}
	else if(small_Yaw_Rx_Message.shoot_cooling_val==60)
	{   
		Trigger_S->rapid_mode.shoot_freq= con_freq_15;
		Trigger_S->shoot_remain_limit = trig_30_power_limit;
	}
	else if(small_Yaw_Rx_Message.shoot_cooling_val==90)
	{
		Trigger_S->rapid_mode.shoot_freq = con_freq_20;
		Trigger_S->shoot_remain_limit= trig_60_power_limit;
	}
	else if(small_Yaw_Rx_Message.shoot_cooling_val>60)
	{
		Trigger_S->rapid_mode.shoot_freq = con_freq_20;
		Trigger_S->shoot_remain_limit = trig_90_power_limit;
	}
	else 
	{ 
	    Trigger_S->rapid_mode.shoot_freq= con_freq_10;
		Trigger_S->shoot_remain_limit= trig_10_power_limit; 
	}
	if(small_Yaw_Rx_Message.shoot_heat_val_now>(small_Yaw_Rx_Message.shoot_heat_limit-Trigger_S->shoot_remain_limit))
	{
		Trigger_S->rapid_mode.shoot_freq=0;
	//	Trigger_S->singal_mode.singal_record_ecd=trigger_motor_2006.total_ecd-ONE_ANGLE;
	}
	else
	{
		Trigger_S->rapid_mode.shoot_freq=Trigger_S->rapid_mode.shoot_freq;
	}   
	Trigger_S->rapid_mode.shoot_freq=20;
//	Trigger_S->singal_mode.singal_record_ecd=trigger_motor_2006.total_ecd-ONE_ANGLE;
}
//Small_Yaw_data
// int singal_time_cnt=0;
// int16_t  JAM_CNT=0;
// void judge_jam(trigger_t *Trigger_S)
// {
// 	if(Trigger_S->if_trigger_jam==false)
// 	{
// 		if(Trigger_S->TRIGGER_STATE==SINGAL_MODE || Trigger_S->TRIGGER_STATE==RAPID_MODE)
// 		{
// 			if(abs(trigger_motor_2006.speed_rpm)<22 && abs(trigger_motor_2006.given_current)>MAX_CURRENT )
// 			{	
// 				JAM_CNT++;
// 			}
// 			else
// 			{
// 				JAM_CNT--;
// 				if(JAM_CNT<0)
// 				{
// 					JAM_CNT=0;
// 				}
// 			}
// 			if(JAM_CNT>=60)
// 			{
// 				//
// 				Trigger_S->if_trigger_jam=true;
// 				Trigger_S->trigger_total_cnt++;
// 				// if(Trigger_S->TRIGGER_STATE==RAPID_MODE)
// 				// {
// 				// 	Trigger_S->trigger_rapid_cnt++;
// 				// }
// 				// if(Trigger_S->trigger_rapid_cnt>=3)
// 				// {
// 				// 	Trigger_S->trigger_rapid_cnt=0;
// 				// 	Trigger_S->TRIGGER_STATE=TRIGGER_IDLE;
// 				// 	Trigger_S->PREVIOUS_TRIGGER_MODE=TRIGGER_IDLE;
// 				// 	Trigger_S->if_trigger_jam=false;
// 				// 	JAM_CNT=0;
// 				// 	return;
// 				// }
// 				Trigger_S->PREVIOUS_TRIGGER_MODE=Trigger_S->TRIGGER_STATE;
// 			    Trigger_S->TRIGGER_STATE=JAM_BACK;
// 				JAM_CNT=0;
// 			}
// 		}
//     }
// 	else if(Trigger_S->if_trigger_jam==true)
// 	{
// 		JAM_CNT=0;
// 		Trigger_S->TRIGGER_STATE=JAM_BACK;
// 	}
// }
//my_pid_init(&test_x_v,0.4,0.05,0,15,8000);
//my_pid_init(&test_v_a,11,0.05,0.1,300,16200);
void trigger_calculate(trigger_t *Trigger_S)
{
	Heat_Control(Trigger_S);
	switch(Trigger_S->TRIGGER_STATE)
	{
		case RAPID_MODE:
		{
			if(trigger_detect.if_need_back==true)
			{
				back_calculate(Trigger_S);
			}
			else
			{
				rapid_calculate(Trigger_S);
			}
			break;
		}
		case SINGAL_MODE:
		{
			if(trigger_detect.if_need_back==true)
			{
				back_calculate(Trigger_S);
			}
			else
			{
				singal_calculate(Trigger_S);
			}
			break;
		}
		case TRIGGER_IDLE:
		{
			idle_handle(Trigger_S);
			break;
		}
		default:
		{
			idle_handle(Trigger_S);
			break;
		}
	}
	//TRIGGER_ENABLE;
}

void rapid_calculate(trigger_t *Trigger_S)
{
	Trigger_S->idle_mode.idle_record_ecd=trigger_motor_2006.total_ecd;
	Trigger_S->rapid_mode.rapid_tar_speed=Trigger_S->rapid_mode.shoot_freq * trig_1fps_speed;
	Trigger_S->current_send=my_pid_alg(&torrent_mode_v_a,trigger_motor_2006.speed_rpm,Trigger_S->rapid_mode.rapid_tar_speed);
    Trigger_S->back_record_ecd=trigger_motor_2006.total_ecd;
	Trigger_S->singal_mode.singal_record_ecd=trigger_motor_2006.total_ecd;
//	judge_jam(Trigger_S);
//	if(rc_ctrl.mouse.KEY_L_State==NOP &&rc_ctrl.mouse.LAST_KEY_L_State==LONG_PRESS)
//	{
//		Trigger_S->TRIGGER_STATE=TRIGGER_IDLE;
//	}
}

void singal_calculate(trigger_t *Trigger_S)
{
	Trigger_S->singal_mode.singal_tar_ecd=Trigger_S->singal_mode.singal_record_ecd+ONE_ANGLE;
	                        my_pid_alg(&singal_mode_x_v,trigger_motor_2006.total_ecd,Trigger_S->singal_mode.singal_tar_ecd);
	Trigger_S->current_send=my_pid_alg(&singal_mode_v_a,trigger_motor_2006.speed_rpm,singal_mode_x_v.tot_out);
	//记录空闲和反拨的目标ecd
	Trigger_S->back_record_ecd=trigger_motor_2006.total_ecd;
	Trigger_S->idle_mode.idle_record_ecd=trigger_motor_2006.total_ecd;
	//singal_to_idle(Trigger_S);
}
void idle_handle(trigger_t *Trigger_S)
{
	Trigger_S->idle_mode.idle_tar_ecd=trigger_motor_2006.total_ecd;
	                        my_pid_alg(&idle_mode_x_v,trigger_motor_2006.total_ecd,Trigger_S->idle_mode.idle_tar_ecd);
	Trigger_S->current_send=my_pid_alg(&idle_mode_v_a,trigger_motor_2006.speed_rpm,idle_mode_x_v.tot_out);
	//记录单发和反拨的目标ecd
	Trigger_S->back_record_ecd=trigger_motor_2006.total_ecd;
	Trigger_S->singal_mode.singal_record_ecd=trigger_motor_2006.total_ecd;
}
void singal_to_idle(trigger_t *Trigger_S)
{
	//Trigger_S->singal_record_ecd=trigger_motor_2006.total_ecd;
	if(Trigger_S->TRIGGER_STATE==SINGAL_MODE)
	{
		if(labs((Trigger_S->singal_mode.singal_tar_ecd-trigger_motor_2006.total_ecd))<2000)
		{
			Trigger_S->TRIGGER_STATE=TRIGGER_IDLE;
			SWITCH_TIME=HAL_GetTick();
		}
		else 
		{
			Trigger_S->singal_mode.singal_cnt=HAL_GetTick()-Trigger_S->singal_mode.singal_time;
			//超时检测
			//singal_time_cnt++;
			if(Trigger_S->singal_mode.singal_cnt>SINGAL_MAX_TIME)
			{
				 singal_time_cnt=0;
				Trigger_S->TRIGGER_STATE=TRIGGER_IDLE;
				//记录单发切换到空闲的时刻
				SWITCH_TIME=HAL_GetTick();
			}
		}
	}
}
void back_calculate(trigger_t *Trigger_S)
{
	Trigger_S->idle_mode.idle_record_ecd=trigger_motor_2006.total_ecd;
	Trigger_S->singal_mode.singal_record_ecd=trigger_motor_2006.total_ecd;
	//
	Trigger_S->back_ecd=Trigger_S->back_record_ecd-TRIGGER_BACK_ANGLE;
	                        my_pid_alg(&singal_mode_x_v,trigger_motor_2006.total_ecd,Trigger_S->back_ecd);
	Trigger_S->current_send=my_pid_alg(&singal_mode_v_a,trigger_motor_2006.speed_rpm,singal_mode_x_v.tot_out);
	//end_back_mode(Trigger_S);
}

// void end_back_mode(trigger_t *Trigger_S)
// {
// 	// if(Trigger_S->TRIGGER_STATE==JAM_BACK)
// 	// {
// 		if(Trigger_S->if_trigger_jam==true)
// 		{
// 			if(abs(Trigger_S->back_ecd-trigger_motor_2006.total_ecd)<ALLOWED_ERROR)
// 			{
// 				Trigger_S->if_trigger_jam=false;
// 			}
// 			else
// 			{
// 				Trigger_S->back_cnt++;
// 				if(Trigger_S->back_cnt>OUT_LIMIT_TIME)
// 				{
// 					Trigger_S->if_trigger_jam=false;
// 					//Trigger_S->TRIGGER_STATE=TRIGGER_IDLE;
// 					Trigger_S->back_cnt=0;
// 				}
// 			}
// 		}
// 		else if(Trigger_S->if_trigger_jam==false)
// 		{
// 			if(Trigger_S->PREVIOUS_TRIGGER_MODE==SINGAL_MODE)
// 			{
// 				Trigger_S->TRIGGER_STATE=SINGAL_MODE;
// 			}
// 			else if(Trigger_S->PREVIOUS_TRIGGER_MODE==RAPID_MODE)
// 			{
// 				Trigger_S->TRIGGER_STATE=RAPID_MODE;
// 			}
// 			else
// 			{
// 				Trigger_S->TRIGGER_STATE=TRIGGER_IDLE;
// 			}
// 			Trigger_S->back_cnt=0;
// 		}
//     //}
// }
//判断是否发弹，武科：
// bool IF_SHOOT=0;
// void WUST_judge_if_fire(void)
// {
// 	//瞄到敌人后，判断当前小yaw的实际角度是否在视觉给定的目标误差范围内，如果在就发弹
// 	if(wust_vision_rx.appear==true)
// 	{
// 		if(shoot_machine.SHOOT_STATE==SHOOT_START)
// 		{
// 			if((fabs(Small_Yaw_data.vision.wust_tar_yaw-INS.YawTotalAngle) <= wust_vision_rx.enable_yaw_diff ) && (fabs(Small_Yaw_data.big_follow_small_tar_pitch-INS.Roll) <= wust_vision_rx.enable_pitch_diff *1.5f))
// 			{
// 				//Shoot_Judge->SHOOT_STATE=SHOOT_START;;
// 				IF_SHOOT=true;
// 			}
// 			else
// 			{
// 			//	Shoot_Judge->SHOOT_STATE=SHOOT_DISABLE;
// 				IF_SHOOT=false;
// 			}
// 		}
// 		else
// 		{
// 			IF_SHOOT=false;
// 		}
//     }
// 	else
// 	{
// 		IF_SHOOT=false;
// 	}
// }
// void Heat_Control(trigger_t *Trigger_S)
// {

// //  if(r)
// //  {
// //  
//    if(small_yaw_rx_data.shoot_heat>=260-trig_outpost_power_limit )
// 	{
// 	    Trigger_S->shoot_freq=0;
// 	}
//    else 
// 	{
// 	    Trigger_S->shoot_freq=con_freq_20;
//    }
   
// //  }
// //   else  Trigger_S->shoot_freq=con_freq_20;
// }
//2.7
/*************以下为波胆盘初始化******************/
void triggr_init(trigger_t *Trigger_S)
{
	memset(Trigger_S,0,sizeof(*Trigger_S));
	my_pid_init(&singal_mode_x_v,0.1,0.05,0,0,3500);
	my_pid_init(&singal_mode_v_a,14,0.05,0,100,9900);
	my_pid_init(&torrent_mode_v_a,14,0.05,0,100,9900);
	my_pid_init(&idle_mode_x_v,0.1,0.05,0,0,3500);
	my_pid_init(&idle_mode_v_a,3,0,0,100,9900);
	my_pid_init(&back_pos_circle,0.1,0.05,0,0,3500);
	my_pid_init(&back_vel_circle,14,0.05,0,100,9900);
	Trigger_S->TRIGGER_STATE=TRIGGER_IDLE;
	Trigger_S->idle_mode.idle_record_ecd=trigger_motor_2006.total_ecd;
	Trigger_S->idle_mode.idle_tar_ecd=trigger_motor_2006.total_ecd;

	Trigger_S->singal_mode.singal_tar_ecd=trigger_motor_2006.total_ecd;
	Trigger_S->singal_mode.singal_record_ecd=trigger_motor_2006.total_ecd;

	Trigger_S->back_record_ecd=trigger_motor_2006.total_ecd;
		//Trigger_S->TRIGGER_CTRL_MODE=TRIGGER_RC_CTRL;
}
