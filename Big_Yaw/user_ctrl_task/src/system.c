#include "system.h"
#include "cmsis_os2.h"
#include "dm_02_rc_control.h"
//#include "macro_define.h"
// #include "Chassis_Control.h"
// #include "Big_Yaw.h"
// #include "Small_Yaw.h"
//
#define RC_MODE 0
#define PC_AGV_MODE 1
//
#include "navigation.h"
#include "referee.h"
#include "detect.h"
#include "decision.h"
/*
德州仪器不会因为你打电赛就把他们家的板子送给你，但DJI真的会白送你价值4000块钱的椅子
*/
/*
机械小yaw折叠下去后大yaw和底盘之间无法相对运动，导致底盘跟随大yaw的方案不可行，这里准备直接让底盘自己转
*/
//1:云台，0底盘
AGV_centery_system AGV_system;
bool mode_switch_flag=RC_MODE;
void Start_System_Task(void const * argument)
{
	/* USER CODE BEGIN Start_System_Task */
	system_init(&AGV_system);
	/* Infinite loop */
	for(;;)
	{
		AGV_Task_Schedul(&AGV_system);
		osDelay(1);
	}
	/* USER CODE END Start_System_Task */
}
//系统初始化
void system_init(AGV_centery_system * system_init)
{
	system_init->AGV_mode_switch=RC_CTRL;
	system_init->AGV_Chassis.AGV_set_v_x=0;
	system_init->AGV_Chassis.AGV_set_v_y=0;
	system_init->AGV_Chassis.GYRO_MODE=NO_GYRO;
	system_init->AGV_Chassis.chassis_move_mode=NO_MOVE;
	system_init->system_if_cut_power=false;
}
//系统复位
void system_reset(AGV_centery_system * system_reset)
{

}
/**哨兵控制系统任务调度**/
void AGV_Task_Schedul(AGV_centery_system *AGV_system)
{
	//遥控器和全自动模式切换
	AGV_mode_choose(AGV_system);
	//整机状态机调度
	AGV_State_Choose(AGV_system);
}
void AGV_mode_choose(AGV_centery_system * chassis)
{
	if(mode_switch_flag==RC_MODE)
	{
		chassis->AGV_mode_switch=RC_CTRL;
	}
	else if(mode_switch_flag==PC_AGV_MODE)
	{
		chassis->AGV_mode_switch=PC_AGV;
	}
}
void AGV_State_Choose(AGV_centery_system * AGV_mode)
{
	if(AGV_mode->AGV_mode_switch==RC_CTRL)
	{
		Chassis_RC_State_Choose(AGV_mode);
        Big_Yaw_RC_State_Choose(AGV_mode);
		Small_Yaw_RC_State_Choose(AGV_mode);
		AGV_RC_Shoot_mode_Choose(AGV_mode);
	}
	else if(AGV_mode->AGV_mode_switch==PC_AGV)
	{
		Chassis_PC_State_Choose(AGV_mode);
		Small_Yaw_PC_State_Choose(AGV_mode);
		Big_Yaw_PC_State_Choose(AGV_mode);
		AGV_PC_Shoot_mode_Choose(AGV_mode);
	}
}
/*********底盘模式切换******/
//
//折叠和展开过程速度为0;
void Chassis_RC_State_Choose(AGV_centery_system * Chassis_RC)
{
	if((rc_ctrl.rc.s_l==1 || rc_ctrl.rc.s_l==3) && toe_is_error(DBUS_TOE)==false)
	{
		switch(rc_ctrl.rc.s_r)
		{
			case 2:
			{
				Chassis_RC->AGV_Chassis.chassis_move_mode=NO_MOVE;
				Chassis_RC->AGV_Chassis.GYRO_MODE=NO_GYRO;
				break;
			}
			case 3:
			{
				if(rc_ctrl.rc.s_l==1)
				{
					Chassis_RC->AGV_Chassis.chassis_move_mode=NORMAL_MOVE;
					Chassis_RC->AGV_Chassis.GYRO_MODE=FOLLOW_GYRO;
				}
				else if(rc_ctrl.rc.s_l==3)
				{
					Chassis_RC->AGV_Chassis.chassis_move_mode=NORMAL_MOVE;
					if(Big_Yaw_Rx_Message.FOLD_GIMBAL_STATE==FOLDING)
					{
						Chassis_RC->AGV_Chassis.GYRO_MODE=FOLLOW_GYRO;
					}
					else
					{
						//折叠完后由导航发来的yaw做目标值控制底盘转向
						Chassis_RC->AGV_Chassis.GYRO_MODE=RC_CONTROLRD_GRYO;
					}
					//Chassis_RC->AGV_Chassis.GYRO_MODE=CONTROLED_GRYO;
				}
				else
				{
					Chassis_RC->AGV_Chassis.chassis_move_mode=NO_MOVE;
				    Chassis_RC->AGV_Chassis.GYRO_MODE=NO_GYRO;
				}
				break;
			}
			case 1:
			{
				if(rc_ctrl.rc.s_l==1)
				{
					//测试模式下无导航时遥控器移动，有导航时上位机控制移动
					if(navigation_rx.if_arrived==0 && navigation_rx.If_get_path==1 && toe_is_error(NAVIGATION_TOE)==false)
					{
						Chassis_RC->AGV_Chassis.chassis_move_mode=NAVIGATE_MOVE;
					}
					else
					{
						Chassis_RC->AGV_Chassis.chassis_move_mode=NORMAL_MOVE;
					}
					if(navigation_rx.need_tunnel==true && toe_is_error(NAVIGATION_TOE)==false)
				    {
						//还在折叠时底盘跟随回正
						if(Big_Yaw_Rx_Message.FOLD_GIMBAL_STATE==FOLDING)
						{
							Chassis_RC->AGV_Chassis.GYRO_MODE=FOLLOW_GYRO;
						}
						else
						{
							//折叠完后由导航发来的yaw做目标值控制底盘转向
							Chassis_RC->AGV_Chassis.GYRO_MODE=NAV_CONTROLED_GRYO;
						}
					}
					else
					{
						if(Chassis_RC->AGV_Chassis.if_need_follow==true)
						{
							Chassis_RC->AGV_Chassis.GYRO_MODE=FOLLOW_GYRO;
						}
						else
						{
							if(decision.Judge_condition.IF_5s_NotFound==true)
							{
								Chassis_RC->AGV_Chassis.GYRO_MODE=LOW_SPEED_GYRO;
							}
							else if(decision.Judge_condition.IF_3s_NotFound==true)
							{
								Chassis_RC->AGV_Chassis.GYRO_MODE=MID_SPEED_GYRO;
							}
							else
							{
								Chassis_RC->AGV_Chassis.GYRO_MODE=CHANGE_SPEED_GYRO;
							}
						}
					}
//                  不陀螺
					//Chassis_RC->AGV_Chassis.GYRO_MODE=NO_GYRO;
				}
				else if(rc_ctrl.rc.s_l==3)
				{
					Chassis_RC->AGV_Chassis.chassis_move_mode=NORMAL_MOVE;
					if(Big_Yaw_Rx_Message.FOLD_GIMBAL_STATE==FOLDING)
					{
						Chassis_RC->AGV_Chassis.GYRO_MODE=FOLLOW_GYRO;
					}
					else
					{
						//折叠完后由导航发来的yaw做目标值控制底盘转向
						Chassis_RC->AGV_Chassis.GYRO_MODE=RC_CONTROLRD_GRYO;
					}
				}
				else
				{
                    Chassis_RC->AGV_Chassis.chassis_move_mode=NO_MOVE;
					Chassis_RC->AGV_Chassis.GYRO_MODE=NO_GYRO;
				}
				break;
			}
			default:
			{
				Chassis_RC->AGV_Chassis.chassis_move_mode=NO_MOVE;
				Chassis_RC->AGV_Chassis.GYRO_MODE=NO_GYRO;
				break;
			}
		}
    }
	else
	{
		Chassis_RC->AGV_Chassis.chassis_move_mode=NO_MOVE;
		Chassis_RC->AGV_Chassis.GYRO_MODE=NO_GYRO;
	}
	Chassis_set_speed(Chassis_RC);
}
//
void Chassis_PC_State_Choose(AGV_centery_system * AGV_Chassis)
{
	if((rc_ctrl.rc.s_l==1 || rc_ctrl.rc.s_l==3)&& toe_is_error(DBUS_TOE)==false && robot_status.power_management_chassis_output==1)
	{
		//比赛开始后才能动
		if(game_state.game_progress==4)
		{
			if(toe_is_error(NAVIGATION_TOE)==false)
			{
				AGV_Chassis->AGV_Chassis.chassis_move_mode=NAVIGATE_MOVE;
			}
			else
			{
				AGV_Chassis->AGV_Chassis.chassis_move_mode=NO_MOVE;
			}
				//收到果冻标志位后改为跟随
			if(navigation_rx.need_tunnel==true && toe_is_error(NAVIGATION_TOE)==false)
			{
				//折叠
				if(Big_Yaw_Rx_Message.FOLD_GIMBAL_STATE==FOLDING)
				{
					//跟随到指定角度
					AGV_Chassis->AGV_Chassis.GYRO_MODE=FOLLOW_GYRO;
				}
				else
				{
					//折叠完后由导航发来的yaw做目标值控制底盘转向
					AGV_Chassis->AGV_Chassis.GYRO_MODE=NAV_CONTROLED_GRYO;
				}
			}
			else
			{
				//展开
				//受击后变速变速小陀螺，后面再加
				if(AGV_Chassis->AGV_Chassis.if_need_follow==true && (Big_Yaw_Rx_Message.VISION_STATE==ENEMY_LOST || Big_Yaw_Rx_Message.VISION_STATE==VISION_LOST))
				{
					AGV_Chassis->AGV_Chassis.GYRO_MODE=FOLLOW_GYRO;
			    }
				else
				{
					if(decision.Judge_condition.IF_5s_NotFound==true)
					{
						AGV_Chassis->AGV_Chassis.GYRO_MODE=LOW_SPEED_GYRO;
					}
					else if(decision.Judge_condition.IF_3s_NotFound==true)
					{
						AGV_Chassis->AGV_Chassis.GYRO_MODE=MID_SPEED_GYRO;
					}
					else
					{
						AGV_Chassis->AGV_Chassis.GYRO_MODE=CHANGE_SPEED_GYRO;
					}
				}
			}
		}
		else
		{
			AGV_Chassis->AGV_Chassis.chassis_move_mode=NO_MOVE;
			AGV_Chassis->AGV_Chassis.GYRO_MODE=NO_GYRO;
		}
	}
	else
	{
		AGV_Chassis->AGV_Chassis.chassis_move_mode=NO_MOVE;
		AGV_Chassis->AGV_Chassis.GYRO_MODE=NO_GYRO;
	}
	Chassis_set_speed(AGV_Chassis);
}
//底盘速度设函数
void Chassis_set_speed(AGV_centery_system * Chassis_speed)
{
	switch(Chassis_speed->AGV_Chassis.chassis_move_mode)
	{
		case NO_MOVE:
		{
			Chassis_speed->AGV_Chassis.AGV_set_v_x=0;
			Chassis_speed->AGV_Chassis.AGV_set_v_y=0;
			break;
		}
		case NORMAL_MOVE:
		{
			//速度控制在0.6m/s以内
			Chassis_speed->AGV_Chassis.AGV_set_v_x=(-rc_ctrl.rc.ch[1]/660.0f)*1.5f;
			Chassis_speed->AGV_Chassis.AGV_set_v_y=(rc_ctrl.rc.ch[0]/660.0f)*1.5f;
			break;
		}
		case NAVIGATE_MOVE:
		{
			Chassis_speed->AGV_Chassis.AGV_set_v_x=navigation_rx.navi_vx;
			Chassis_speed->AGV_Chassis.AGV_set_v_y=navigation_rx.navi_vy;
			break;
		}
		default :
		{
			Chassis_speed->AGV_Chassis.AGV_set_v_x=0;
			Chassis_speed->AGV_Chassis.AGV_set_v_y=0;
			break;
		}
	}
}
/********以下为大yaw模式控制***********/
//遥控器控制
void Big_Yaw_RC_State_Choose(AGV_centery_system * Big_Yaw_State_Choose)
{
	if(toe_is_error(DBUS_TOE)==false)
	{
		if(rc_ctrl.rc.s_l==1)
		{
			if(rc_ctrl.rc.s_r==1)
			{
				if(navigation_rx.need_tunnel==1 && toe_is_error(NAVIGATION_TOE)==false)
				{
					//过洞
					Big_Yaw_State_Choose->big_yaw_handle.BIG_YAW_AGV_STATE=BIG_YAW_LOCK;
					//Big_Yaw_State_Choose->big_yaw_handle.BIG_YAW_AGV_STATE=BIG_YAW_CRUISE;
				}
				else
				{
					if(Big_Yaw_Rx_Message.VISION_STATE==ENEMY_FRONT || Big_Yaw_Rx_Message.VISION_STATE==ENEMY_BACK)
					{
						//自瞄
						Big_Yaw_State_Choose->big_yaw_handle.BIG_YAW_AGV_STATE=BIG_YAW_BACK_CENTER;
									//		Big_Yaw_State_Choose->big_yaw_handle.BIG_YAW_AGV_STATE=BIG_YAW_CRUISE;
					}
					else
					{
						//巡航
						if(Big_Yaw_State_Choose->AGV_Chassis.if_need_follow==true)
						{
							Big_Yaw_State_Choose->big_yaw_handle.BIG_YAW_AGV_STATE=BIG_YAW_NAVIGATE;
						}
						else
						{
							Big_Yaw_State_Choose->big_yaw_handle.BIG_YAW_AGV_STATE=BIG_YAW_CRUISE;
						}
					}
				}
			}
			else
			{
				Big_Yaw_State_Choose->big_yaw_handle.BIG_YAW_AGV_STATE=BIG_YAW_FOLLOW_SMALL_YAW;
			}
		}
		else if(rc_ctrl.rc.s_l==3)
		{
			//折叠模式下运动
			if(rc_ctrl.rc.s_r==2)
			{
				Big_Yaw_State_Choose->big_yaw_handle.BIG_YAW_AGV_STATE=BIG_YAW_RC;
			}
			else if((rc_ctrl.rc.s_r==3 || rc_ctrl.rc.s_r==1  ) )
		    {
				Big_Yaw_State_Choose->big_yaw_handle.BIG_YAW_AGV_STATE=BIG_YAW_LOCK;
			}
			else
			{
				Big_Yaw_State_Choose->big_yaw_handle.BIG_YAW_AGV_STATE=BIG_YAW_DISABLE;
			}
		}
		else if(rc_ctrl.rc.s_l==2)
		{
			Big_Yaw_State_Choose->big_yaw_handle.BIG_YAW_AGV_STATE=BIG_YAW_DISABLE;
		}
		else
		{
			Big_Yaw_State_Choose->big_yaw_handle.BIG_YAW_AGV_STATE=BIG_YAW_DISABLE;
		}
    }
	else
	{
		Big_Yaw_State_Choose->big_yaw_handle.BIG_YAW_AGV_STATE=BIG_YAW_DISABLE;
	}
}

void Big_Yaw_PC_State_Choose(AGV_centery_system * Big_Yaw_State_Choose)
{
	if((rc_ctrl.rc.s_l==1 || rc_ctrl.rc.s_l==3)&& toe_is_error(DBUS_TOE)==false)
	{
		if(navigation_rx.need_tunnel==1 && toe_is_error(NAVIGATION_TOE)==false)
		{
			//过洞优先级最高
			Big_Yaw_State_Choose->big_yaw_handle.BIG_YAW_AGV_STATE=BIG_YAW_NAVIGATE;
		}
		else
		{
			if((Big_Yaw_Rx_Message.VISION_STATE==ENEMY_FRONT || Big_Yaw_Rx_Message.VISION_STATE==ENEMY_BACK))//&& toe_is_error(BOARD_TO_BOARD_TOE)==false)
			{
				//自瞄
				Big_Yaw_State_Choose->big_yaw_handle.BIG_YAW_AGV_STATE=BIG_YAW_BACK_CENTER;
			}
			else
			{
				if(Big_Yaw_State_Choose->AGV_Chassis.if_need_follow==true)
				{
				//巡航
					Big_Yaw_State_Choose->big_yaw_handle.BIG_YAW_AGV_STATE=BIG_YAW_NAVIGATE;
				}
				else
				{
					Big_Yaw_State_Choose->big_yaw_handle.BIG_YAW_AGV_STATE=BIG_YAW_CRUISE;
				}
			}
		}
	}
	else
	{
		Big_Yaw_State_Choose->big_yaw_handle.BIG_YAW_AGV_STATE=BIG_YAW_DISABLE;
	}
}
//发射机构
void AGV_RC_Shoot_mode_Choose(AGV_centery_system * Shoot_State_Choose)
{
	if((rc_ctrl.rc.s_l==1) && toe_is_error(DBUS_TOE)==false)
	{
		if(rc_ctrl.rc.s_r==1)
		{
			if(Big_Yaw_Rx_Message.FOLD_GIMBAL_STATE !=UNFOLD || toe_is_error(BOARD_TO_BOARD_TOE)==true)
			{
				Shoot_State_Choose->Shoot_Handle.SHOOT_STATE=SHOOT_DISABLE;
				Shoot_State_Choose->Shoot_Handle.TRIG_MODE=TRIGGER_DISABLE;
			}
			else
			{
				Shoot_State_Choose->Shoot_Handle.SHOOT_STATE=SHOOT_ENABLE;
				if(Big_Yaw_Rx_Message.if_lock_enemy==true)
				{
					Shoot_State_Choose->Shoot_Handle.TRIG_MODE=TRIGGER_VISION;
				}
				else
				{
					Shoot_State_Choose->Shoot_Handle.TRIG_MODE=TRIGGER_VISION;
				}
			}
		}
		else if(rc_ctrl.rc.s_r==3)
		{
			Shoot_State_Choose->Shoot_Handle.SHOOT_STATE=SHOOT_DISABLE;
			Shoot_State_Choose->Shoot_Handle.TRIG_MODE=TRIGGER_DISABLE;
		}
		else if(rc_ctrl.rc.s_r==2)
		{
			Shoot_State_Choose->Shoot_Handle.SHOOT_STATE=SHOOT_ENABLE;
			Shoot_State_Choose->Shoot_Handle.TRIG_MODE=TRIGGER_RC;
		}
		else
		{
			Shoot_State_Choose->Shoot_Handle.SHOOT_STATE=SHOOT_DISABLE;
			Shoot_State_Choose->Shoot_Handle.TRIG_MODE=TRIGGER_DISABLE;
		}
	}
	else
	{
		Shoot_State_Choose->Shoot_Handle.SHOOT_STATE=SHOOT_DISABLE;
		Shoot_State_Choose->Shoot_Handle.TRIG_MODE=TRIGGER_DISABLE;
	}
}
void AGV_PC_Shoot_mode_Choose(AGV_centery_system * Shoot_State_Choose)
{
	if((rc_ctrl.rc.s_l==1 || rc_ctrl.rc.s_l==3) && toe_is_error(DBUS_TOE)==false)
	{
		if(game_state.game_progress==4)
		{
			//接收小yaw反馈的折叠状态，如果云台不处于展开状态则不开发射机构
			if(Big_Yaw_Rx_Message.FOLD_GIMBAL_STATE !=UNFOLD || toe_is_error(BOARD_TO_BOARD_TOE)==true)
			{
				Shoot_State_Choose->Shoot_Handle.SHOOT_STATE=SHOOT_DISABLE;
				Shoot_State_Choose->Shoot_Handle.TRIG_MODE=TRIGGER_DISABLE;
			}
			else
			{
//              if((navigation_rx.need_tunnel==true && toe_is_error(NAVIGATION_TOE)==false))
//				{
//					Shoot_State_Choose->Shoot_Handle.SHOOT_STATE=SHOOT_DISABLE;
//				}
//				else
//				{
					Shoot_State_Choose->Shoot_Handle.SHOOT_STATE=SHOOT_ENABLE;
				//}
				Shoot_State_Choose->Shoot_Handle.TRIG_MODE=TRIGGER_VISION;
		    }
		}
		else
		{
			Shoot_State_Choose->Shoot_Handle.SHOOT_STATE=SHOOT_DISABLE;
			Shoot_State_Choose->Shoot_Handle.TRIG_MODE=TRIGGER_DISABLE;
		}
	}
	else
	{
		Shoot_State_Choose->Shoot_Handle.SHOOT_STATE=SHOOT_DISABLE;
		Shoot_State_Choose->Shoot_Handle.TRIG_MODE=TRIGGER_DISABLE;
	}
}
/**********以下为小yaw模式控制**********/
//
void Small_Yaw_RC_State_Choose(AGV_centery_system * Small_Yaw_State_Choose)
{
	if(toe_is_error(DBUS_TOE)==false)
	{
		switch(rc_ctrl.rc.s_l)
		{
			case 1:
			{
				if(rc_ctrl.rc.s_r==1)
				{
					if(navigation_rx.need_tunnel==1 && toe_is_error(NAVIGATION_TOE)==false)
					{
						//过洞
						Small_Yaw_State_Choose->small_yaw_stste=SMALL_YAW_FOLD;
					}
					else
					{
						Small_Yaw_State_Choose->small_yaw_stste=SMALL_YAW_AUTO;
					}
				}
				else
				{
					Small_Yaw_State_Choose->small_yaw_stste=SMALL_YAW_LOCK;
				}
				break;
			}
			case 3:
			{
				if(rc_ctrl.rc.s_r==2)
				{
					Small_Yaw_State_Choose->small_yaw_stste=SMALL_YAW_LOCK;
				}
				else
				{
					Small_Yaw_State_Choose->small_yaw_stste=SMALL_YAW_FOLD;
				}
				break;
			}
			case 2:
			{
				Small_Yaw_State_Choose->small_yaw_stste=SMALL_YAW_DISABLE;
				break;
			}
			default:
			{
				Small_Yaw_State_Choose->small_yaw_stste=SMALL_YAW_DISABLE;
				break;
			}
		}
    }
	else
	{
		Small_Yaw_State_Choose->small_yaw_stste=SMALL_YAW_DISABLE;
	}
}
void Small_Yaw_PC_State_Choose(AGV_centery_system *Small_Yaw_State_Choose_PC)
{
	if((rc_ctrl.rc.s_l==1 || rc_ctrl.rc.s_l==3) && toe_is_error(DBUS_TOE)==false)
	{
		if(navigation_rx.need_tunnel==1 && toe_is_error(NAVIGATION_TOE)==false)
		{
			//过洞
			Small_Yaw_State_Choose_PC->small_yaw_stste=SMALL_YAW_FOLD;
		}
		else
		{
			Small_Yaw_State_Choose_PC->small_yaw_stste=SMALL_YAW_AUTO;
		}
	}
	else
	{
		Small_Yaw_State_Choose_PC->small_yaw_stste=SMALL_YAW_DISABLE;
	}
}
