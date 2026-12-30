#include "chassis_ctrl.h"
#include "cmsis_os2.h"
#include "math.h"
#include "detect.h"
#include "power_control.h"
#include "slope_plan.h"
#include "system.h"
#include "ins_task.h"
#include "navigation.h"
#include "referee.h"
#include "bsp_dwt.h"
#include "arm_math.h"
#include "user_lib.h"
#include "system_data_updata.h"
#include "Big_Yaw.h"
#define STEER_LPF 0.05
//哨兵作为全自动兵种需要完美执行上位机的指令，导航给电控发的速度的车体速度，因此，需要对车体xy速度进行精确的映射，不能像之前那样随便乘以一个系数
//
#define CHASSIS_SLOPE
chassis_t Chassis;
pid_alg chassis_follow;
//底盘车体速度闭环
//
pid_alg chassis_ins;
pid_alg speed_v_a[4];
pid_alg steer_x_v[4];
pid_alg steer_v_a[4];
//轮速斜坡规划
slope_t speed_slope[4];

slope_t chassis_speed_slope_x;
slope_t chassis_speed_slope_y;
slope_t chassis_speed_slope_w;
bool chassis_if_enable_flag=0;
void Start_Chassis_Task(void const * argument)
{
	Wait_Ins_Task_Init();
	chassis_motor_init(&Chassis);
	Chassis_Power_Control_init(&Chassis_power_limit);
	for(;;)
	{
		get_chassis_message(&Chassis);
		Chassis_Cal(&Chassis);
		Chassis_Power_Limit(&Chassis_power_limit);
		Chassis_Sent_Motor_Message();
		osDelay(2);
	}
}
void chassis_motor_init(chassis_t *AGV_chassis)
{
	int i=0;
	my_pid_init(&chassis_ins,6,0,0,0,4);
	my_pid_init(&chassis_follow,5,0,0,0,1.5);
	//平移两轴速度补偿
	my_pid_init(&AGV_chassis->vehicle_handle.v_x_cmp.add_speed_loop,0.001f,0,0,0,0.001);
	my_pid_init(&AGV_chassis->vehicle_handle.v_y_cmp.add_speed_loop,0.001f,0,0,0,0.001);
	for(i=0;i<4;i++)
	{
		//3508
		my_pid_init(&speed_v_a[i],7,0,0,0,16000);
		//6020
		my_pid_init(&steer_x_v[i],0.20,0,0,0,900);
		my_pid_init(&steer_v_a[i],40,0,0,0,16000);
	}
	memset(AGV_chassis,0,sizeof(*AGV_chassis));
	AGV_chassis->chassis_if_enable=false;
	//底盘斜坡规划初始化
	for(int i=0;i<4;i++)
	{
		AGV_chassis->steer_data[i].direction=1;
		slope_init(&speed_slope[i],SPEED_MOTOR_INC_MAX,SPEED_MOTOR_DEC_MAX,0);
	}
	slope_init(&chassis_speed_slope_x,V_X_INCREASE_RATE_MAX,V_X_DECREASE_RATE_MAX,0);
	slope_init(&chassis_speed_slope_y,V_Y_INCREASE_RATE_MAX,V_Y_DECREASE_RATE_MAX,0);
	slope_init(&chassis_speed_slope_w,V_Z_INCREASE_RATE_MAX,V_Z_DECREASE_RATE_MAX,0);
	//
	AGV_chassis->steer_data[STEER_FR].steer_front_ecd=INIT_ECD_FR;
	AGV_chassis->steer_data[STEER_FL].steer_front_ecd=INIT_ECD_FL;
	AGV_chassis->steer_data[STEER_RR].steer_front_ecd=INIT_ECD_RR;
	AGV_chassis->steer_data[STEER_RL].steer_front_ecd=INIT_ECD_RL;
	AGV_chassis->last_cnt=DWT->CYCCNT;
}
void get_chassis_message(chassis_t *Chassis_handle)
{
	Chassis_set_speed(&AGV_system);
	//任务周期
	Chassis_handle->period=DWT_GetDeltaT(&Chassis_handle->last_cnt);
	if(Chassis_handle->period>0.02 || Chassis_handle->period< 0.00002)
	{
		Chassis_handle->period=0.001;
	}
	//当前yaw
	Chassis_handle->vehicle_handle.measure_yaw_in_rad=(INS.Yaw/180.f*PI);
	//差角
	//Chassis_handle->vehicle_handle.big_yaw_diff_angle=yaw_motor_4310.POS-BIG_YAW_FRONT_POS;
	Chassis_handle->vehicle_handle.big_yaw_diff_angle=0;
	if (Chassis_handle->vehicle_handle.big_yaw_diff_angle>PI)
	{
		Chassis_handle->vehicle_handle.big_yaw_diff_angle-=2*PI;
	}
	else if (Chassis_handle->vehicle_handle.big_yaw_diff_angle < -PI)
	{
		Chassis_handle->vehicle_handle.big_yaw_diff_angle+=2*PI;
	}
	//底盘平移xy速度
	if(toe_is_error(DBUS_TOE)==false)
	{
		if(toe_is_error(NAVIGATION_TOE)==false)
		{
			Chassis_handle->vehicle_handle.v_x_cmp.speed_mea=navigation_rx.big_Yaw_v_y_mea;
			Chassis_handle->vehicle_handle.v_x_cmp.speed_ref=AGV_system.AGV_Chassis.AGV_set_v_x;
			Chassis_handle->vehicle_handle.v_y_cmp.speed_mea=navigation_rx.big_Yaw_v_y_mea;
			Chassis_handle->vehicle_handle.v_y_cmp.speed_ref=AGV_system.AGV_Chassis.AGV_set_v_y;
			Chassis_handle->vehicle_handle.gimbal_v_x=AGV_system.AGV_Chassis.AGV_set_v_x+Chassis_Speed_Compensate(&Chassis_handle->vehicle_handle.v_x_cmp);
			Chassis_handle->vehicle_handle.gimbal_v_y=AGV_system.AGV_Chassis.AGV_set_v_y+Chassis_Speed_Compensate(&Chassis_handle->vehicle_handle.v_y_cmp);
			if(AGV_system.AGV_Chassis.AGV_set_v_x>0)
			{
				if(Chassis_handle->vehicle_handle.gimbal_v_x<0)
				{
					Chassis_handle->vehicle_handle.gimbal_v_x=0;
				}
			}
			else
			{
				if(Chassis_handle->vehicle_handle.gimbal_v_x>0)
				{
					Chassis_handle->vehicle_handle.gimbal_v_x=0;
				}
			}
			/////////////////////////////
			if(AGV_system.AGV_Chassis.AGV_set_v_y>0)
			{
				if(Chassis_handle->vehicle_handle.gimbal_v_y<0)
				{
					Chassis_handle->vehicle_handle.gimbal_v_y=0;
				}
			}
			else
			{
				if(Chassis_handle->vehicle_handle.gimbal_v_y>0)
				{
					Chassis_handle->vehicle_handle.gimbal_v_y=0;
				}
			}
		}
		else
		{
			Chassis_handle->vehicle_handle.gimbal_v_x=AGV_system.AGV_Chassis.AGV_set_v_x;
			Chassis_handle->vehicle_handle.gimbal_v_x=AGV_system.AGV_Chassis.AGV_set_v_y;
		}

		Chassis_handle->vehicle_handle.chassis_v_x=AGV_system.AGV_Chassis.AGV_set_v_x*arm_cos_f32(Chassis_handle->vehicle_handle.big_yaw_diff_angle)
		                           -AGV_system.AGV_Chassis.AGV_set_v_y*arm_sin_f32(Chassis_handle->vehicle_handle.big_yaw_diff_angle);
		Chassis_handle->vehicle_handle.chassis_v_y=AGV_system.AGV_Chassis.AGV_set_v_y*arm_cos_f32(Chassis_handle->vehicle_handle.big_yaw_diff_angle)
		                           +AGV_system.AGV_Chassis.AGV_set_v_x*arm_sin_f32(Chassis_handle->vehicle_handle.big_yaw_diff_angle);
		switch(AGV_system.AGV_Chassis.GYRO_MODE)
		{
			case  NO_GYRO:
			{
				Chassis_handle->vehicle_handle.chassis_z_w=0;
				Chassis_handle->vehicle_handle.chassis_tar_yaw=INS.Yaw/180.0f*PI;
				break;
			}
			case LOW_SPEED_GYRO :
			{
				Chassis_handle->vehicle_handle.chassis_z_w=1;
				Chassis_handle->vehicle_handle.chassis_tar_yaw=INS.Yaw/180.0f*PI;
				break;
			}
			case MID_SPEED_GYRO :
			{
				Chassis_handle->vehicle_handle.chassis_z_w=2.5;
				Chassis_handle->vehicle_handle.chassis_tar_yaw=INS.Yaw/180.0f*PI;
				break;
			}
			case CHANGE_SPEED_GYRO :
			{
				Chassis_handle->wheel_data[0].speed_change.time+=Chassis_handle->period;
				if(Chassis_handle->wheel_data[0].speed_change.time>2)
				{
					Chassis_handle->wheel_data[0].speed_change.time=0;
				}
				if(Chassis_handle->wheel_data[0].speed_change.time<=1)
				{
					Chassis_handle->wheel_data[0].speed_change.x=Chassis_handle->wheel_data[0].speed_change.time;
				}
				else if(Chassis_handle->wheel_data[0].speed_change.time>1.0f && Chassis_handle->wheel_data[0].speed_change.time<2.0f)
				{
					Chassis_handle->wheel_data[0].speed_change.x=2.0f-Chassis_handle->wheel_data[0].speed_change.time;
				}
				if(Chassis_handle->wheel_data[0].speed_change.x>1.0f)
				{
					Chassis_handle->wheel_data[0].speed_change.x=1.0f;
				}
				else if(Chassis_handle->wheel_data[0].speed_change.x<0.0f)
				{
					Chassis_handle->wheel_data[0].speed_change.x=0.0f;
				}
				// Chassis_handle->wheel_data[0].speed_change.B=(Chassis_handle->wheel_data[0].speed_change.x-0.1f)/0.9f>1 ? 1 : (Chassis_handle->wheel_data[0].speed_change.x-0.1f)/0.9f<0.0f ? 0 : (Chassis_handle->wheel_data[0].speed_change.x-0.1f)/0.9f;
				// Chassis_handle->vehicle_handle.chassis_z_w=6.5*(5*pow_uint(Chassis_handle->wheel_data[0].speed_change.B,2)-4*pow_uint(Chassis_handle->wheel_data[0].speed_change.B,3))*
				// (0.6+0.3*pow_uint(arm_sin_f32(2*PI*Chassis_handle->wheel_data[0].speed_change.B),3)*(1+0.5*arm_cos_f32(2*PI*Chassis_handle->wheel_data[0].speed_change.B)));
				// /^(5)-a(x) (1-a(x)) (2 a(x)-1)
				Chassis_handle->wheel_data[0].speed_change.A= pow_uint(Chassis_handle->wheel_data[0].speed_change.x,2)/(pow_uint(Chassis_handle->wheel_data[0].speed_change.x,2)
				                  +pow_uint((1-Chassis_handle->wheel_data[0].speed_change.x),2));
				Chassis_handle->wheel_data[0].speed_change.B= pow_uint(Chassis_handle->wheel_data[0].speed_change.x,22)*pow_uint((1-Chassis_handle->wheel_data[0].speed_change.x),4)/(pow_uint(0.25,4)*pow_uint(0.75,12));
				Chassis_handle->vehicle_handle.chassis_z_w=1.5+
				3*((10*pow_uint(Chassis_handle->wheel_data[0].speed_change.A ,2)
				     -15*pow_uint(Chassis_handle->wheel_data[0].speed_change.A ,3)
					 +5.5f*pow_uint(Chassis_handle->wheel_data[0].speed_change.A ,5))
				     +5*pow_uint(Chassis_handle->wheel_data[0].speed_change.A*(1-Chassis_handle->wheel_data[0].speed_change.A) ,4)
					 + 2.5*Chassis_handle->wheel_data[0].speed_change.B);
				if(Chassis_handle->vehicle_handle.chassis_z_w>4.5)
				{
					Chassis_handle->vehicle_handle.chassis_z_w=4.5;
				}
				else if(Chassis_handle->vehicle_handle.chassis_z_w <1.5)
				{
					Chassis_handle->vehicle_handle.chassis_z_w=1.5;
				}
				Chassis_handle->vehicle_handle.chassis_tar_yaw=INS.Yaw/180.0f*PI;
				break;
			}
			case FOLLOW_GYRO :
			{
				if(fabs(Chassis_handle->vehicle_handle.big_yaw_diff_angle)<(PI/4.0f))
				{
					Chassis_handle->vehicle_handle.chassis_z_w=my_pid_alg(&chassis_follow,Chassis_handle->vehicle_handle.big_yaw_diff_angle,0);
				}
				else
				{
					Chassis_handle->vehicle_handle.chassis_z_w=2;
				}
				break;
			}
			case NAV_CONTROLED_GRYO :
			{
				Chassis_handle->vehicle_handle.chassis_tar_yaw=(navigation_rx.yaw_tar/180.0f)*PI;
				MIN_PATH_IN_RAD(Chassis_handle->vehicle_handle.measure_yaw_in_rad,Chassis_handle->vehicle_handle.chassis_tar_yaw);
				Chassis_handle->vehicle_handle.chassis_z_w=-my_pid_alg(&chassis_ins,Chassis_handle->vehicle_handle.measure_yaw_in_rad,Chassis_handle->vehicle_handle.chassis_tar_yaw);
				break;
			}
			case RC_CONTROLRD_GRYO :
			 {
				Chassis_handle->vehicle_handle.chassis_tar_yaw-=rc_ctrl.rc.ch[2]/660.0f*0.006f;
				if(Chassis_handle->vehicle_handle.chassis_tar_yaw>PI)
				{
					Chassis_handle->vehicle_handle.chassis_tar_yaw-=2*PI;
				}
				else if(Chassis_handle->vehicle_handle.chassis_tar_yaw<-PI)
				{
					Chassis_handle->vehicle_handle.chassis_tar_yaw+=2*PI;
				}
				MIN_PATH_IN_RAD(Chassis_handle->vehicle_handle.measure_yaw_in_rad,Chassis_handle->vehicle_handle.chassis_tar_yaw);
				//Chassis_handle->vehicle_handle.chassis_z_w=rc_ctrl.rc.ch[2]/660.0f*2;
				Chassis_handle->vehicle_handle.chassis_z_w=-my_pid_alg(&chassis_ins,Chassis_handle->vehicle_handle.measure_yaw_in_rad,Chassis_handle->vehicle_handle.chassis_tar_yaw);
				break;
			}
			default:
			{
				Chassis_handle->vehicle_handle.chassis_tar_yaw=INS.Yaw/180.0f*PI;
				Chassis_handle->vehicle_handle.chassis_z_w=0;
				break;
			}
	    }
	}
	else
	{
		Chassis_handle->vehicle_handle.chassis_v_x=0;
		Chassis_handle->vehicle_handle.chassis_v_y=0;
		Chassis_handle->vehicle_handle.gimbal_v_x=0;
		Chassis_handle->vehicle_handle.gimbal_v_y=0;
	}
	//
	//三轴速度斜坡规划
	slope_cal(&chassis_speed_slope_x,Chassis_handle->vehicle_handle.chassis_v_x);
	slope_cal(&chassis_speed_slope_y,Chassis_handle->vehicle_handle.chassis_v_y);
	slope_cal(&chassis_speed_slope_w,Chassis_handle->vehicle_handle.chassis_z_w);
	//理想情况下车体自转轮子处的线速度可以直接映射轮子线速度
	//自转线速度等于角速度乘以车体对角线半径
	Chassis_handle->vehicle_handle.Z_liner_vel=chassis_speed_slope_w.real_time_tar *RADIUS_CHASSIS_DIAGONAL;
	/*只考虑xy轴速度，在理想情况下(无打滑)车体目标速度可以和轮子的线速度划等号
	w由于单位不一样，我直接每个轮子给一个切向线速度加到这上面，因此，车体平移速度也要转到线速度，目前考虑；理性情况，直接等于*/
	Chassis_handle->wheel_data[SPEED_FL].X_liner_vel=chassis_speed_slope_x.real_time_tar-Chassis_handle->vehicle_handle.Z_liner_vel*arm_cos_f32(PI/4.0f);
	Chassis_handle->wheel_data[SPEED_FL].Y_liner_vel=chassis_speed_slope_y.real_time_tar+Chassis_handle->vehicle_handle.Z_liner_vel*arm_cos_f32(PI/4.0f);
	//
	Chassis_handle->wheel_data[SPEED_FR].X_liner_vel=chassis_speed_slope_x.real_time_tar +Chassis_handle->vehicle_handle.Z_liner_vel*arm_cos_f32(PI/4.0f);
	Chassis_handle->wheel_data[SPEED_FR].Y_liner_vel=chassis_speed_slope_y.real_time_tar +Chassis_handle->vehicle_handle.Z_liner_vel*arm_cos_f32(PI/4.0f);
	//
	Chassis_handle->wheel_data[SPEED_RL].X_liner_vel=chassis_speed_slope_x.real_time_tar -Chassis_handle->vehicle_handle.Z_liner_vel*arm_cos_f32(PI/4.0f);
	Chassis_handle->wheel_data[SPEED_RL].Y_liner_vel=chassis_speed_slope_y.real_time_tar -Chassis_handle->vehicle_handle.Z_liner_vel*arm_cos_f32(PI/4.0f);
	//右后
	Chassis_handle->wheel_data[SPEED_RR].X_liner_vel=chassis_speed_slope_x.real_time_tar +Chassis_handle->vehicle_handle.Z_liner_vel*arm_cos_f32(PI/4.0f);
	Chassis_handle->wheel_data[SPEED_RR].Y_liner_vel=chassis_speed_slope_y.real_time_tar -Chassis_handle->vehicle_handle.Z_liner_vel*arm_cos_f32(PI/4.0f);
	Chassis_handle->steer_data[STEER_FL].direction=1;
	Chassis_handle->steer_data[STEER_FR].direction=1;
	Chassis_handle->steer_data[STEER_RL].direction=1;
	Chassis_handle->steer_data[STEER_RR].direction=1;

}
//65
void Get_Steer_Angle(chassis_t *Chassis_handle)
{
	for(int8_t k=0;k<4;k++)
	{
		Chassis_handle->steer_data[k].steer_directionn=-(steer_motor_6020[k].ecd-Chassis_handle->steer_data[k].steer_front_ecd)/8191*2*PI;
		if(Chassis_handle->steer_data[k].steer_directionn>PI)
		{
			Chassis_handle->steer_data[k].steer_directionn-=2*PI;
		}
		else if(Chassis_handle->steer_data[k].steer_directionn<-PI)
		{
			Chassis_handle->steer_data[k].steer_directionn+=2*PI;
		}
	}
	if(fabs(Chassis_handle->vehicle_handle.chassis_v_x)<0.1f && fabs(Chassis_handle->vehicle_handle.chassis_v_y)<0.1f&& fabs(Chassis_handle->vehicle_handle.chassis_z_w)<0.07f)
	{
		//检测实际速度为0时抱死
		// if (chassis_real_move_get()==no_moving)
		// {
			/* code */
			//抱死
			//顺时针为正
			//右前
			Chassis_handle->steer_data[STEER_FR].steer_diff_angle=-PI/4.0f;
			//左前
			Chassis_handle->steer_data[STEER_FL].steer_diff_angle=PI/4.0f;
			//右后
			Chassis_handle->steer_data[STEER_RR].steer_diff_angle=PI/4.0f;
			//左后
			Chassis_handle->steer_data[STEER_RL].steer_diff_angle=-PI/4.0f;
		// }
		// else  if(chassis_real_move_get()==moving)
		// {
		// 	//不为0时先保持当前角度不变
		// 	for(int i=0;i<4;i++)
		// 	{
		// 		Chassis_handle->steer_data[i].steer_diff_angle=Chassis_handle->steer_data[i].steer_directionn;
		// 	}
		// }
	}
	else
	{
		//
		//舵轮差角,右前
		Chassis_handle->steer_data[STEER_FR].steer_diff_angle=-atan2f(
			                                            (Chassis_handle->wheel_data[SPEED_FR].Y_liner_vel),
														(Chassis_handle->wheel_data[SPEED_FR].X_liner_vel)
		                                               );
		//左前
		Chassis_handle->steer_data[STEER_FL].steer_diff_angle=-atan2f(
		                                                (Chassis_handle->wheel_data[SPEED_FL].Y_liner_vel),
														(Chassis_handle->wheel_data[SPEED_FL].X_liner_vel)
													   );
		//右后
		Chassis_handle->steer_data[STEER_RR].steer_diff_angle=-atan2f(
			                                            Chassis_handle->wheel_data[SPEED_RR].Y_liner_vel,
			                                            Chassis_handle->wheel_data[SPEED_RR].X_liner_vel
													   );
		//左后f
		Chassis_handle->steer_data[STEER_RL].steer_diff_angle=-atan2f(
		                                                Chassis_handle->wheel_data[SPEED_RL].Y_liner_vel,
														Chassis_handle->wheel_data[SPEED_RL].X_liner_vel
													   );
	}
	Chassis_handle->steer_data[STEER_FR].steer_tar_ecd=Chassis_handle->steer_data[STEER_FR].steer_front_ecd+(Chassis_handle->steer_data[STEER_FR].steer_diff_angle/(2*PI)*8191);
	DJI_OVER_ZERO(Chassis_handle->steer_data[STEER_FR].steer_tar_ecd);
	Chassis_handle->steer_data[STEER_FL].steer_tar_ecd=Chassis_handle->steer_data[STEER_FL].steer_front_ecd+(Chassis_handle->steer_data[STEER_FL].steer_diff_angle/(2*PI)*8191);
	DJI_OVER_ZERO(Chassis_handle->steer_data[STEER_FL].steer_tar_ecd);
	Chassis_handle->steer_data[STEER_RR].steer_tar_ecd=Chassis_handle->steer_data[STEER_RR].steer_front_ecd+(Chassis_handle->steer_data[STEER_RR].steer_diff_angle/(2*PI)*8191);
	DJI_OVER_ZERO(Chassis_handle->steer_data[STEER_RR].steer_tar_ecd);
	Chassis_handle->steer_data[STEER_RL].steer_tar_ecd=Chassis_handle->steer_data[STEER_RL].steer_front_ecd+(Chassis_handle->steer_data[STEER_RL].steer_diff_angle/(2*PI)*8191);
	DJI_OVER_ZERO(Chassis_handle->steer_data[STEER_RL].steer_tar_ecd);

}
//获取底盘电机速度
void Get_Move_Speed(chassis_t *Chassis_speed)
{
	//获取实际四个电机的线速度
	if(fabs(Chassis_speed->vehicle_handle.chassis_v_x)<0.1f && fabs(Chassis_speed->vehicle_handle.chassis_v_y)<0.1f&& fabs(Chassis_speed->vehicle_handle.chassis_z_w)<0.07f)
	{
		for(int l=0;l<4;l++)
		{
			Chassis_speed->wheel_data[l].speed_liner_vel=0;
		}
    }
	else
	{
		arm_sqrt_f32(
			((Chassis_speed->wheel_data[SPEED_FR].X_liner_vel) * (Chassis_speed->wheel_data[SPEED_FR].X_liner_vel)
		+   ((Chassis_speed->wheel_data[SPEED_FR].Y_liner_vel) * (Chassis_speed->wheel_data[SPEED_FR].Y_liner_vel))),
			&Chassis_speed->wheel_data[SPEED_FR].speed_liner_vel
		);
		//
		arm_sqrt_f32(
			((Chassis_speed->wheel_data[SPEED_FL].X_liner_vel) * (Chassis_speed->wheel_data[SPEED_FL].X_liner_vel)
		+   ((Chassis_speed->wheel_data[SPEED_FL].Y_liner_vel) * (Chassis_speed->wheel_data[SPEED_FL].Y_liner_vel))),
			&Chassis_speed->wheel_data[SPEED_FL].speed_liner_vel
		);
		//
		arm_sqrt_f32(
			((Chassis_speed->wheel_data[SPEED_RR].X_liner_vel) * (Chassis_speed->wheel_data[SPEED_RR].X_liner_vel))
		+   ((Chassis_speed->wheel_data[SPEED_RR].Y_liner_vel) * (Chassis_speed->wheel_data[SPEED_RR].Y_liner_vel)),
			&Chassis_speed->wheel_data[SPEED_RR].speed_liner_vel
		);
		//
		arm_sqrt_f32(
			((Chassis_speed->wheel_data[SPEED_RL].X_liner_vel) * (Chassis_speed->wheel_data[SPEED_RL].X_liner_vel))
		+   ((Chassis_speed->wheel_data[SPEED_RL].Y_liner_vel) * (Chassis_speed->wheel_data[SPEED_RL].Y_liner_vel)),
			&Chassis_speed->wheel_data[SPEED_RL].speed_liner_vel
		);
	}
//	Chassis_speed->wheel_data[STEER_F  L].speed_liner_vel *=-1.0f;
//    Chassis_speed->wheel_data[STEER_RR].speed_liner_vel *=-1.0f;
}
void Chassis_Cal(chassis_t *Chassis_speed)
{
	Get_Steer_Angle(Chassis_speed);
	Get_Move_Speed(Chassis_speed);
	//优劣弧判断
	for(int i=0;i<4;i++)
	{
		float diff_angle=0;
		Chassis_speed->steer_data[i].steer_measure_ecd=steer_motor_6020[i].ecd;
		DJI_MIN_PATH(Chassis_speed->steer_data[i].steer_tar_ecd,Chassis_speed->steer_data[i].steer_measure_ecd);
		diff_angle=Chassis_speed->steer_data[i].steer_tar_ecd-Chassis_speed->steer_data[i].steer_measure_ecd;
		if(fabsf(diff_angle)>2048.0f)
		{
			//
			Chassis_speed->steer_data[i].direction=-1;
			Chassis_speed->steer_data[i].steer_tar_ecd=Chassis_speed->steer_data[i].steer_tar_ecd+4096.0f;
			if(Chassis_speed->steer_data[i].steer_tar_ecd>8191)
			{
				Chassis_speed->steer_data[i].steer_tar_ecd-=8191;
			}
			else if(Chassis_speed->steer_data[i].steer_tar_ecd<0)
			{
				Chassis_speed->steer_data[i].steer_tar_ecd+=8191;
			}
		}
		else
		{
			Chassis_speed->steer_data[i].direction=1;
		}
		Chassis_speed->steer_data[i].steer_measure_ecd=steer_motor_6020[i].ecd;
		DJI_MIN_PATH(Chassis_speed->steer_data[i].steer_tar_ecd,Chassis_speed->steer_data[i].steer_measure_ecd);
	}
	// for(int j=0;j<4;j++)
	// {
	// 	if(Chassis_speed->steer_data[j].steer_tar_ecd>800 && Chassis_speed->steer_data[j].steer_tar_ecd <7000
	//    &&  Chassis_speed->steer_data[j].steer_last_tar_ecd>800 && Chassis_speed->steer_data[j].steer_last_tar_ecd <7000)
	// 	{
	// 		//低通
	// 		Chassis_speed->steer_data[j].steer_tar_ecd=LowPass_SetSteer(Chassis_speed->steer_data[j].steer_last_tar_ecd,Chassis_speed->steer_data[j].steer_tar_ecd);
	// 	}
	// 	else
	// 	{
	// 		Chassis_speed->steer_data[j].steer_tar_ecd=Chassis_speed->steer_data[j].steer_tar_ecd;
	// 	}
	// }
	Chassis_speed->wheel_data[SPEED_RL].wheel_liner_vel=-1*Chassis_speed->wheel_data[SPEED_RL].speed_liner_vel * Chassis_speed->steer_data[STEER_RL].direction;
	Chassis_speed->wheel_data[SPEED_RR].wheel_liner_vel=1*Chassis_speed->wheel_data[SPEED_RR].speed_liner_vel * Chassis_speed->steer_data[STEER_RR].direction;
	Chassis_speed->wheel_data[SPEED_FL].wheel_liner_vel=-1*Chassis_speed->wheel_data[SPEED_FL].speed_liner_vel * Chassis_speed->steer_data[STEER_FL].direction;
	Chassis_speed->wheel_data[SPEED_FR].wheel_liner_vel=1*Chassis_speed->wheel_data[SPEED_FR].speed_liner_vel * Chassis_speed->steer_data[STEER_FR].direction;
	//当前ecd和目标ecd的差值
	for(int8_t k=0;k<4;k++)
	{
		Chassis_speed->steer_data[k].steer_diff_angle_real=Chassis_speed->steer_data[k].steer_tar_ecd-steer_motor_6020[k].ecd;
		if(Chassis_speed->steer_data[k].steer_diff_angle_real>4096)
		{
			Chassis_speed->steer_data[k].steer_diff_angle_real-=8191;
		}
		else if(Chassis_speed->steer_data[k].steer_diff_angle_real< -4096)
		{
			Chassis_speed->steer_data[k].steer_diff_angle_real+=8191;
		}
	}
	//非陀螺模式下用cos函数对线速度进行衰减，等到达目标位置后再动
	if(
	AGV_system.AGV_Chassis.GYRO_MODE==FOLLOW_GYRO  ||
	AGV_system.AGV_Chassis.GYRO_MODE==NAV_CONTROLED_GRYO ||
	AGV_system.AGV_Chassis.GYRO_MODE==RC_CONTROLRD_GRYO ||
	AGV_system.AGV_Chassis.GYRO_MODE==NO_GYRO
	)
	{
		for(int i=0;i<4;i++)
		{
			//防止出现优弧的情况
			if(fabs(Chassis_speed->steer_data[i].steer_diff_angle_real)>2048.0f)
			{
				Chassis_speed->wheel_data[i].K=0;
			}
			else
			{
				Chassis_speed->wheel_data[i].K=fabs(arm_cos_f32((float)(Chassis_speed->steer_data[i].steer_diff_angle_real/8191*2*PI)));
			}
			Chassis_speed->wheel_data[i].speed_liner_vel*=(Chassis_speed->wheel_data[i].K*Chassis_speed->wheel_data[i].K*Chassis_speed->wheel_data[i].K);//cos函数进行衰减
		}
	}
	else
	{
		for(int i=0;i<4;i++)
		{
			Chassis_speed->wheel_data[i].K=1;
		}
	}
	Chassis_speed->wheel_data[SPEED_FR].tar_speed=Chassis_speed->wheel_data[SPEED_FR].wheel_liner_vel  * 60.0f * REDUCE_RATE
            / (2.0f * PI * WHEEL_RADIUS);
	Chassis_speed->wheel_data[SPEED_FL].tar_speed=Chassis_speed->wheel_data[SPEED_FL].wheel_liner_vel  * 60.0f * REDUCE_RATE
            / (2.0f * PI * WHEEL_RADIUS);
	Chassis_speed->wheel_data[SPEED_RR].tar_speed=Chassis_speed->wheel_data[SPEED_RR].wheel_liner_vel  * 60.0f * REDUCE_RATE
            / (2.0f * PI * WHEEL_RADIUS);
	Chassis_speed->wheel_data[SPEED_RL].tar_speed=Chassis_speed->wheel_data[SPEED_RL].wheel_liner_vel  * 60.0f * REDUCE_RATE
            / (2.0f * PI * WHEEL_RADIUS);
	//pid计算
	Chassis_speed->wheel_data[SPEED_FR].speed_current=my_pid_alg(&speed_v_a[SPEED_FR],speed_motor_3508[SPEED_FR].speed_rpm,Chassis_speed->wheel_data[SPEED_FR].tar_speed);
	Chassis_speed->wheel_data[SPEED_FL].speed_current=my_pid_alg(&speed_v_a[SPEED_FL],speed_motor_3508[SPEED_FL].speed_rpm,Chassis_speed->wheel_data[SPEED_FL].tar_speed);
	Chassis_speed->wheel_data[SPEED_RL].speed_current=my_pid_alg(&speed_v_a[SPEED_RL],speed_motor_3508[SPEED_RL].speed_rpm,Chassis_speed->wheel_data[SPEED_RL].tar_speed);
	Chassis_speed->wheel_data[SPEED_RR].speed_current=my_pid_alg(&speed_v_a[SPEED_RR],speed_motor_3508[SPEED_RR].speed_rpm,Chassis_speed->wheel_data[SPEED_RR].tar_speed);
										my_pid_alg(&steer_x_v[STEER_FR],Chassis_speed->steer_data[STEER_FR].steer_measure_ecd,Chassis_speed->steer_data[STEER_FR].steer_tar_ecd);
										my_pid_alg(&steer_x_v[STEER_FL],Chassis_speed->steer_data[STEER_FL].steer_measure_ecd,Chassis_speed->steer_data[STEER_FL].steer_tar_ecd);
										my_pid_alg(&steer_x_v[STEER_RL],Chassis_speed->steer_data[STEER_RL].steer_measure_ecd,Chassis_speed->steer_data[STEER_RL].steer_tar_ecd);
										my_pid_alg(&steer_x_v[STEER_RR],Chassis_speed->steer_data[STEER_RR].steer_measure_ecd,Chassis_speed->steer_data[STEER_RR].steer_tar_ecd);
	//
	Chassis_speed->steer_data[STEER_FR].steer_current=my_pid_alg(&steer_v_a[STEER_FR],steer_motor_6020[STEER_FR].speed_rpm,steer_x_v[STEER_FR].tot_out);
	Chassis_speed->steer_data[STEER_FL].steer_current=my_pid_alg(&steer_v_a[STEER_FL],steer_motor_6020[STEER_FL].speed_rpm,steer_x_v[STEER_FL].tot_out);
	Chassis_speed->steer_data[STEER_RL].steer_current=my_pid_alg(&steer_v_a[STEER_RL],steer_motor_6020[STEER_RL].speed_rpm,steer_x_v[STEER_RL].tot_out);
	Chassis_speed->steer_data[STEER_RR].steer_current=my_pid_alg(&steer_v_a[STEER_RR],steer_motor_6020[STEER_RR].speed_rpm,steer_x_v[STEER_RR].tot_out);

	for(int i=0;i<4;i++)
	{
		Chassis_speed->steer_data[i].steer_last_tar_ecd=Chassis_speed->steer_data[i].steer_tar_ecd;
	}
}

void chassis_set_motor_current(chassis_t *Chassis_handle)
{
	#if QUENUE_SEND
	Push_Dji_Motor_current_to_queue(CAN1_NUMBER,0x200,Chassis_handle->wheel_data[0].speed_current,Chassis_handle->wheel_data[1].speed_current,Chassis_handle->wheel_data[2].speed_current,Chassis_handle->wheel_data[3].speed_current);
    #if USE_STEER_WHEEL
	Push_Dji_Motor_current_to_queue(CAN2_NUMBER,0x1FE,Chassis_handle->steer_data[0].steer_current,Chassis_handle->steer_data[1].steer_current,Chassis_handle->steer_data[2].steer_current,Chassis_handle->steer_data[3].steer_current);
	#endif
	#else
    jd_set_motor_current(&can1_tx_handle,0x200,Chassis_handle->wheel_data[0].speed_current,Chassis_handle->wheel_data[1].speed_current,Chassis_handle->wheel_data[2].speed_current,Chassis_handle->wheel_data[3].speed_current);
	jd_set_motor_current(&can2_tx_handle,0x1FE,Chassis_handle->steer_data[0].steer_current,Chassis_handle->steer_data[1].steer_current,Chassis_handle->steer_data[2].steer_current,Chassis_handle->steer_data[3].steer_current);
	#endif
}
void chassis_motor_disable(void)
{
	#if QUENUE_SEND
	Push_Dji_Motor_current_to_queue(CAN1_NUMBER,0x200,0,0,0,0);
	Push_Dji_Motor_current_to_queue(CAN2_NUMBER,0x1FE,0,0,0,0);
	#else
	jd_set_motor_current(&can1_tx_handle,0x200,0,0,0,0);
	jd_set_motor_current(&can2_tx_handle,0x1FE,0,0,0,0);
	#endif

}
float pow_uint(float x, uint32_t n)
{
    float result = 1.0f;

    while (n--)
    {
        result *= x;
    }

    return result;
}
float LowPass_SetSteer(float old,float In)
{
    return (1-STEER_LPF)*(old)+STEER_LPF*In;
}
chassis_move_state real_move_state=no_moving;

/*检测整个底盘速度，若有速度反馈则代表底盘正在移动,  */
chassis_move_state chassis_real_move_get()
{
    uint16_t real_speed=abs(speed_motor_3508[0].speed_rpm)+abs(speed_motor_3508[1].speed_rpm)+
           abs(speed_motor_3508[2].speed_rpm)+abs(speed_motor_3508[3].speed_rpm);

    real_speed/=4;

	if(real_speed<150)
	{
		real_move_state=no_moving;
	}
	else
	{
		real_move_state=moving;
	}
    return real_move_state;
}
//轮速补偿
float Chassis_Speed_Compensate(speed_compensate_t *speed_comp)
{
	speed_comp->speed_compensate+=my_pid_alg(&speed_comp->add_speed_loop,speed_comp->speed_mea,speed_comp->speed_ref);
	speed_comp->out_max=my_fabsf(speed_comp->out_max);
	if(speed_comp->speed_compensate>speed_comp->out_max)
	{
		speed_comp->speed_compensate=speed_comp->out_max;
	}
	else if(speed_comp->speed_compensate<-speed_comp->out_max)
	{
		speed_comp->speed_compensate=-speed_comp->out_max;
	}
	return speed_comp->speed_compensate;
}
/*若模式切换后底盘未赋速度则当运动完全停止后再转舵，特别是底盘陀螺转向舵向跟随时底盘的转动的惯性全作用在轮子上，这也稍微避免了翘头的问题*/
// int yyyy;
// int last_state=no_moving;
// void move_state_change(chassis_t *AGV_chassis)
// {

//   if(AGV_chassis->!=last_state&&mode->move_flag==1)
//   {

//   yyyy++;
//     mode->move_flag=0;
//   }
//   if((chassis_real_move_get()==no_moving||fabs(AGV_chassis->vehicle_handle.chassis_v_x)>0||fabs(AGV_chassis->vehicle_handle.chassis_v_y)>0)&&AGV_chassis->move_flag==0)
//   {
//     mode->move_flag=1;
//   }
//   last_state=mode->chassis_mode;
// }
//void power_control()
//{
//SPEED_FR
//
void chassis_vel_solve(chassis_t * Chassis_handle)
{
	//得到底盘4个轮子的线速度
	Chassis_handle->wheel_data[SPEED_FR].speed_liner_vel=chassis_speed_slope_x.real_time_tar/arm_cos_f32(PI/4.0f)+chassis_speed_slope_y.real_time_tar/arm_cos_f32(PI/4.0f)+Chassis_handle->vehicle_handle.Z_liner_vel;
	Chassis_handle->wheel_data[SPEED_FL].speed_liner_vel=chassis_speed_slope_y.real_time_tar/arm_cos_f32(PI/4.0f)-chassis_speed_slope_x.real_time_tar/arm_cos_f32(PI/4.0f)+Chassis_handle->vehicle_handle.Z_liner_vel;
	Chassis_handle->wheel_data[STEER_RR].speed_liner_vel=chassis_speed_slope_x.real_time_tar/arm_cos_f32(PI/4.0f)-chassis_speed_slope_y.real_time_tar/arm_cos_f32(PI/4.0f)+Chassis_handle->vehicle_handle.Z_liner_vel;
	Chassis_handle->wheel_data[STEER_RL].speed_liner_vel=-chassis_speed_slope_y.real_time_tar/arm_cos_f32(PI/4.0f)-chassis_speed_slope_x.real_time_tar/arm_cos_f32(PI/4.0f)+Chassis_handle->vehicle_handle.Z_liner_vel;
	//把线速度按照减速比和车体的比例转成实际电机的目标转速
	Chassis_handle->wheel_data[SPEED_FR].tar_speed=Chassis_handle->wheel_data[SPEED_FR].speed_liner_vel  * 60.0f * REDUCE_RATE
            / (2.0f * PI * WHEEL_RADIUS);
	Chassis_handle->wheel_data[SPEED_FL].tar_speed=Chassis_handle->wheel_data[SPEED_FL].speed_liner_vel  * 60.0f * REDUCE_RATE
            / (2.0f * PI * WHEEL_RADIUS);
	Chassis_handle->wheel_data[STEER_RR].tar_speed=Chassis_handle->wheel_data[STEER_RR].speed_liner_vel  * 60.0f * REDUCE_RATE
            / (2.0f * PI * WHEEL_RADIUS);
	Chassis_handle->wheel_data[STEER_RL].tar_speed=Chassis_handle->wheel_data[STEER_RL].speed_liner_vel  * 60.0f * REDUCE_RATE
            / (2.0f * PI * WHEEL_RADIUS);
	//底盘pid
	Chassis_handle->wheel_data[SPEED_FR].speed_current=my_pid_alg(&speed_v_a[SPEED_FR],speed_motor_3508[SPEED_FR].speed_rpm,Chassis_handle->wheel_data[SPEED_FR].tar_speed);
	Chassis_handle->wheel_data[SPEED_FL].speed_current=my_pid_alg(&speed_v_a[SPEED_FL],speed_motor_3508[SPEED_FL].speed_rpm,Chassis_handle->wheel_data[SPEED_FL].tar_speed);
	Chassis_handle->wheel_data[STEER_RR].speed_current=my_pid_alg(&speed_v_a[STEER_RR],speed_motor_3508[STEER_RR].speed_rpm,Chassis_handle->wheel_data[STEER_RR].tar_speed);
	Chassis_handle->wheel_data[STEER_RL].speed_current=my_pid_alg(&speed_v_a[STEER_RL],speed_motor_3508[STEER_RL].speed_rpm,Chassis_handle->wheel_data[STEER_RL].tar_speed);
}
void Chassis_Sent_Motor_Message(void)
{
	#if CHASSIS_ENABLE
	if(toe_is_error(DBUS_TOE)==false)
	{
		chassis_set_motor_current(&Chassis);
	}
	else
	{
		chassis_motor_disable();
	}
	#else
	chassis_motor_disable();
	#endif
}
