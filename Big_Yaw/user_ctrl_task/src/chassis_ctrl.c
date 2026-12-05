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
#define STEER_LPF 0.05
//哨兵作为全自动兵种需要完美执行上位机的指令，导航给电控发的速度的车体速度，因此，需要对车体xy速度进行精确的映射，不能像之前那样随便乘以一个系数
#define CHASSIS_ENABLE  1

#undef CHASSIS_ENABLE
//
#define SPEED_MOTOR_INC_MAX 10
#define SPEED_MOTOR_DEC_MAX 10

#define V_X_INCREASE_RATE_MAX 0.001
#define V_X_DECREASE_RATE_MAX 0.005

#define V_Y_INCREASE_RATE_MAX 0.001
#define V_Y_DECREASE_RATE_MAX 0.005

#define V_Z_INCREASE_RATE_MAX 0.001
#define V_Z_DECREASE_RATE_MAX 0.005

#define CHASSIS_SLOPE
chassis_t Chassis;

pid_alg chassis_follow;
pid_alg chassis_ins;
pid_alg speed_v_a[4];
pid_alg steer_x_v[4];
pid_alg steer_v_a[4];

int8_t k[4];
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
		#if USE_STEER_WHEEL
		Chassis_Cal(&Chassis);
		#else
		chassis_vel_solve(&Chassis);
		#endif
		Chassis_Power_Limit(&Chassis_power_limit);
		//my_pid_alg(&);
		if(toe_is_error(DBUS_TOE)==false)
		{
			#if CHASSIS_ENABLE
			chassis_set_motor_current(&Chassis);
			#else
			chassis_motor_disable();
			#endif
		}
		else
		{
			chassis_motor_disable();
		}
		osDelay(1);
	}
	 /* USER CODE END Start_Chassis_Task */
}
void chassis_motor_init(chassis_t *AGV_chassis)
{
	int i=0;
	my_pid_init(&chassis_follow,5,0,0,0,1.5);
	for(i=0;i<4;i++)
	{
		//3508
		my_pid_init(&speed_v_a[i],10,0,0,0,16000);
		//6020
		my_pid_init(&steer_x_v[i],0.5,0,0,0,4000);
		my_pid_init(&steer_v_a[i],50,0,0,0,16000);
	}
	memset(AGV_chassis,0,sizeof(*AGV_chassis));
	AGV_chassis->CHASSIS_STATE=false;
	//底盘斜坡规划初始化
	for(int i=0;i<4;i++)
	{
		slope_init(&speed_slope[i],SPEED_MOTOR_INC_MAX,SPEED_MOTOR_DEC_MAX,0);
	}
	slope_init(&chassis_speed_slope_x,V_X_INCREASE_RATE_MAX,V_X_DECREASE_RATE_MAX,0);
	slope_init(&chassis_speed_slope_y,V_Y_INCREASE_RATE_MAX,V_Y_DECREASE_RATE_MAX,0);
	slope_init(&chassis_speed_slope_w,V_Z_INCREASE_RATE_MAX,V_Z_DECREASE_RATE_MAX,0);
	//
	AGV_chassis->steer_front_ecd[STEER_FR]=INIT_ECD_FR;
	AGV_chassis->steer_front_ecd[STEER_FL]=INIT_ECD_FL;
	AGV_chassis->steer_front_ecd[STEER_RR]=INIT_ECD_RR;
	AGV_chassis->steer_front_ecd[STEER_RL]=INIT_ECD_RL;
	AGV_chassis->last_cnt=DWT->CYCCNT;
}
void get_chassis_message(chassis_t *Chassis_handle)
{
	//任务周期
	Chassis_handle->period=DWT_GetDeltaT(&Chassis_handle->last_cnt);
	if(Chassis_handle->period>0.02 || Chassis_handle->period< 0.00002)
	{
		Chassis_handle->period=0.001;
	}
	//当前yaw
	Chassis_handle->measure_yaw_in_rad=(INS.Yaw/180.f*PI);
	//差角
	Chassis_handle->big_yaw_diff_angle=yaw_motor_4310.POS-CHASSIS_FRONT_ANGLE;
	if (Chassis_handle->big_yaw_diff_angle>PI)
	{
		Chassis_handle->big_yaw_diff_angle-=2*PI;
	}
	else if (Chassis_handle->big_yaw_diff_angle < -PI)
	{
		Chassis_handle->big_yaw_diff_angle+=2*PI;
	}
	//底盘平移xy速度
	if(toe_is_error(DBUS_TOE)==false)
	{
		Chassis_handle->chassis_v_x=AGV_system.AGV_Chassis.AGV_set_v_x*arm_cos_f32(Chassis_handle->big_yaw_diff_angle)
		                           -AGV_system.AGV_Chassis.AGV_set_v_y*arm_sin_f32(Chassis_handle->big_yaw_diff_angle);
		Chassis_handle->chassis_v_y=AGV_system.AGV_Chassis.AGV_set_v_y*arm_cos_f32(Chassis_handle->big_yaw_diff_angle)
		                           +AGV_system.AGV_Chassis.AGV_set_v_x*arm_sin_f32(Chassis_handle->big_yaw_diff_angle);
		switch (AGV_system.AGV_Chassis.GYRO_MODE)
		{
			case  NO_GYRO:
			{
				Chassis_handle->chassis_z_w=0;
				Chassis_handle->chassis_tar_yaw=INS.Yaw/180.0f*PI;
				break;
			}
			case LOW_SPEED_GYRO :
			{
				Chassis_handle->chassis_z_w=1;
				Chassis_handle->chassis_tar_yaw=INS.Yaw/180.0f*PI;
				break;
			}
			case MID_SPEED_GYRO :
			{
				Chassis_handle->chassis_z_w=2.5;
				Chassis_handle->chassis_tar_yaw=INS.Yaw/180.0f*PI;
				break;
			}
			case CHANGE_SPEED_GYRO :
			{
				Chassis_handle->time+=Chassis_handle->period;
				if(Chassis_handle->time>2)
				{
					Chassis_handle->time=0;
				}
				if(Chassis_handle->time<=1)
				{
					Chassis_handle->x=Chassis_handle->time;
				}
				else if(Chassis_handle->time>1.0f && Chassis_handle->time<2.0f)
				{
					Chassis_handle->x=2.0f-Chassis_handle->time;
				}
				if(Chassis_handle->x>1.0f)
				{
					Chassis_handle->x=1.0f;
				}
				else if(Chassis_handle->x<0.0f)
				{
					Chassis_handle->x=0.0f;
				}
				// Chassis_handle->B=(Chassis_handle->x-0.1f)/0.9f>1 ? 1 : (Chassis_handle->x-0.1f)/0.9f<0.0f ? 0 : (Chassis_handle->x-0.1f)/0.9f;
				// Chassis_handle->chassis_z_w=6.5*(5*pow_uint(Chassis_handle->B,2)-4*pow_uint(Chassis_handle->B,3))*
				// (0.6+0.3*pow_uint(arm_sin_f32(2*PI*Chassis_handle->B),3)*(1+0.5*arm_cos_f32(2*PI*Chassis_handle->B)));
				// /^(5)-a(x) (1-a(x)) (2 a(x)-1)
				Chassis_handle->A= pow_uint(Chassis_handle->x,2)/(pow_uint(Chassis_handle->x,2)
				                  +pow_uint((1-Chassis_handle->x),2));
				Chassis_handle->B= pow_uint(Chassis_handle->x,22)*pow_uint((1-Chassis_handle->x),4)/(pow_uint(0.25,4)*pow_uint(0.75,12));
				Chassis_handle->chassis_z_w=1.5+
				3.5*((10*pow_uint(Chassis_handle->A ,2)
				     -15*pow_uint(Chassis_handle->A ,3)
					 +5.5f*pow_uint(Chassis_handle->A ,5))
				     +5*pow_uint(Chassis_handle->A*(1-Chassis_handle->A) ,4)
					 + 2.5*Chassis_handle->B);
				if(Chassis_handle->chassis_z_w>4.3)
				{
					Chassis_handle->chassis_z_w=4.3;
				}
				else if(Chassis_handle->chassis_z_w <1.5)
				{
					Chassis_handle->chassis_z_w=1.5;
				}
				Chassis_handle->chassis_tar_yaw=INS.Yaw/180.0f*PI;
				break;
			}
			case FOLLOW_GYRO :
			{
				if(fabs(Chassis_handle->big_yaw_diff_angle)<(PI/4.0f))
				{
					Chassis_handle->chassis_z_w=my_pid_alg(&chassis_follow,Chassis_handle->big_yaw_diff_angle,0);
				}
				else
				{
					Chassis_handle->chassis_z_w=2;
				}
				break;
			}
			case NAV_CONTROLED_GRYO :
			{
				Chassis_handle->chassis_tar_yaw=(navigation_rx.yaw_tar/180.0f)*PI;
				MIN_PATH_IN_RAD(Chassis_handle->measure_yaw_in_rad,Chassis_handle->chassis_tar_yaw);
				Chassis_handle->chassis_z_w=my_pid_alg(&chassis_ins,Chassis_handle->measure_yaw_in_rad,Chassis_handle->chassis_tar_yaw);
				break;
			}
			case RC_CONTROLRD_GRYO :
			{
				Chassis_handle->chassis_tar_yaw+=rc_ctrl.rc.ch[0]/660.0f *0.001f;
				if(Chassis_handle->chassis_tar_yaw>PI)
				{
					Chassis_handle->chassis_tar_yaw-=2*PI;
				}
				else if(Chassis_handle->chassis_tar_yaw<-PI)
				{
					Chassis_handle->chassis_tar_yaw+=2*PI;
				}
				MIN_PATH_IN_RAD(Chassis_handle->measure_yaw_in_rad,Chassis_handle->chassis_tar_yaw);
				Chassis_handle->chassis_z_w=my_pid_alg(&chassis_ins,Chassis_handle->measure_yaw_in_rad,Chassis_handle->chassis_tar_yaw);
				break;
			}
			default:
			{
				Chassis_handle->chassis_tar_yaw=INS.Yaw/180.0f*PI;
				Chassis_handle->chassis_z_w=0;
				break;
			}
	    }
	}
	else
	{
		Chassis_handle->chassis_v_x=0;
		Chassis_handle->chassis_v_y=0;
	}
	if(Big_Yaw_Rx_Message.FOLD_GIMBAL_STATE==UNFOLDING && toe_is_error(BOARD_TO_BOARD_TOE)==false)
	{
		Chassis_handle->chassis_v_x=0;
		Chassis_handle->chassis_v_y=0;
		Chassis_handle->chassis_z_w=0;
	}
	//
	if(AGV_system.AGV_mode_switch==PC_AGV)
	{
		if(game_state.game_progress!=4)
		{
			Chassis_handle->chassis_z_w=0;
			Chassis_handle->chassis_v_x=0;
			Chassis_handle->chassis_v_y=0;
		}
	}
	//三轴速度斜坡规划
	slope_cal(&chassis_speed_slope_x,Chassis_handle->chassis_v_x);
	slope_cal(&chassis_speed_slope_y,Chassis_handle->chassis_v_y);
	slope_cal(&chassis_speed_slope_w,Chassis_handle->chassis_z_w);
	//理想情况下车体自转轮子处的线速度可以直接映射轮子线速度
	//自转线速度等于角速度乘以车体对角线半径
	Chassis_handle->Z_liner_vel=chassis_speed_slope_w.real_time_tar *RADIUS_CHASSIS;
	#if USE_STEER_WHEEL
	/*只考虑xy轴速度，在理想情况下(无打滑)车体目标速度可以和轮子的线速度划等号
	w由于单位不一样，我直接每个轮子给一个切向线速度加到这上面，因此，车体平移速度也要转到线速度，目前考虑；理性情况，直接等于*/
	Chassis_handle->X_liner_vel[STEER_FL]=chassis_speed_slope_x.real_time_tar-Chassis_handle->Z_liner_vel*arm_cos_f32(PI/4.0f);
	Chassis_handle->Y_liner_vel[STEER_FL]=chassis_speed_slope_y.real_time_tar-Chassis_handle->Z_liner_vel*arm_cos_f32(PI/4.0f);
	//
	Chassis_handle->X_liner_vel[STEER_FR]=chassis_speed_slope_x.real_time_tar +Chassis_handle->Z_liner_vel*arm_cos_f32(PI/4.0f);
	Chassis_handle->Y_liner_vel[STEER_FR]=chassis_speed_slope_y.real_time_tar -Chassis_handle->Z_liner_vel*arm_cos_f32(PI/4.0f);
	//
	Chassis_handle->X_liner_vel[STEER_RL]=chassis_speed_slope_x.real_time_tar -Chassis_handle->Z_liner_vel*arm_cos_f32(PI/4.0f);
	Chassis_handle->Y_liner_vel[STEER_RL]=chassis_speed_slope_y.real_time_tar +Chassis_handle->Z_liner_vel*arm_cos_f32(PI/4.0f);
	//右后
	Chassis_handle->X_liner_vel[STEER_RR]=chassis_speed_slope_x.real_time_tar +Chassis_handle->Z_liner_vel*arm_cos_f32(PI/4.0f);
	Chassis_handle->Y_liner_vel[STEER_RR]=chassis_speed_slope_y.real_time_tar +Chassis_handle->Z_liner_vel*arm_cos_f32(PI/4.0f);
	//
	Chassis_handle->direction[STEER_FR]=1.0f;
	Chassis_handle->direction[STEER_FL]=1.0f;
	Chassis_handle->direction[STEER_RR]=1.0f;
	Chassis_handle->direction[STEER_RL]=1.0f;
	#endif
}
//65
void Get_Steer_Angle(chassis_t *Chassis_handle)
{

	for(int8_t k=0;k<4;k++)
	{
		Chassis_handle->steer_directionn[k]=(steer_motor_6020[k].ecd-Chassis_handle->steer_front_ecd[k])/8191*2*PI;
		if(Chassis_handle->steer_directionn[k]>PI)
		{
			Chassis_handle->steer_directionn[k]-=2*PI;
		}
		else if(Chassis_handle->steer_directionn[k]<-PI)
		{
			Chassis_handle->steer_directionn[k]+=2*PI;
		}
	}
	if(fabs(Chassis_handle->chassis_v_x)<0.1f && fabs(Chassis_handle->chassis_v_y)<0.1f&& fabs(Chassis_handle->chassis_z_w)<0.07f)
	{
		//检测实际速度为0时抱死
		if (chassis_real_move_get()==no_moving)
		{
			/* code */
			//抱死
			//顺时针为正
			//右前
			Chassis_handle->steer_diff_angle[STEER_FR]=-PI/4.0f;
			//左前
			Chassis_handle->steer_diff_angle[STEER_FL]=PI/4.0f;
			//右后
			Chassis_handle->steer_diff_angle[STEER_RR]=PI/4.0f;
			//左后
			Chassis_handle->steer_diff_angle[STEER_RL]=-PI/4.0f;
		}
		else  if(chassis_real_move_get()==moving)
		{
			//不为0时先保持当前角度不变
			for(int i=0;i<4;i++)
			{
				Chassis_handle->steer_diff_angle[i]=-Chassis_handle->steer_directionn[i];
			}
		}

	}
	else
	{
		//
		//舵轮差角,右前
		Chassis_handle->steer_diff_angle[STEER_FR]=atan2f(
			                                            (Chassis_handle->Y_liner_vel[STEER_FR]),
														(Chassis_handle->X_liner_vel[STEER_FR])
		                                               );
		//左前
		Chassis_handle->steer_diff_angle[STEER_FL]=atan2f(
		                                                (Chassis_handle->Y_liner_vel[STEER_FL]),
														(Chassis_handle->X_liner_vel[STEER_FL])
													   );
		//右后
		Chassis_handle->steer_diff_angle[STEER_RR]=atan2f(
			                                            Chassis_handle->Y_liner_vel[STEER_RR],
			                                            Chassis_handle->X_liner_vel[STEER_RR]
													   );
		//左后f
		Chassis_handle->steer_diff_angle[STEER_RL]=atan2f(
		                                                Chassis_handle->Y_liner_vel[STEER_RL],
														Chassis_handle->X_liner_vel[STEER_RL]
													   );
	}
	Chassis_handle->steer_tar_ecd[STEER_FR]=Chassis_handle->steer_front_ecd[STEER_FR]+(Chassis_handle->steer_diff_angle[STEER_FR]/(2*PI)*8191);
	DJI_OVER_ZERO(Chassis_handle->steer_tar_ecd[STEER_FR]);
	Chassis_handle->steer_tar_ecd[STEER_FL]=Chassis_handle->steer_front_ecd[STEER_FL]+(Chassis_handle->steer_diff_angle[STEER_FL]/(2*PI)*8191);
	DJI_OVER_ZERO(Chassis_handle->steer_tar_ecd[STEER_FL]);
	Chassis_handle->steer_tar_ecd[STEER_RR]=Chassis_handle->steer_front_ecd[STEER_RR]+(Chassis_handle->steer_diff_angle[STEER_RR]/(2*PI)*8191);
	DJI_OVER_ZERO(Chassis_handle->steer_tar_ecd[STEER_RR]);
	Chassis_handle->steer_tar_ecd[STEER_RL]=Chassis_handle->steer_front_ecd[STEER_RL]+(Chassis_handle->steer_diff_angle[STEER_RL]/(2*PI)*8191);
	DJI_OVER_ZERO(Chassis_handle->steer_tar_ecd[STEER_RL]);

}
//获取底盘电机速度
void Get_Move_Speed(chassis_t *Chassis_speed)
{
	//获取实际四个电机的线速度
	if(fabs(Chassis_speed->chassis_v_x)<0.1f && fabs(Chassis_speed->chassis_v_y)<0.1f&& fabs(Chassis_speed->chassis_z_w)<0.07f)
	{
		for(int l=0;l<4;l++)
		{
			Chassis_speed->speed_liner_vel[l]=0;
		}
    }
	else
	{
		arm_sqrt_f32(
			((Chassis_speed->X_liner_vel[STEER_FR]) * (Chassis_speed->X_liner_vel[STEER_FR])
		+   ((Chassis_speed->Y_liner_vel[STEER_FR]) * (Chassis_speed->Y_liner_vel[STEER_FR]))),
			&Chassis_speed->speed_liner_vel[STEER_FR]
		);
		//
		arm_sqrt_f32(
			((Chassis_speed->X_liner_vel[STEER_FL]) * (Chassis_speed->X_liner_vel[STEER_FL])
		+   ((Chassis_speed->Y_liner_vel[STEER_FL]) * (Chassis_speed->Y_liner_vel[STEER_FL]))),
			&Chassis_speed->speed_liner_vel[STEER_FL]
		);
		//
		arm_sqrt_f32(
			((Chassis_speed->X_liner_vel[STEER_RR]) * (Chassis_speed->X_liner_vel[STEER_RR]))
		+   ((Chassis_speed->Y_liner_vel[STEER_RR]) * (Chassis_speed->Y_liner_vel[STEER_RR])),
			&Chassis_speed->speed_liner_vel[STEER_RR]
		);
		//
		arm_sqrt_f32(
			((Chassis_speed->X_liner_vel[STEER_RL]) * (Chassis_speed->X_liner_vel[STEER_RL]))
		+   ((Chassis_speed->Y_liner_vel[STEER_RL]) * (Chassis_speed->Y_liner_vel[STEER_RL])),
			&Chassis_speed->speed_liner_vel[STEER_RL]
		);
	}
//	Chassis_speed->speed_liner_vel[STEER_FL] *=-1.0f;
//    Chassis_speed->speed_liner_vel[STEER_RR] *=-1.0f;
}
void Chassis_Cal(chassis_t *Chassis_speed)
{
	Get_Steer_Angle(Chassis_speed);
	Get_Move_Speed(Chassis_speed);
	//优劣弧判断
	for(int i=0;i<4;i++)
	{
		Chassis_speed->steer_measure_ecd[i]=steer_motor_6020[i].ecd;
		DJI_MIN_PATH(Chassis_speed->steer_tar_ecd[i],Chassis_speed->steer_measure_ecd[i]);
		if(fabsf(Chassis_speed->steer_tar_ecd[i]-Chassis_speed->steer_measure_ecd[i])>2048)
		{
			//
			Chassis_speed->direction[i]=-1;
			Chassis_speed->steer_tar_ecd[i]=Chassis_speed->steer_tar_ecd[i]-4096;
			if(Chassis_speed->steer_tar_ecd[i]>8191)
			{
				Chassis_speed->steer_tar_ecd[i]-=8191;
			}
			else if(Chassis_speed->steer_tar_ecd[i]<0)
			{
				Chassis_speed->steer_tar_ecd[i]+=8191;
			}
		}
		else
		{
			Chassis_speed->direction[i]=1;
		}
		Chassis_speed->steer_measure_ecd[i]=steer_motor_6020[i].ecd;
		DJI_MIN_PATH(Chassis_speed->steer_tar_ecd[i],Chassis_speed->steer_measure_ecd[i]);
	}
	// for(int j=0;j<4;j++)
	// {
	// 	if(Chassis_speed->steer_tar_ecd[j]>800 && Chassis_speed->steer_tar_ecd[j] <7000
	//    &&  Chassis_speed->steer_last_tar_ecd[j]>800 && Chassis_speed->steer_last_tar_ecd[j] <7000)
	// 	{
	// 		//低通
	// 		Chassis_speed->steer_tar_ecd[j]=LowPass_SetSteer(Chassis_speed->steer_last_tar_ecd[j],Chassis_speed->steer_tar_ecd[j]);
	// 	}
	// 	else
	// 	{
	// 		Chassis_speed->steer_tar_ecd[j]=Chassis_speed->steer_tar_ecd[j];
	// 	}
	// }
	Chassis_speed->speed_liner_vel[SPEED_RL]=1.0f*Chassis_speed->speed_liner_vel[STEER_RL] * Chassis_speed->direction[STEER_RL];
	Chassis_speed->speed_liner_vel[SPEED_RR]=-1.0f*Chassis_speed->speed_liner_vel[SPEED_RR] * Chassis_speed->direction[SPEED_RR];
	Chassis_speed->speed_liner_vel[SPEED_FL]=1.0f*Chassis_speed->speed_liner_vel[SPEED_FL] * Chassis_speed->direction[SPEED_FL];
	Chassis_speed->speed_liner_vel[SPEED_FR]=-1.0f*Chassis_speed->speed_liner_vel[SPEED_FR] * Chassis_speed->direction[SPEED_FR];
	//当前ecd和目标ecd的差值
	for(int8_t k=0;k<4;k++)
	{
		Chassis_speed->steer_diff_angle_real[k]=Chassis_speed->steer_tar_ecd[k]-steer_motor_6020[k].ecd;
		if(Chassis_speed->steer_diff_angle_real[k]>4096)
		{
			Chassis_speed->steer_diff_angle_real[k]-=8191;
		}
		else if(Chassis_speed->steer_diff_angle_real[k]< -4096)
		{
			Chassis_speed->steer_diff_angle_real[k]+=8191;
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
			if(fabs(Chassis_speed->steer_diff_angle_real[i])>2048.0f)
			{
				Chassis_speed->K=0;
			}
			else
			{
				Chassis_speed->K=fabs(arm_cos_f32((float)(Chassis_speed->steer_diff_angle_real[i]/8191*2*PI)));
			}
			Chassis_speed->speed_liner_vel[i]*=(Chassis_speed->K*Chassis_speed->K*Chassis_speed->K);//cos函数进行衰减
		}
	}
	else
	{
		Chassis_speed->K=1;
	}
	Chassis_speed->tar_speed[SPEED_FR]=Chassis_speed->speed_liner_vel[SPEED_FR]  * 60.0f * REDUTION_RATIO
            / (2.0f * PI * WHEEL_RADIUS);
	Chassis_speed->tar_speed[SPEED_FL]=Chassis_speed->speed_liner_vel[SPEED_FL]  * 60.0f * REDUTION_RATIO
            / (2.0f * PI * WHEEL_RADIUS);
	Chassis_speed->tar_speed[STEER_RR]=Chassis_speed->speed_liner_vel[STEER_RR]  * 60.0f * REDUTION_RATIO
            / (2.0f * PI * WHEEL_RADIUS);
	Chassis_speed->tar_speed[STEER_RL]=Chassis_speed->speed_liner_vel[STEER_RL]  * 60.0f * REDUTION_RATIO
            / (2.0f * PI * WHEEL_RADIUS);
	//pid计算
	Chassis_speed->speed_current[SPEED_FR]=my_pid_alg(&speed_v_a[SPEED_FR],speed_motor_3508[SPEED_FR].speed_rpm,Chassis_speed->tar_speed[SPEED_FR]);
	Chassis_speed->speed_current[SPEED_FL]=my_pid_alg(&speed_v_a[SPEED_FL],speed_motor_3508[SPEED_FL].speed_rpm,Chassis_speed->tar_speed[SPEED_FL]);
	Chassis_speed->speed_current[SPEED_RL]=my_pid_alg(&speed_v_a[SPEED_RL],speed_motor_3508[SPEED_RL].speed_rpm,Chassis_speed->tar_speed[SPEED_RL]);
	Chassis_speed->speed_current[SPEED_RR]=my_pid_alg(&speed_v_a[SPEED_RR],speed_motor_3508[SPEED_RR].speed_rpm,Chassis_speed->tar_speed[SPEED_RR]);
										my_pid_alg(&steer_x_v[STEER_FR],Chassis_speed->steer_measure_ecd[STEER_FR],Chassis_speed->steer_tar_ecd[STEER_FR]);
										my_pid_alg(&steer_x_v[STEER_FL],Chassis_speed->steer_measure_ecd[STEER_FL],Chassis_speed->steer_tar_ecd[STEER_FL]);
										my_pid_alg(&steer_x_v[STEER_RL],Chassis_speed->steer_measure_ecd[STEER_RL],Chassis_speed->steer_tar_ecd[STEER_RL]);
										my_pid_alg(&steer_x_v[STEER_RR],Chassis_speed->steer_measure_ecd[STEER_RR],Chassis_speed->steer_tar_ecd[STEER_RR]);
	//
	Chassis_speed->steer_current[STEER_FR]=my_pid_alg(&steer_v_a[STEER_FR],steer_motor_6020[STEER_FR].speed_rpm,steer_x_v[STEER_FR].tot_out);
	Chassis_speed->steer_current[STEER_FL]=my_pid_alg(&steer_v_a[STEER_FL],steer_motor_6020[STEER_FL].speed_rpm,steer_x_v[STEER_FL].tot_out);
	Chassis_speed->steer_current[STEER_RL]=my_pid_alg(&steer_v_a[STEER_RL],steer_motor_6020[STEER_RL].speed_rpm,steer_x_v[STEER_RL].tot_out);
	Chassis_speed->steer_current[STEER_RR]=my_pid_alg(&steer_v_a[STEER_RR],steer_motor_6020[STEER_RR].speed_rpm,steer_x_v[STEER_RR].tot_out);

	for(int i=0;i<4;i++)
	{
		Chassis_speed->steer_last_tar_ecd[i]=Chassis_speed->steer_tar_ecd[i];
	{
}

void chassis_set_motor_current(chassis_t *Chassis_handle)
{
	#if QUENUE_SEND
	Push_Dji_Motor_current_to_queue(CAN1_NUMBER,0x200,Chassis_handle->speed_current[0],Chassis_handle->speed_current[1],Chassis_handle->speed_current[2],Chassis_handle->speed_current[3]);
    #if USE_STEER_WHEEL
	Push_Dji_Motor_current_to_queue(CAN2_NUMBER,0x1FE,Chassis_handle->steer_current[0],Chassis_handle->steer_current[1],Chassis_handle->steer_current[2],Chassis_handle->steer_current[3]);
	#endif
	#else
    jd_set_motor_current(&can1_tx_handle,0x200,Chassis_handle->speed_current[0],Chassis_handle->speed_current[1],Chassis_handle->speed_current[2],Chassis_handle->speed_current[3]);
	jd_set_motor_current(&can2_tx_handle,0x1FE,Chassis_handle->steer_current[0],Chassis_handle->steer_current[1],Chassis_handle->steer_current[2],Chassis_handle->steer_current[3]);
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
//   if((chassis_real_move_get()==no_moving||fabs(AGV_chassis->chassis_v_x)>0||fabs(AGV_chassis->chassis_v_y)>0)&&AGV_chassis->move_flag==0)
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
	Chassis_handle->speed_liner_vel[SPEED_FR]=chassis_speed_slope_x.real_time_tar/arm_cos_f32(PI/4.0f)+chassis_speed_slope_y.real_time_tar/arm_cos_f32(PI/4.0f)+Chassis_handle->Z_liner_vel;
	Chassis_handle->speed_liner_vel[SPEED_FL]=chassis_speed_slope_y.real_time_tar/arm_cos_f32(PI/4.0f)-chassis_speed_slope_x.real_time_tar/arm_cos_f32(PI/4.0f)+Chassis_handle->Z_liner_vel;
	Chassis_handle->speed_liner_vel[STEER_RR]=chassis_speed_slope_x.real_time_tar/arm_cos_f32(PI/4.0f)-chassis_speed_slope_y.real_time_tar/arm_cos_f32(PI/4.0f)+Chassis_handle->Z_liner_vel;
	Chassis_handle->speed_liner_vel[STEER_RL]=-chassis_speed_slope_y.real_time_tar/arm_cos_f32(PI/4.0f)-chassis_speed_slope_x.real_time_tar/arm_cos_f32(PI/4.0f)+Chassis_handle->Z_liner_vel;
	//把线速度按照减速比和车体的比例转成实际电机的目标转速
	Chassis_handle->tar_speed[SPEED_FR]=Chassis_handle->speed_liner_vel[SPEED_FR]  * 60.0f * REDUTION_RATIO
            / (2.0f * PI * WHEEL_RADIUS);
	Chassis_handle->tar_speed[SPEED_FL]=Chassis_handle->speed_liner_vel[SPEED_FL]  * 60.0f * REDUTION_RATIO
            / (2.0f * PI * WHEEL_RADIUS);
	Chassis_handle->tar_speed[STEER_RR]=Chassis_handle->speed_liner_vel[STEER_RR]  * 60.0f * REDUTION_RATIO
            / (2.0f * PI * WHEEL_RADIUS);
	Chassis_handle->tar_speed[STEER_RL]=Chassis_handle->speed_liner_vel[STEER_RL]  * 60.0f * REDUTION_RATIO
            / (2.0f * PI * WHEEL_RADIUS);
	//底盘pid
	Chassis_handle->speed_current[SPEED_FR]=my_pid_alg(&speed_v_a[SPEED_FR],speed_motor_3508[SPEED_FR].speed_rpm,Chassis_handle->tar_speed[SPEED_FR]);
	Chassis_handle->speed_current[SPEED_FL]=my_pid_alg(&speed_v_a[SPEED_FL],speed_motor_3508[SPEED_FL].speed_rpm,Chassis_handle->tar_speed[SPEED_FL]);
	Chassis_handle->speed_current[STEER_RR]=my_pid_alg(&speed_v_a[STEER_RR],speed_motor_3508[STEER_RR].speed_rpm,Chassis_handle->tar_speed[STEER_RR]);
	Chassis_handle->speed_current[STEER_RL]=my_pid_alg(&speed_v_a[STEER_RL],speed_motor_3508[STEER_RL].speed_rpm,Chassis_handle->tar_speed[STEER_RL]);
}
