#include "Small_Yaw.h"
#include "cmsis_os.h"
#include "pid_my.h"
#include "ins_task.h"
#include "detect.h"
#include "system.h"
#include "Nautilus_Vision.h"
#include "bsp_dwt.h"
Small_Yaw_t small_yaw;
float pitch_record=0;
//pitch轴自瞄
pid_alg pitch_vision_car_vel;
pid_alg pitch_vision_car_pos;
//yaw轴自瞄
pid_alg yaw_vision_car_vel;
pid_alg yaw_vision_car_pos;

pid_alg pitch_vel;
pid_alg pitch_pos;
//yaw轴pid
pid_alg yaw_normal_vel;
pid_alg yaw_normal_pos;
//
pid_alg fold_yaw_pos;
pid_alg fold_yaw_vel;
//yaw巡航
pid_alg cruise_yaw_pos;
pid_alg cruise_yaw_vel;
//
pid_alg yaw_vision_back_pos;
pid_alg yaw_vision_back_vel;
//
feed_forward yaw_feed_forward_vel;
feed_forward yaw_feed_forward_accel;
feed_forward pitch_feed_forward_vel;
feed_forward pitch_feed_dorward_accel;
//yaw折叠双环
yaw_get_reference_t yaw_ref;
get_measure_data_t measure_data;
first_order_filter_type_t vision_vel_filter;
first_order_filter_type_t vision_accel_filter;

// pid_alg yaw_fold_pos;
// pid_alg yaw_fold_vel;
//折叠电机是位置速度模式：pos：目标速度， vel:限制最大速度
void Start_Small_Yaw_Task(void const * argument)
{
	/* USER CODE BEGIN Start_Small_Yaw_Task */
	first_order_filter_init(&vision_vel_filter,1,10);
	first_order_filter_init(&vision_accel_filter,1,10);
	small_yaw_init(&small_yaw);
	/* Infinite loop */
	for(;;)
	{
		Get_Small_Yaw_Base_Angle(&Small_Yaw_Base_Angle);
	    Small_Yaw_State_Updata(&small_yaw);
	    Small_Yaw_Cal(&small_yaw);
		osDelay(1);
	}
	/* USER CODE END Start_Small_Yaw_Task */
}
void Get_Small_Yaw_Angle(Small_Yaw_t *small_yaw)
{

}
void small_yaw_init(Small_Yaw_t * small_yaw)
{
	Small_Yaw_Pid_Init();
	YawAutoLqrEso_Init(&lqr_control);
	Small_Yaw_Disable(small_yaw);
	small_yaw->small_yaw_state=SMALL_YAW_DISABLE;
	small_yaw->small_yaw_if_enable=false;
	small_yaw->gimbal_vision.if_execute_backing=false;
	small_yaw->gimbal_vision.VISION_STATE=ENEMY_LOST;
	small_yaw->gimbal_vision.if_back_appear=false;
	small_yaw->gimbal_vision.last_time_front_if_lost_enemy=true;
	small_yaw->gimbal_vision.front_if_lost_enemy=true;
	small_yaw->gimbal_cruise.PITCH_CRUISE_DIRECTION=RESERSE_TURN;
	small_yaw->gimbal_cruise.YAW_CRUISE_DIRECTION=RESERSE_TURN;
	//
	Auto_Aim_Init();
//0.0183 
}
void Auto_Aim_Init()
{
	parameter_config.j_kg_m2              = 0.0176f;    // 实测辨识
	parameter_config.b_nms_rad            = 0.0885f;    // 实测辨识
	parameter_config.k_theta              = 63.2455532f;  // 由 CARE 解出
	parameter_config.k_omega              = 2.01956588f;     // 由 CARE 解出
	parameter_config.k_i                  = 0.006;     // 先 0，稳定后再加
	//角度误差积分限幅
	parameter_config.theta_integral_limit_rad_s = 0.1f;   // 注意：0 = 无限幅！
	//摩擦力补偿
	parameter_config.tau_coulomb_nm       = 0.0178f;
	parameter_config.coulomb_smooth_rad_s = 1;
	parameter_config.eso_enable           = 1;        // 先关，基础闭环稳了再开
	parameter_config.eso_bandwidth_rad_s  = 60.0f;
	parameter_config.eso_comp_gain        = 0.1;     // 开 ESO 后从 0 → 1 慢慢加
	parameter_config.eso_comp_limit_nm    = 0.2f;
	//
	parameter_config.eso_omega_gate_rad_s = 0.8f;
	parameter_config.eso_alpha_gate_rad_s2= 8.0f;
	parameter_config.eso_comp_enable      = 0;
	//偏置自学习积分系数
	parameter_config.tau_bias_ki          = 0.05f;    
	//偏置自学习扭矩限幅
	parameter_config.tau_bias_limit_nm    = 0.1f;
	//扭矩测量值一阶低通滤波
	parameter_config.tau_meas_lpf_alpha   = 0.6f;    
	//角度误差死区限幅
	parameter_config.theta_deadband_rad   = 0.0001f;
	parameter_config.torque_soft_limit_nm = 2.15f;
	//算出来的最大扭矩位2.2
	parameter_config.torque_min_nm        = -2.15;    
	parameter_config.torque_max_nm        =  2.15;
	//扭矩斜率限幅
	parameter_config.torque_slew_rate_nm_s= 220.0f;
	parameter_config.torque_slew_enable   = 1;

	              parameter_config.lqr_ff.ff_accel_limit=5;
	 			  parameter_config.lqr_ff.S_K[2]=0;
				  parameter_config.lqr_ff.S_K[1]=0.5f;
				  parameter_config.lqr_ff.S_K[0]=0;
				  parameter_config.lqr_ff.lpf_number=0.005;
				  parameter_config.lqr_ff.dot_stample_number=0;
 				  parameter_config.lqr_ff.ddot_stample_number=0;
	//parameter_config.theta_deadband_rad   = 0.0001f;
	Feedforward_Init(&lqr_control.ff_handle,
	                  parameter_config.lqr_ff.ff_accel_limit,
					  parameter_config.lqr_ff.S_K,
					  parameter_config.lqr_ff.lpf_number,
					  parameter_config.lqr_ff.dot_stample_number,
					  parameter_config.lqr_ff.ddot_stample_number
					 );
	//Feedforward_Init(&LQR_ff_accel,);
}
void Small_Yaw_Pid_Init()
{
	//
	my_pid_init( &pitch_vision_car_pos,0.55,0.0,0.00,0,8);      //6.0,0,0 ,0,0 ,500//1.2,0.01,0,0,1,200//1.1,0.01,0,0,1,100
	//pid_init( &pid_Vision_Pitch_speed,0.7,0.0045,0.0,0.525, 9.5);      //0.5,0.00 ,0 ,0, 0 ,10//0.7,0.00,0,0, 0, 10//0.8,0.001,0,0,1, 10
	my_pid_init( &pitch_vision_car_vel,0.3,0,0.0,0, 4);      //0.5,0.00 ,0 ,0, 0 ,10//0.7,0.00,0,0, 0, 10//0.8,0.001,0,0,1, 10

	my_pid_init(&yaw_vision_car_pos,9, 0.0f, 0.0,0.0,210);
	my_pid_init(&yaw_vision_car_vel,900, 0, 0,150,16000);

    my_pid_init (&pitch_pos,0.5,0,0,0,5);
	my_pid_init (&pitch_vel,0.4,0,0,0,6);


	my_pid_init (&yaw_normal_pos,5,0,0,0,35);
    my_pid_init (&yaw_normal_vel,1.9,0,0,0,2.1);
	
	my_pid_init (&yaw_vision_back_pos,4,0,0,0,14);
    my_pid_init (&yaw_vision_back_vel,2,0,0,0,1.5);
	
	my_pid_init (&fold_yaw_pos,8,0,0,0,80);
    my_pid_init (&fold_yaw_vel,150,0,0,0,7000);

	my_pid_init (&cruise_yaw_pos,8,0,0,0,80);
    my_pid_init (&cruise_yaw_vel,250,0,0,0,10000);
	//
	feed_forward_init(&yaw_feed_forward_vel,0.21,0,60);
	feed_forward_init(&yaw_feed_forward_accel,0,0,1500);
	feed_forward_init(&pitch_feed_forward_vel,0,0,0);
	feed_forward_init(&pitch_feed_dorward_accel,0,0,100);
}
void Small_Yaw_State_Updata(Small_Yaw_t * small_yaw)
{
	Vision_tar_updata(&yaw_ref);
	//板件通信是否正常，正常则用传过来的状态，不正常则失能
	if(toe_is_error(BOARD_TO_BOARD_TOE)==true)
	{
		small_yaw->small_yaw_if_enable=false;
	}
	else
	{
		small_yaw->small_yaw_if_enable=small_Yaw_Rx_Message.mode_rx.AGV_MODE_T.if_small_yaw_enable;
	}
	if(toe_is_error(BOARD_TO_BOARD_TOE)==false && small_yaw->small_yaw_if_enable==true)
	{
		small_yaw->small_yaw_state=small_Yaw_Rx_Message.mode_rx.AGV_MODE_T.Small_yaw_stste;
	}
	else
	{
		small_yaw->small_yaw_state=SMALL_YAW_DISABLE;
	}
}
void Small_Yaw_Cal(Small_Yaw_t * small_yaw_run)
{
//	if(small_yaw_rx_message.mode_tx.AGV_MODE_T.ctrl_mode==RC_CTRL)
//	{
//		
//	}
//	else if(small_yaw_rx_message.mode_tx.AGV_MODE_T.ctrl_mode==PC_AGV)
//	{
//		
//	}
	switch(small_yaw_run->small_yaw_state)
	{
		case SMALL_YAW_AUTO :
		{
			if(FOLD_GIMBAL_STATE.FOLD_STATE==UNFOLD)
			{
				//展开完成
				Small_Yaw_Auto_Run(small_yaw_run);
			}
			else
			{
				Vision_Data_Reset(&small_yaw_run->gimbal_vision);
				small_yaw_unfolding_cal(small_yaw_run);
			}
			break;
		}
		case SMALL_YAW_DISABLE :
		{
			Small_Yaw_Disable(small_yaw_run);
			break;
		}
		case SMALL_YAW_RC :
		{
			Vision_Data_Reset(&small_yaw_run->gimbal_vision);
			pitch_record=INS.Pitch;
			if(FOLD_GIMBAL_STATE.FOLD_STATE==UNFOLD)
			{
				//展开完成
				Small_Yaw_Rc_Cal(small_yaw_run);
			}
			else
			{
				//
				small_yaw_unfolding_cal(small_yaw_run);
			}
			break;
		}
		case SMALL_YAW_FOLD :
		{
			Vision_Data_Reset(&small_yaw_run->gimbal_vision);
			pitch_record=INS.Pitch;
			if(FOLD_GIMBAL_STATE.if_reset_folding==true)
			{
				small_yaw_unfolding_cal(small_yaw_run);
			}
			else
			{
				small_yaw_fold_cal(small_yaw_run);
	        }
			break;
		}
		default :
		{
			Small_Yaw_Disable(small_yaw_run);
			break;
		}
	}
}
//void small
void Small_Yaw_Rc_Cal(Small_Yaw_t * small_yaw_follow)
{
	//两轴目标角度
	small_yaw_follow->gimbal_fold.roll_motor_tar_angle=UNFOLD_ANGLE;
	

	small_yaw_follow->tar_pitch-=small_Yaw_Rx_Message.rc_pitch_channel*0.0003f;
	PITCH_LIMIT(small_yaw_follow->tar_pitch);
	INS_OVER_ZERO(small_yaw_follow->tar_pitch);
	small_yaw_follow->measure_pitch=INS.Pitch;
	MIN_PATH(small_yaw_follow->measure_pitch,small_yaw_follow->tar_pitch);
	//
	small_yaw_follow->tar_yaw-=small_Yaw_Rx_Message.rc_yaw_channel*0.0003f;
	INS_OVER_ZERO(small_yaw_follow->tar_yaw);
	small_yaw_follow->measure_yaw=INS.Yaw;
	MIN_PATH(small_yaw_follow->measure_yaw,small_yaw_follow->tar_yaw);
									  my_pid_alg(&yaw_normal_pos,small_yaw_follow->measure_yaw,small_yaw_follow->tar_yaw);
	small_yaw_follow->yaw_set_current=my_pid_alg(&yaw_normal_vel,INS.Gyro[2]*10,yaw_normal_pos.tot_out);
									    my_pid_alg(&pitch_pos,small_yaw_follow->measure_pitch,small_yaw_follow->tar_pitch);
	small_yaw_follow->pitch_set_current=my_pid_alg(&pitch_vel,INS.Gyro[1],pitch_pos.tot_out)+Gravity_compensation(INS.Pitch);
	
	small_yaw_follow->gimbal_cruise.yaw_plus_ins=Small_Yaw_Base_Angle.small_yaw_diff_angle;
	small_yaw_follow->gimbal_cruise.pitch_cruise_tar_INS=INS.Pitch;
	small_yaw_follow->gimbal_fold.yaw_fold_tar_INS=INS.Yaw;
	small_yaw_follow->gimbal_vision.vision_tar_yaw=INS.YawTotalAngle;
	small_yaw_follow->gimbal_vision.vision_taw_pitch=INS.Pitch;
	small_yaw_follow->gimbal_vision.back_record_ins=Small_Yaw_Base_Angle.big_yaw_val_in_small_yaw_system;
	small_yaw_follow->gimbal_cruise.yaw_cruise_tar_INS=INS.YawTotalAngle;

}
/******以下为小yaw折叠计算******/
void small_yaw_fold_cal(Small_Yaw_t * small_yaw_fold)
{
	Small_Yaw_Fold_Motor_Cal(small_yaw_fold);
	//跟遥控器控制时用同一个变量
	//折叠状态时pitch一直水平，无论什么是否完成折叠
	//小yaw正置
	//折叠电机目标角度
	//small_yaw_fold->now_yaw_val=INS.Yaw;
	small_yaw_fold->gimbal_fold.yaw_fold_tar_INS=INS.Yaw-Small_Yaw_Base_Angle.small_yaw_diff_angle;
	INS_OVER_ZERO(small_yaw_fold->tar_pitch);

	small_yaw_fold->gimbal_fold.yaw_fold_measure_Yaw=INS.Yaw;
	MIN_PATH(small_yaw_fold->gimbal_fold.yaw_fold_measure_Yaw,small_yaw_fold->gimbal_fold.yaw_fold_tar_INS);

	                                my_pid_alg(&fold_yaw_pos,small_yaw_fold->gimbal_fold.yaw_fold_measure_Yaw,small_yaw_fold->gimbal_fold.yaw_fold_tar_INS);
	small_yaw_fold->yaw_set_current=my_pid_alg(&fold_yaw_vel,INS.Gyro[2]*10,fold_yaw_pos.tot_out);

									  my_pid_alg(&pitch_pos,INS.Pitch,small_yaw_fold->tar_pitch);
	small_yaw_fold->pitch_set_current=my_pid_alg(&pitch_vel,INS.Gyro[1],pitch_pos.tot_out);
	//
	small_yaw_fold->gimbal_cruise.yaw_plus_ins=Small_Yaw_Base_Angle.small_yaw_diff_angle;
	small_yaw_fold->gimbal_cruise.pitch_cruise_tar_INS=INS.Pitch;
	small_yaw_fold->gimbal_cruise.yaw_cruise_tar_INS=INS.YawTotalAngle;

	small_yaw_fold->tar_yaw=INS.Yaw;
	small_yaw_fold->gimbal_vision.vision_tar_yaw=INS.YawTotalAngle;
	small_yaw_fold->gimbal_vision.vision_taw_pitch=INS.Pitch;
	small_yaw_fold->gimbal_vision.back_record_ins=Small_Yaw_Base_Angle.big_yaw_val_in_small_yaw_system;
}
//折叠电机赋值过程
void Small_Yaw_Fold_Motor_Cal(Small_Yaw_t * small_yaw_folding)
{
	//折叠过程中，当小yaw回正时，折叠电机才开始折叠
	if(FOLD_GIMBAL_STATE.FOLD_STATE==FOLD)
	{
		//折叠完成后锁死
		small_yaw_folding->gimbal_fold.roll_motor_tar_angle=FOLD_ANGLE;
		//折叠完成后pitch等于当前值
		small_yaw_folding->tar_pitch=INS.Pitch;
    }
	else
	{
		//这里加上了大yaw的pitch，使上坡下坡时保持大小yaw相对角度不变
		small_yaw_folding->tar_pitch=PITCH_HORIZON_INS_VAL+small_Yaw_Rx_Message.pitch_val;
		//折叠过程中判断小yaw是否回中,pitch是否水平
		if(FOLD_GIMBAL_STATE.yaw_if_back_mid==true && FOLD_GIMBAL_STATE.pitch_if_horizon==true && FOLD_GIMBAL_STATE.chassis_if_back_center==true)
		{
			small_yaw_folding->gimbal_fold.roll_motor_tar_angle=FOLD_ANGLE;
		}
		else
		{
			small_yaw_folding->gimbal_fold.roll_motor_tar_angle=UNFOLD_ANGLE;	
		}
	}
}
void small_yaw_unfolding_cal(Small_Yaw_t * small_yaw_unfolding)
{
	//

	//展开过程yaw和pitch固定，检测到展开完成直接切换到其他状态
	small_yaw_unfolding->gimbal_fold.roll_motor_tar_angle=UNFOLD_ANGLE;
	//
	small_yaw_unfolding->tar_pitch=PITCH_HORIZON_INS_VAL+small_Yaw_Rx_Message.pitch_val;
	
	small_yaw_unfolding->gimbal_fold.yaw_fold_tar_INS=INS.Yaw-Small_Yaw_Base_Angle.small_yaw_diff_angle;
	INS_OVER_ZERO(small_yaw_unfolding->tar_pitch);

	small_yaw_unfolding->gimbal_fold.yaw_fold_measure_Yaw=INS.Yaw;
	MIN_PATH(small_yaw_unfolding->gimbal_fold.yaw_fold_measure_Yaw,small_yaw_unfolding->gimbal_fold.yaw_fold_tar_INS);

	                                my_pid_alg(&fold_yaw_pos,small_yaw_unfolding->gimbal_fold.yaw_fold_measure_Yaw,small_yaw_unfolding->gimbal_fold.yaw_fold_tar_INS);
	small_yaw_unfolding->yaw_set_current=my_pid_alg(&fold_yaw_vel,INS.Gyro[2]*10,fold_yaw_pos.tot_out);

									  my_pid_alg(&pitch_pos,INS.Pitch,small_yaw_unfolding->tar_pitch);
	small_yaw_unfolding->pitch_set_current=my_pid_alg(&pitch_vel,INS.Gyro[1],pitch_pos.tot_out);
	//
	small_yaw_unfolding->gimbal_cruise.yaw_plus_ins=Small_Yaw_Base_Angle.small_yaw_diff_angle;
	small_yaw_unfolding->gimbal_cruise.pitch_cruise_tar_INS=INS.Pitch;
	small_yaw_unfolding->gimbal_cruise.yaw_cruise_tar_INS=INS.YawTotalAngle;
	small_yaw_unfolding->tar_yaw=INS.Yaw;
	small_yaw_unfolding->gimbal_vision.vision_tar_yaw=INS.YawTotalAngle;
	small_yaw_unfolding->gimbal_vision.vision_taw_pitch=INS.Pitch;
	small_yaw_unfolding->gimbal_vision.back_record_ins=Small_Yaw_Base_Angle.big_yaw_val_in_small_yaw_system;
}
//巡航
void Small_Yaw_Cruise(Small_Yaw_t * small_yaw_cruise)
{
	small_yaw_cruise->gimbal_fold.roll_motor_tar_angle=UNFOLD_ANGLE;
	Yaw_Cruise_Direction_Change(small_yaw_cruise);
	Pitch_Cruise_Direction_Change(small_yaw_cruise);
	//total_yaw
	small_yaw_cruise->gimbal_cruise.yaw_cruise_tar_INS=Small_Yaw_Base_Angle.big_yaw_val_in_small_yaw_system+small_yaw_cruise->gimbal_cruise.yaw_plus_ins;
	//
	small_yaw_cruise->gimbal_cruise.pitch_cruise_tar_INS+=small_yaw_cruise->gimbal_cruise.pitch_increase_ins;
				                      my_pid_alg(&cruise_yaw_pos,INS.YawTotalAngle,small_yaw_cruise->gimbal_cruise.yaw_cruise_tar_INS);
	small_yaw_cruise->yaw_set_current=my_pid_alg(&cruise_yaw_vel,INS.Gyro[2]*10,cruise_yaw_pos.tot_out);

									    my_pid_alg(&pitch_pos,INS.Pitch,small_yaw_cruise->gimbal_cruise.pitch_cruise_tar_INS);
	small_yaw_cruise->pitch_set_current=my_pid_alg(&pitch_vel,INS.Gyro[1],pitch_pos.tot_out);

	small_yaw_cruise->gimbal_vision.back_record_ins=Small_Yaw_Base_Angle.big_yaw_val_in_small_yaw_system;
	small_yaw_cruise->tar_yaw=INS.Yaw;
	small_yaw_cruise->tar_pitch=INS.Pitch;
	small_yaw_cruise->gimbal_fold.yaw_fold_tar_INS=INS.Yaw;
	small_yaw_cruise->gimbal_vision.vision_tar_yaw=INS.Yaw;
	small_yaw_cruise->gimbal_vision.vision_taw_pitch=INS.Pitch;
	pitch_record=INS.Pitch;
}
//yaw巡航方向改变
void Yaw_Cruise_Direction_Change(Small_Yaw_t * small_yaw_cruise)
{
	if(Small_Yaw_Base_Angle.small_yaw_diff_angle>LEFT_MAX_DIFF_ANGLE)
	{
		small_yaw_cruise->gimbal_cruise.YAW_CRUISE_DIRECTION=RESERSE_TURN ;
	}
	else if(Small_Yaw_Base_Angle.small_yaw_diff_angle<RIGHT_MAX_DIFF_ANGLE)
	{
		//左正右负
		small_yaw_cruise->gimbal_cruise.YAW_CRUISE_DIRECTION=ROTATION_TURN;
	}
	else
	{
		if(small_yaw_cruise->gimbal_cruise.YAW_CRUISE_DIRECTION==NO_TURN)
		{
			if(Small_Yaw_Base_Angle.small_yaw_diff_angle>0)
			{
				small_yaw_cruise->gimbal_cruise.YAW_CRUISE_DIRECTION=RESERSE_TURN;
			}
			else
			{
				small_yaw_cruise->gimbal_cruise.YAW_CRUISE_DIRECTION=ROTATION_TURN;
			}
		}
	}
	small_yaw_cruise->gimbal_cruise.yaw_increase_ins=small_yaw_cruise->gimbal_cruise.YAW_CRUISE_DIRECTION*YAW_CRUISE_INC;
	//偏差值累加，该值为小yaw相对大yaw的差角，在其他模式下等于当前差角
	small_yaw_cruise->gimbal_cruise.yaw_plus_ins+=small_yaw_cruise->gimbal_cruise.yaw_increase_ins;
} 
void Pitch_Cruise_Direction_Change(Small_Yaw_t * small_yaw_cruise)
{
	if(INS.Pitch>PITCH_MAX_LIMIT)
	{
		small_yaw_cruise->gimbal_cruise.PITCH_CRUISE_DIRECTION=RESERSE_TURN;
	}
	else if(INS.Pitch<PITCH_MIN_LIMIT)
	{
		small_yaw_cruise->gimbal_cruise.PITCH_CRUISE_DIRECTION=ROTATION_TURN;
	}
	else
	{
		if(small_yaw_cruise->gimbal_cruise.PITCH_CRUISE_DIRECTION==NO_TURN)
		{
			if(INS.Pitch>PITCH_HORIZON_INS_VAL)
			{
				small_yaw_cruise->gimbal_cruise.PITCH_CRUISE_DIRECTION=RESERSE_TURN;
			}
			else
			{
				small_yaw_cruise->gimbal_cruise.PITCH_CRUISE_DIRECTION=ROTATION_TURN;
			}
		}
	}
	small_yaw_cruise->gimbal_cruise.pitch_increase_ins=small_yaw_cruise->gimbal_cruise.PITCH_CRUISE_DIRECTION*PITCH_CRUISE_INC;
}
void Small_Yaw_Auto_Run(Small_Yaw_t * Small_Yaw_Auto)
{
	//
	Judge_Vision_State(Small_Yaw_Auto);
	switch (Small_Yaw_Auto->gimbal_vision.VISION_STATE)
	{
		//
		case  VISION_LOST:
		{	
			Small_Yaw_Cruise(Small_Yaw_Auto);
			break;
		}
		case ENEMY_FRONT :
		{
			Vision_Front(Small_Yaw_Auto);
			break;
		}
		case ENEMY_LOST :
		{
			Small_Yaw_Cruise(Small_Yaw_Auto);
			break;
		}
		case ENEMY_BACK :
		{
			Vision_Back(Small_Yaw_Auto);
			//Vision_Front(Small_Yaw_Auto);
			break;
		}
		default:
		{
			Small_Yaw_Cruise(Small_Yaw_Auto);
			break;
		}
	}
	//记录切换瞬间
	Small_Yaw_Auto->gimbal_vision.LAST_TIME_VISIOIN_STATE=Small_Yaw_Auto->gimbal_vision.VISION_STATE;
} 
//
void Judge_Vision_State(Small_Yaw_t * Small_Yaw_Auto)
{
	if(toe_is_error(VISION_TOE)==false)
	{
		if(wust_vision_rx.appear==1 && wust_vision_rx.source_camera==1   )
		{
			//判断主相机是否瞄上
			Small_Yaw_Auto->gimbal_vision.front_if_lost_enemy=false;
			Small_Yaw_Auto->gimbal_vision.if_back_appear=false;
		}
		else
		{
			Small_Yaw_Auto->gimbal_vision.front_if_lost_enemy=true;
			//感知相机瞄到敌人
			if(wust_vision_rx.appear==1 && (wust_vision_rx.source_camera==2 || wust_vision_rx.source_camera==3))
			{
				Small_Yaw_Auto->gimbal_vision.if_back_appear=true;
			}
			else
			{
				Small_Yaw_Auto->gimbal_vision.if_back_appear=false;
			}
		}
    }
	else
	{
		Small_Yaw_Auto->gimbal_vision.if_back_appear=false;
		Small_Yaw_Auto->gimbal_vision.front_if_lost_enemy=true;
	}
//	judge_Left_OR_Right(Small_Yaw_Auto);
//	//
//	if(Small_Yaw_Auto->gimbal_vision.VISION_STATE==ENEMY_FRONT)
//	{
//		Small_Yaw_Auto->gimbal_vision.if_execute_backing=false;
//	}
//	else
//	{
//		if(Small_Yaw_Auto->gimbal_vision.if_back_appear==true)
//		{
//			Small_Yaw_Auto->gimbal_vision.if_execute_backing=true;
//		} 
//	}
//	if(Small_Yaw_Auto->gimbal_vision.VISION_STATE==ENEMY_BACK && Small_Yaw_Auto->gimbal_vision.if_execute_backing==true && fabs(Small_Yaw_Auto->gimbal_vision.vision_back_tar_yaw-INS.YawTotalAngle)<10)
//	{
//		Small_Yaw_Auto->gimbal_vision.if_execute_backing=false;
//	}
	//记录主相机丢失目标时的时刻
	if(Small_Yaw_Auto->gimbal_vision.front_if_lost_enemy==true && Small_Yaw_Auto->gimbal_vision.last_time_front_if_lost_enemy==false)
	{
		Small_Yaw_Auto->gimbal_vision.front_camera_lost_enemy_time=HAL_GetTick();
	}
	//当丢失目标时计时
	
	if(Small_Yaw_Auto->gimbal_vision.front_if_lost_enemy==true)
	{
		Small_Yaw_Auto->gimbal_vision.front_camera_lost_cnt=HAL_GetTick()-Small_Yaw_Auto->gimbal_vision.front_camera_lost_enemy_time;
	}
	else
	{
		//主相机识别时
		Small_Yaw_Auto->gimbal_vision.front_camera_lost_cnt=0;
	}

	if(toe_is_error(VISION_TOE)==false)
	{
		if(Small_Yaw_Auto->gimbal_vision.front_if_lost_enemy==false || Small_Yaw_Auto->gimbal_vision.front_camera_lost_cnt <VISION_LOST_MAX_TIME)
		{
			Small_Yaw_Auto->gimbal_vision.VISION_STATE=ENEMY_FRONT;
		}
		else 
		{
			if(Small_Yaw_Auto->gimbal_vision.if_back_appear==true)
			{
				Small_Yaw_Auto->gimbal_vision.VISION_STATE=ENEMY_BACK;
			}
			else
			{
				Small_Yaw_Auto->gimbal_vision.VISION_STATE=ENEMY_LOST;
			}
		}
    }
	else
	{
		Small_Yaw_Auto->gimbal_vision.VISION_STATE=VISION_LOST;
	}
	Small_Yaw_Auto->gimbal_vision.last_time_front_if_lost_enemy=Small_Yaw_Auto->gimbal_vision.front_if_lost_enemy;
}
void judge_Left_OR_Right(Small_Yaw_t * Small_Yaw_Auto)
{
	if(Small_Yaw_Auto->gimbal_vision.if_execute_backing==false)
	{
		if(wust_vision_rx.source_camera==2)
		{
			Small_Yaw_Auto->gimbal_vision.BACK_DIR=LEFT;
		}
		else if(wust_vision_rx.source_camera==3)
		{
			Small_Yaw_Auto->gimbal_vision.BACK_DIR=RIGHT;
		}
		else
		{
			Small_Yaw_Auto->gimbal_vision.BACK_DIR=NONE_DIR;
		}
    }
	else
	{
		Small_Yaw_Auto->gimbal_vision.BACK_DIR=Small_Yaw_Auto->gimbal_vision.BACK_DIR;
	}
}
float Gravity_compensation(float pitch_angle)
{ 
  
  
  
  float compensation_output;
  
  
  
//  if(pitch_angle>0)
//  {
    compensation_output=-0.8f*cos((pitch_angle)/57.3f);
//  }
//  else compensation_output=0;
//  compensation_output=gimbal_gravity*Lever_arm*cos(pitch_angle/57.3);
//  compensation_output=Gravity_torque*cos(pitch_angle/57.3);
  
  return compensation_output;
}
//

void Vision_Front(Small_Yaw_t * yaw_vision_front)
{
	yaw_vision_front->gimbal_fold.roll_motor_tar_angle=UNFOLD_ANGLE;
	if(wust_vision_rx.appear==1)
	{
		yaw_vision_front->gimbal_vision.vision_tar_yaw=wust_vision_rx.target_yaw;
		yaw_vision_front->gimbal_vision.vision_taw_pitch=wust_vision_rx.target_pitch;
		pitch_record=INS.Pitch;
	}
	else
	{
		yaw_vision_front->gimbal_vision.vision_tar_yaw=INS.Yaw;
		yaw_vision_front->gimbal_vision.vision_taw_pitch=pitch_record;
	}
	PITCH_LIMIT(yaw_vision_front->gimbal_vision.vision_taw_pitch);
	//
	yaw_vision_front->gimbal_vision.vision_mrasure_pitch=INS.Pitch;
	yaw_vision_front->gimbal_vision.vision_measure_yaw=INS.Yaw;
	MIN_PATH(yaw_vision_front->gimbal_vision.vision_measure_yaw,yaw_vision_front->gimbal_vision.vision_tar_yaw);
	// //前馈目前先不需要加
//	                                  my_pid_alg(&yaw_vision_car_pos,yaw_vision_front->gimbal_vision.vision_measure_yaw,yaw_vision_front->gimbal_vision.vision_tar_yaw);
//	 yaw_vision_front->yaw_set_current=my_pid_alg(&yaw_vision_car_vel,(INS.Gyro[2]*10),yaw_vision_car_pos.tot_out+feed_forward_calculate(&yaw_feed_forward_vel,wust_vision_rx.v_yaw))+feed_forward_calculate(&yaw_feed_forward_accel,wust_vision_rx.a_yaw);

	 								   my_pid_alg(&pitch_vision_car_pos,yaw_vision_front->gimbal_vision.vision_mrasure_pitch,yaw_vision_front->gimbal_vision.vision_taw_pitch);
	 yaw_vision_front->pitch_set_current=my_pid_alg(&pitch_vision_car_vel,INS.Gyro[1],pitch_vision_car_pos.tot_out+feed_forward_calculate(&pitch_feed_forward_vel,wust_vision_rx.v_pitch))+Gravity_compensation(INS.Pitch);
	Get_LQR_Control_data(&measure_state,&vision_reference_val);
	YawAutoLqrEso_Calc(&lqr_control,&parameter_config,&measure_state,&vision_reference_val,yaw_ref.run_cycle_period,&lqr_output);
	//扭矩转到转矩电流再映射到can协议的电流给定
	yaw_vision_front->yaw_set_current=(lqr_output.tau_cmd_nm/TORQUE_CONST_6020)/3.0f*16384.0f;
	if(yaw_vision_front->yaw_set_current>16200.0f)
	{
		yaw_vision_front->yaw_set_current=16200.0f;
	}
	else if(yaw_vision_front->yaw_set_current< -16000.0f)
	{
		yaw_vision_front->yaw_set_current=-16000.0f;
	}
	yaw_vision_front->gimbal_vision.back_record_ins=Small_Yaw_Base_Angle.big_yaw_val_in_small_yaw_system;
	yaw_vision_front->gimbal_cruise.yaw_plus_ins=Small_Yaw_Base_Angle.small_yaw_diff_angle;
	yaw_vision_front->gimbal_cruise.yaw_cruise_tar_INS=INS.YawTotalAngle;

	yaw_vision_front->gimbal_cruise.pitch_cruise_tar_INS=INS.Pitch;
	yaw_vision_front->gimbal_fold.yaw_fold_tar_INS=	INS.Yaw;
	yaw_vision_front->tar_pitch=INS.Pitch;
	yaw_vision_front->tar_yaw=INS.Yaw;


}
//
void Vision_Back(Small_Yaw_t * yaw_vision_back)
{
	yaw_vision_back->gimbal_fold.roll_motor_tar_angle=UNFOLD_ANGLE;

	//执行掉头过程中BACK_DIR锁死
	//目标INS值为切换前一时刻小yaw坐标系下的大yawINS值加上需要转的度数
//	if(yaw_vision_back->gimbal_vision.BACK_DIR==RIGHT)
//	{
//		yaw_vision_back->gimbal_vision.vision_back_tar_yaw=yaw_vision_back->gimbal_vision.back_record_ins-RIGHT_CANERA_ANGLE;
//	}
//	else if(yaw_vision_back->gimbal_vision.BACK_DIR==LEFT)
//	{
//		yaw_vision_back->gimbal_vision.vision_back_tar_yaw=yaw_vision_back->gimbal_vision.back_record_ins+LEFT_CAMERA_ANGLE;
//	}
//	else
//	{
//		yaw_vision_back->gimbal_vision.vision_back_tar_yaw=INS.YawTotalAngle;
//	}
//	//pitch在掉头时保持巡航
//	Pitch_Cruise_Direction_Change(yaw_vision_back);
//	yaw_vision_back->gimbal_cruise.pitch_cruise_tar_INS+=yaw_vision_back->gimbal_cruise.pitch_increase_ins;
	
	yaw_vision_back->gimbal_vision.vision_back_tar_yaw=wust_vision_rx.yaw_total_target;
	yaw_vision_back->gimbal_vision.vision_taw_pitch=wust_vision_rx.target_pitch;
	PITCH_LIMIT(yaw_vision_back->gimbal_vision.vision_taw_pitch);

	                                   my_pid_alg(&yaw_normal_pos,INS.YawTotalAngle,yaw_vision_back->gimbal_vision.vision_back_tar_yaw);
	 yaw_vision_back->yaw_set_current=my_pid_alg(&yaw_normal_vel,INS.Gyro[2]*10,yaw_normal_pos.tot_out);

	 								   my_pid_alg(&pitch_pos,INS.Pitch,yaw_vision_back->gimbal_vision.vision_taw_pitch);
    yaw_vision_back->pitch_set_current=my_pid_alg(&pitch_vel,INS.Gyro[1],pitch_pos.tot_out);
	
	yaw_vision_back->gimbal_vision.vision_tar_yaw=INS.YawTotalAngle;
	
	yaw_vision_back->gimbal_cruise.yaw_cruise_tar_INS=INS.YawTotalAngle;
	yaw_vision_back->gimbal_cruise.yaw_plus_ins=Small_Yaw_Base_Angle.small_yaw_diff_angle;
	yaw_vision_back->tar_pitch=INS.Pitch;
	yaw_vision_back->tar_yaw=INS.Yaw;
	yaw_vision_back->gimbal_fold.yaw_fold_tar_INS=INS.Yaw;
	yaw_vision_back->gimbal_cruise.pitch_cruise_tar_INS=INS.Pitch;
}
//
//
void Ritch_Motor_Disable(void)
{
	Disable_DM4310_motor(&can2_tx_handle,PITCH_MOTOR_TX_ID);
}
void Pitch_Motor_Enable(void)
{
	if(roll_motor_4310.ERR==0)
	{
		Enable_DM4310_motor(&can2_tx_handle,PITCH_MOTOR_TX_ID);	
	}
}
//折叠电机使能失能
void Roll_motor_disable(void)
{
	Disable_DM4310_motor(&can2_tx_handle,ROLL_MOTOR_TX_ID);
}
void Roll_motor_enable(void)
{
	if(roll_motor_4310.ERR==0)
	{
		Enable_DM4310_motor(&can2_tx_handle,ROLL_MOTOR_TX_ID);	
	}
}
void Pitch_Set_Torque()
{
	MIT_ctrl_motor(&can2_tx_handle,PITCH_MOTOR_TX_ID,0,0,0,0,small_yaw.pitch_set_current);
}
//
void ROLL_Motor_Set_Pos()
{
	Pos_ctrl_motor(&can2_tx_handle,ROLL_MOTOR_TX_ID,small_yaw.gimbal_fold.roll_motor_tar_angle,14);
	//Pos_ctrl_motor(&hcan2,0x05,0,0);
}
//
void Small_Yaw_Disable(Small_Yaw_t * small_yaw_disable)
{
	small_yaw_disable->pitch_set_current=0;
	small_yaw_disable->gimbal_vision.VISION_STATE=ENEMY_LOST;
	small_yaw_disable->yaw_set_current=0;
	//
	small_yaw_disable->gimbal_vision.back_record_ins=Small_Yaw_Base_Angle.big_yaw_val_in_small_yaw_system;
	small_yaw_disable->gimbal_vision.vision_tar_yaw=INS.YawTotalAngle;
	small_yaw_disable->gimbal_vision.vision_taw_pitch=INS.Pitch;

	small_yaw_disable->gimbal_cruise.pitch_cruise_tar_INS=INS.Pitch;
	small_yaw_disable->gimbal_cruise.yaw_cruise_tar_INS=INS.YawTotalAngle;
	small_yaw_disable->gimbal_cruise.yaw_plus_ins=Small_Yaw_Base_Angle.small_yaw_diff_angle;
	small_yaw_disable->tar_pitch=INS.Pitch;
	small_yaw_disable->tar_yaw=INS.Yaw;
	//small_yaw_disable->gimbal_cruise.YAW_CRUISE_DIRECTION=0;
	small_yaw_disable->gimbal_cruise.PITCH_CRUISE_DIRECTION=1;
    small_yaw_disable->gimbal_cruise.YAW_CRUISE_DIRECTION=1;
	//折叠状态
	if(FOLD_GIMBAL_STATE.FOLD_STATE==FOLD)
	{
		small_yaw_disable->gimbal_fold.roll_motor_tar_angle=FOLD_ANGLE;
	}
	else
	{
	    small_yaw_disable->gimbal_fold.roll_motor_tar_angle=UNFOLD_ANGLE;
	}
	small_yaw_disable->gimbal_vision.if_execute_backing=false;
	small_yaw_disable->gimbal_vision.VISION_STATE=ENEMY_LOST;
	pitch_record=INS.Pitch;
	small_yaw_disable->gimbal_vision.if_back_appear=false;
	small_yaw_disable->gimbal_vision.front_if_lost_enemy=true;
	small_yaw_disable->gimbal_vision.front_camera_lost_cnt=5000;
	small_yaw_disable->gimbal_vision.front_camera_lost_enemy_time=HAL_GetTick()-5000;
	//set_motor_current();
}
int hjh=0;
void Vision_tar_updata(yaw_get_reference_t *get_ref)
{
	get_ref->run_cycle_period=DWT_GetDeltaT(&get_ref->time_cnt);
	if (!(get_ref->run_cycle_period > 1e-5) || get_ref->run_cycle_period > 0.02)
	{
		get_ref->run_cycle_period = 0.001;   // 用 !(x>eps) 写法可同时挡 NaN
	}
	//
	if(wust_vision_rx.appear==1 && wust_vision_rx.source_camera==1&& toe_is_error(VISION_TOE)==false)
	{
		//目标yaw
		get_ref->vision_tar_now_yaw_angle=wust_vision_rx.yaw_total_target;
		get_ref->vision_tar_now_yaw_rad=get_ref->vision_tar_now_yaw_angle/180.0f*PI;
		get_ref->yaw_diff=(get_ref->vision_tar_now_yaw_rad-get_ref->vision_tar_last_yaw);
		//1: 直接用视觉目标值
		//2：位置目标值差分
		//采用滤波加差分的方法是因为视觉发来的目标加速度和目标角速度不是位置曲线的实际一阶导和二阶导，直接差分噪声太大，这里加了一个滤波后效果好了一些
		#if USE_VISION_TAR		
        get_ref->vision_tar_vel_yaw_now=wust_vision_rx.yaw_vel_rad_s;
		#else
		//差角 1: 差分
	    get_ref->vision_tar_vel_yaw_now=get_ref->yaw_diff/get_ref->run_cycle_period;
		first_order_filter_cali(&vision_vel_filter,get_ref->vision_tar_vel_yaw_now);
		get_ref->vision_tar_vel_yaw_now=vision_vel_filter.out;
		#endif
		//一阶低通滤波对速度进行差分
		get_ref->vision_tar_accel_w_now=((get_ref->vision_tar_vel_yaw_now-get_ref->vision_tar_vel_yaw_last)/get_ref->run_cycle_period);
		first_order_filter_cali(&vision_accel_filter,get_ref->vision_tar_accel_w_now);
		//get_ref->vision_tar_accel_w_now=vision_accel_filter.out;
		get_ref->vision_tar_accel_w_now=wust_vision_rx.yaw_accel_rad_s2;
		// 记录上一次和前一次的值
		get_ref->vision_tar_vel_yaw_last=get_ref->vision_tar_vel_yaw_now;
		get_ref->vision_tar_previous_yaw=get_ref->vision_tar_last_yaw;
		get_ref->vision_tar_last_yaw=get_ref->vision_tar_now_yaw_rad;
	}
	//感知相机
//	else if(wust_vision_rx.appear==1 && (wust_vision_rx.source_camera==2 || wust_vision_rx.source_camera==3)&& toe_is_error(VISION_TOE)==false)
//	{
//		get_ref->yaw_diff=0;
//		get_ref->vision_tar_now_yaw_angle=get_ref->vision_tar_last_yaw;
//		get_ref->vision_tar_now_yaw_rad=get_ref->vision_tar_now_yaw_angle/180.0f*PI;
//		get_ref->vision_tar_vel_yaw_now=0;
//		get_ref->vision_tar_accel_w_now=0;
//		get_ref->vision_tar_vel_yaw_last=0;
//		get_ref->vision_tar_last_yaw=get_ref->vision_tar_now_yaw_angle;
//		get_ref->vision_tar_previous_yaw=get_ref->vision_tar_last_yaw;
//	}
	else
	{
		get_ref->yaw_diff=0;
		get_ref->vision_tar_now_yaw_angle=INS.YawTotalAngle;
		get_ref->vision_tar_now_yaw_rad=get_ref->vision_tar_now_yaw_angle/180.0f*PI;
		get_ref->vision_tar_vel_yaw_now=0;
		get_ref->vision_tar_accel_w_now=0;
		get_ref->vision_tar_vel_yaw_last=0;
		get_ref->vision_tar_last_yaw=INS.YawTotalAngle/180.0f*PI;
		get_ref->vision_tar_previous_yaw=INS.YawTotalAngle/180.0f*PI;
	}
	Vision_Get_Measure(&measure_data);
	if(small_yaw.gimbal_vision.VISION_STATE  !=  ENEMY_FRONT || toe_is_error(VISION_TOE)==true)
	{
		YawAutoLqrEso_Reset(&lqr_control,measure_data.measure_yaw_rad,measure_data.measure_yaw_vel_rad_s);
	}
}
void Vision_Get_Measure(get_measure_data_t * measure_data)
{
	measure_data->measure_yaw_angle=INS.YawTotalAngle;
	measure_data->measure_yaw_rad=measure_data->measure_yaw_angle/180.0f*PI;
	measure_data->measure_yaw_vel_rad_s=INS.Gyro[2];
//	 if((yaw_ref.vision_tar_now_yaw_rad-measure_data->measure_yaw_rad)>PI)
//	 {
//	 	measure_data->measure_yaw_rad+=2*PI;
//	 }
//	 else if ((yaw_ref.vision_tar_now_yaw_rad-measure_data->measure_yaw_rad)<-PI)
//	 {
//	 	/* code */
//	 	measure_data->measure_yaw_rad-=2*PI;
//	 }
//   转矩电流转成实际扭矩
	measure_data->measure_torque=yaw_motor_6020.given_current/16384.0f *3.0f  *  0.741f;
}
void Get_LQR_Control_data(YawAutoLqrEsoFeedback_t *feed_back,YawAutoLqrEsoReference_t *reference)
{
	feed_back->omega_rad_s=measure_data.measure_yaw_vel_rad_s;
	feed_back->theta_rad=measure_data.measure_yaw_rad;
	feed_back->tau_meas_nm=measure_data.measure_torque;
	feed_back->feedback_ok=true;
	reference->alpha_rad_s2=yaw_ref.vision_tar_accel_w_now;
	reference->omega_rad_s=yaw_ref.vision_tar_vel_yaw_now;
	reference->theta_rad=yaw_ref.vision_tar_now_yaw_rad;
	//yaw_ref
}
void Vision_Data_Reset(gimbal_vision_t *vision_data)
{
	vision_data->front_camera_lost_enemy_time= HAL_GetTick()-5000;
	vision_data->front_camera_lost_cnt=5000;
	vision_data->if_back_appear=false;
	vision_data->front_if_lost_enemy=true;
	vision_data->if_execute_backing=false;
	vision_data->VISION_STATE=ENEMY_LOST;
	vision_data->LAST_TIME_VISIOIN_STATE=ENEMY_LOST;
	vision_data->BACK_DIR=NONE_DIR;
	
}