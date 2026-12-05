#ifndef YAW_LQR_CAL_H
#define YAW_LQR_CAL_H
#include "main.h"
//参考目标值
typedef struct
{
	float theat_ref;
	float vel_ref;
	float accel_ref;
	
}yaw_ref_data_t;
//测量值
typedef struct
{
	//角度测量
	float mear_angle_in_rad;
	//速度
    float mear_vel_in_rad_s;
	float mear_toque_in_NM;
	//加速度
	float mear_accel_in_rad_s2;
}yaw_mea_data_t;
typedef struct
{
	float B ;
	float J_kg_m2;
	//离线算出来的增益矩阵
	float k_angle_gain;
	float k_vel_gain;
	
	float k_i;
	//扭矩变化率限幅
	float torque_change_rate_limit;
	
	float tau_max_limit;
}yaw_lqr_cfg_t;
typedef struct
{
	//lqr 闭环
	float angle_circle_torque;
	float vel_circle_torque;
	float lqr_set_torque;
	//前馈
	float accel_feed_forward;
	float vel_feed_forward;
	float total_feed_forward;
	//积分项
	float torque_set_i;
	
	//最终施加的扭矩
	float ultimate_set_torque;
	float last_torque_set;
	
}lqr_out_t;
typedef struct
{
	//角度误差
	float angle_err;
	//速度误差
    float vel_err;	
	float torque_change_rate;
	float cal_period;
	float torque_inc_max_val;
}lqr_control_t;
#define LQR_OUT_LIMIT(OUT,LIMIT)\
{\
	if(OUT>LIMIT)\
	{\
		OUT=LIMIT;\
	}\
	else if(OUT < - LIMIT)\
	{\
		OUT= -LIMIT;\
	}\
}
#endif