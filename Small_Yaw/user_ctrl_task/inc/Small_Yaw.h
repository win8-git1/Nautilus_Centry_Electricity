#ifndef SMALL_YAW_H
#define SMALL_YAW_H
#include "main.h"
#include "bsp_transmit.h"
#include  "pid_my.h"
#include "CAN_receive.h"
#include "yaw_auto_lqr_eso_controller.h"
#define SMALL_YAW_FRONT_POS 2093
//
#define FOLD_MOTOR_FOLD_POS
#define FOLD_MOTOR_UNFOLD_POS
//pitch机械限位
#define PITCH_POS_LIMIT_MAX 23
#define PITCH_POS_LIMIT_MIN -34.5
//#define PITCH_FOLD_
//2秒
#define VISION_LOST_MAX_TIME (1000*2)
#define LEFT_MAX_DIFF_ANGLE 33.0f
#define RIGHT_MAX_DIFF_ANGLE -33.0f
//
#define YAW_LEFT_MECHINE_LIMIT 2982
#define YAW_RIGTH_MECHINE_LIMIT 993
//
#define YAW_LEFT_LIMIT 2650
#define YAW_RIGTH_LIMIT 1300
//
#define PITCH_MAX_LIMIT 5
#define PITCH_MIN_LIMIT -15
//
#define YAW_CRUISE_INC 0.06
#define PITCH_CRUISE_INC 0.06
//两个感知相机的角度
#define LEFT_CAMERA_ANGLE 110.0f
#define RIGHT_CANERA_ANGLE 130.0f
//6020转矩常数
#define TORQUE_CONST_6020   0.741f
#define	USE_VISION_TAR 1

#define K_THEAT_GAIN_CAR 30.0f;  // 打车角度反馈增益
#define K_OMEGA_GAIN_CAR 1.20824629f;     //打车角速度反馈增益

#define K_THEAT_GAIN_OUTPOST 30.0f;  // 打前哨角度反馈增益
#define K_OMEGA_GAIN_OUTPOST 1.24730946f;     //打车角速度反馈增益
#define K_ACC_FF_CAR 1.0f
#define K_VEL_FF_CAR 1.8f
//
#define K_ACC_FF_OUTPOST 1.2f
#define K_VEL_FF_OUTPOST 2.2f
#define YAW_J_KG_M2 0.0176f
#define B_NMS_RAD 0.0885f
//
#define MIT_PITCH_KP 1.5
#define MIT_PITCH_KV 0.3
#define FOLD_MOTOR_MIT_KP 1.5
#define FOLD_MOTOR_MIT_KV 0.3
//
#define PITCH_LIMIT(TAR_PITCH)\
{\
	if(TAR_PITCH<PITCH_POS_LIMIT_MIN)\
	{\
		TAR_PITCH=PITCH_POS_LIMIT_MIN;\
	}\
	else if(TAR_PITCH>PITCH_POS_LIMIT_MAX)\
	{\
		TAR_PITCH=PITCH_POS_LIMIT_MAX;\
	}\
}
typedef struct
{
	float yaw_fold_tar_INS;
	float yaw_fold_measure_Yaw;

}gimbal_fold_t;
typedef enum
{
	NO_TURN=0,
	RESERSE_TURN=-1,
	ROTATION_TURN=1
}cruise_dir_t;
typedef struct
{
	float yaw_cruise_tar_INS;
	float pitch_cruise_tar_INS;
	//小yaw相对于大yaw增量累加
	float yaw_plus_ins;
	//
	float pitch_increase_ins;
	//小yaw相对于大yaw的增量
	float yaw_increase_ins;

	float big_yaw_base_speed;
	//巡航方向 1，0，-1
	int8_t  YAW_CRUISE_DIRECTION;
	int8_t PITCH_CRUISE_DIRECTION;
}gimbal_cruise_t;
typedef enum
{
	//掉自瞄
	VISION_LOST=0,
	//未索敌
	ENEMY_LOST=1,
	//主相机索敌
	ENEMY_FRONT=2,
	//两个感知相机索敌
	ENEMY_BACK=3,
	// ENEMY_LEFT=3,
	// ENEMY_RIGHT=4,
}VISION_STATE_T;
typedef enum
{
	LEFT=0,
	RIGHT=1,
	NONE_DIR=2
}back_dir_t;
typedef struct
{
	VISION_STATE_T VISION_STATE;
	VISION_STATE_T 	LAST_TIME_VISIOIN_STATE;
	float vision_tar_yaw;
	float vision_taw_pitch;
	//
	float vision_measure_yaw;
	float vision_mrasure_pitch;
	float back_record_ins;
	//
	uint32_t front_camera_lost_cnt;
	//记录丢失目标的时刻
	uint32_t front_camera_lost_enemy_time;
	back_dir_t 	BACK_DIR;
	//
	bool if_back_appear;
	bool if_execute_backing;
	bool front_if_lost_enemy;
	bool last_time_front_if_lost_enemy;
	float vision_back_tar_yaw;
	// float vision_dt;
	// float vision_last_cnt;

}gimbal_vision_t;
typedef struct
{
	//
	float p_set;
	float v_set;
	//
	float K_P;
	float K_V;
	float Torque_Set;
}DM_Motor_Tx_Data;
typedef struct
{
	//小yaw是否使能
	bool small_yaw_if_enable;
	small_yaw_state_t small_yaw_state;
	//
	float tar_pitch;
	float tar_yaw;
	float now_yaw_val;
	float measure_pitch;
	float measure_yaw;
	//
	float yaw_set_current;
	//
	DM_Motor_Tx_Data Pitch_motor;
	DM_Motor_Tx_Data Fold_motor;
	//
	gimbal_fold_t gimbal_fold;
	//
	gimbal_cruise_t gimbal_cruise;
	gimbal_vision_t gimbal_vision;

}Small_Yaw_t;
//
typedef struct
{
	//视觉原始数据
	float vision_raw_tar_data_in_angle;
	float vision_raw_tar_data_in_rad;
	float vision_raw_target_add_in_angle;
	float vision_raw_target_add_in_rad;

	float vision_tar_now_yaw_rad; //1
	float vision_tar_now_yaw_angle; //1

	float vision_tar_last_yaw;   //2

	float vision_tar_previous_yaw;  //3
	float yaw_diff;
	float vision_tar_vel_yaw_now;
	float vision_tar_vel_yaw_last;

	float  vision_tar_accel_w_now;

	float temp_yaw_delta;
	uint32_t time_cnt;
	double run_cycle_period;
}yaw_get_reference_t;
typedef   struct

{
	/* data */
	float  measure_yaw_angle;
	float measure_yaw_rad;
	float measure_yaw_vel_rad_s;
	float  measure_torque;
}get_measure_data_t;
extern void Get_LQR_Control_data(YawAutoLqrEsoFeedback_t *feed_back,YawAutoLqrEsoReference_t *reference);
extern Small_Yaw_t small_yaw;
extern void Small_Yaw_State_Updata(Small_Yaw_t * small_yaw);
extern void Vision_Get_Measure(get_measure_data_t * measure_data);
extern void Vision_tar_updata(yaw_get_reference_t *get_ref);
//电机使能失能函数
extern void Auto_Aim_Init(void);
extern void Vision_Data_Reset(gimbal_vision_t *vision_data);
extern void Small_Yaw_Disable(Small_Yaw_t * small_yaw_disable);
extern void Sent_Motor_Message(void);
//
extern void small_yaw_unfolding_cal(Small_Yaw_t * small_yaw_unfolding);
extern void Small_Yaw_Fold_Motor_Cal(Small_Yaw_t * small_yaw_folding);
extern void small_yaw_unfolding_cal(Small_Yaw_t * small_yaw_unfolding);
extern void small_yaw_fold_cal(Small_Yaw_t * small_yaw_fold);
extern void Small_Yaw_Cal(Small_Yaw_t * small_yaw_run);
extern void Small_Yaw_Rc_Cal(Small_Yaw_t * small_yaw_follow);
extern void Judge_Vision_State(Small_Yaw_t * Small_Yaw_Auto);
extern void Small_Yaw_Auto_Run(Small_Yaw_t * Small_Yaw_Auto);
extern void Pitch_Cruise_Direction_Change(Small_Yaw_t * small_yaw_cruise);
extern void Yaw_Cruise_Direction_Change(Small_Yaw_t * small_yaw_cruise);
extern void Small_Yaw_Pid_Init(void);
extern void Vision_Back(Small_Yaw_t * yaw_vision_front);
extern void Vision_Front(Small_Yaw_t * yaw_vision_front);
extern void judge_Left_OR_Right(Small_Yaw_t * Small_Yaw_Auto);
extern void Small_Yaw_Lock_Cal(Small_Yaw_t * small_yaw_follow);
extern void small_yaw_init(Small_Yaw_t * small_yaw);
extern void Push_Yaw_Motor_Message_To_Quenue(Small_Yaw_t *Small_Yaw_Date);
extern void Push_DM_Motor_MIT_Message_To_Quenue(DM_Motor_Tx_Data *motor_data,Dm_Motor_measure_t *target_motor,uint8_t can_number,uint16_t motor_id);
#endif
