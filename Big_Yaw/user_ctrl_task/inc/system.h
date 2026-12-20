#ifndef SYSTEM_H
#define SYSTEM_H

#include "main.h"
#include "stdbool.h"
#define CHASSIS_ENABLE  1
#define BIG_YAW_EN 1
#define BMI_MINIUM_PATH(measure,reference) \
{\
	if((reference-measure)>180.0f)\
	{  \
		measure+=360.0f;   \
	}\
	else if((reference-measure) < -180.0f)  \
	{\
		measure-=360.0f;   \
	}\
}

#define INS_OVER_ZERO(reference) \
{\
	if(reference >180.0f)\
	{  \
		reference-=360.0f;   \
	}\
	else if(reference< -180.0f)  \
	{\
		reference+=360.0f;   \
	}\
}
/*
机械图上
*/
/*以下为遥控器和AGV模式切换相关变量*/
//控制方式切换标志位
extern bool mode_switch_flag;
typedef enum
{
	CHASSIS_DISABLE=0,
	CHASSIS_LOCK=1,
	CHASSIS_ALLOW_SPEED_IN=2,
	CHASSIS_FIT_GIMBAL=3
}CHASSIS_AUTO_JUDGE_T;
//两种控制模式
typedef enum
{
    RC_CTRL=0,
    PC_AGV=1
}AGV_CTRL_MODE;
/*以下为底盘相关变量*/
//小陀螺・
typedef enum
{
    NO_GYRO=0,
	FOLLOW_GYRO=1,
    LOW_SPEED_GYRO=2,
    MID_SPEED_GYRO=3,
    HEIGH_SPEED_GYRO=4,
    CHANGE_SPEED_GYRO=5,
	NAV_CONTROLED_GRYO=6,
	RC_CONTROLRD_GRYO=7
}GYRO_SPEED_MODE;

typedef enum
{
    NO_MOVE=0,//不动
    NORMAL_MOVE=1,//正常遥控器控制
    NAVIGATE_MOVE=2//导航控制运动
}CHASSIS_MOVE_MODE_T;
typedef struct
{
    //大yaw系下的速度
    float AGV_set_v_x;
    float AGV_set_v_y;
    //小陀螺模式切换
    GYRO_SPEED_MODE GYRO_MODE;
	bool if_need_follow;
    //底盘移动模式切换
    CHASSIS_MOVE_MODE_T chassis_move_mode;
    //底盘自动化
    CHASSIS_AUTO_JUDGE_T CHASSIS_AUTO_STATE;
}AGV_Chassis_t;
/*********以下为折叠云台的相关状态***********/
//执行切换命令时
typedef enum
{
    //折叠云台展开
    SMALL_YAW_UNFOLDING=0,
    SMALL_YAW_UNFOLD_COMPLETELY=1,
    //折叠云台收起
    SMALL_YAW_OFF_MID_POS=2,
    SMALL_YAW_IN_MID_POS=3,
    SMALL_YAW_FOLDING=4,
    SMALL_YAW_FOLD_COMPLETELY=5
}folding_unfolding_stste_t;
//折叠云台状态切换
typedef enum
{
    //当前云台展开
    UNFOLD=0,
    //当前云台收起
    FOLD=1,
    //当前小yaw执行折叠命令
    FOLDING=2,
    //小yaw执行展开任务
    UNFOLDING=3
}fold_gimbal_state_t;
typedef enum
{
	SMALL_YAW_DISABLE=0,//小yaw失能
	SMALL_YAW_AUTO=1,//
	SMALL_YAW_RC=2,
	SMALL_YAW_FOLD=3,
    SMALL_YAW_LOCK=4
}small_yaw_state_t;
//大yaw模式切换
typedef enum
{
    BIG_YAW_DISABLE=0,
	BIG_YAW_CRUISE=1,
	BIG_YAW_FOLLOW_SMALL_YAW=2,
	BIG_YAW_RC=3,//折叠模式遥控器控制
    BIG_YAW_NAVIGATE=4,//导航大yaw赋值
	BIG_YAW_BACK_CENTER=5,
    BIG_YAW_LOCK_POS  //折叠
}BIG_YAW_AGV_STATE_T;
typedef struct
{
	BIG_YAW_AGV_STATE_T BIG_YAW_AGV_STATE;
	float big_yaw_val_set;
}big_yaw_handle_typedef;
//
typedef enum
{
    SHOOT_ENABLE=0,
    SHOOT_DISABLE=1
}SHOOT_STATE_T;
typedef enum
{
    TRIGGER_RC=0,
    TRIGGER_DISABLE=1,
    TRIGGER_VISION=2
}TRIGGER_STATE_T;
typedef struct
{
    TRIGGER_STATE_T TRIG_MODE;
    SHOOT_STATE_T SHOOT_STATE;
}Shoot_Handle_Typedef;
/*AG各区块状态总控11*/
typedef struct
{
	//总控制模式
    bool system_if_cut_power;
    AGV_CTRL_MODE AGV_mode_switch;
	//底盘状态
    AGV_Chassis_t AGV_Chassis;
	//小yaw传过来的折叠过程状态
	folding_unfolding_stste_t folding_unfolding_stste;
    //小yaw传过来的折叠云台状态
    fold_gimbal_state_t fold_gimbal_state;
	small_yaw_state_t small_yaw_stste;
    //大yaw状态机处理结构体
    big_yaw_handle_typedef big_yaw_handle;
    Shoot_Handle_Typedef Shoot_Handle;
}AGV_centery_system;
extern void system_init(AGV_centery_system * system_init);
extern void system_reset(AGV_centery_system * system_reset);
extern void AGV_Task_Schedul(AGV_centery_system *chassis);
extern void AGV_mode_choose(AGV_centery_system * chassis);
extern void AGV_State_Choose(AGV_centery_system * AGV_mode);
extern void Chassis_RC_State_Choose(AGV_centery_system * Chassis_RC);
extern void Chassis_set_speed(AGV_centery_system *chassis);
extern void Big_Yaw_RC_State_Choose(AGV_centery_system * Big_Yaw_State_Choose);
extern void Big_Yaw_Ctrl_Schedual(AGV_centery_system * Big_Yaw_Schedual);
extern void AGV_RC_Shoot_mode_Choose(AGV_centery_system * Shoot_State_Choose);
extern void Small_Yaw_RC_State_Choose(AGV_centery_system * Small_Yaw_State_Choose);
extern void Small_Yaw_PC_State_Choose(AGV_centery_system *Small_Yaw_State_Choose_PC);
extern void Chassis_PC_State_Choose(AGV_centery_system * Chassis_speed);
extern void Big_Yaw_PC_State_Choose(AGV_centery_system * Big_Yaw_State_Choose);
extern void AGV_PC_Shoot_mode_Choose(AGV_centery_system * Shoot_State_Choose);
extern void Chassis_Auto_Judge(CHASSIS_AUTO_JUDGE_T *CHASSIS_AUTO_STATE);
extern AGV_centery_system AGV_system;
#endif
