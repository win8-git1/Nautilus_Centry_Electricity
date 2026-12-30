#ifndef BIG_YAW_H
#define BIG_YAW_H
#include "main.h"
#include "stdbool.h"
#define BIG_YAW_FOLD_POS  -1.2193f //折叠对槽时的编码
#define BIG_YAW_FRONT_POS -1.2193f
#include "system.h"
#include "Can_Receive.h"
#define BIG_YAW_CRUISE_SPEED 0.02f
//#define BIG_YAW_CRUISE_SPEED 0.0f

#define BIG_YAW_CRUISE_SPEED_ANT -0.01f
#define BIG_YAW_LEFT_LIMIT 30
#define BIG_YAW_RIGHT_LIMIT -30
#define BIG_YAW_DEAD_ANGLE 35
#define BIG_YAW_ENABLE_DIFF 5
//本来想用MIT模式给定位置来实现大yaw的锁死，
//但由于大yaw不能有限位，mit位置控制没有最短路径，这里用pid控制
#define BIG_YAW_K_V 0.0f
#define BIG_YAW_K_P 0.0f
typedef struct
{
	bool if_need_back;
	float back_record_angle;
	uint32_t back_time;
	uint32_t back_cnt;

}Back_Center_handle_t;
typedef struct
{
	uint8_t if_enter;
	uint32_t task_run_seq;
}system_debug_test;
typedef struct
{
	//
	float p_set;
	float v_set;
	//
	float K_P;
	float K_V;
	float Torque_Set;
}DM_Motor_Tx_Data_t;
typedef struct
{
    float big_yaw_tar_ins;
	//巡航目标
    float curise_tar_ins;
	//遥控器
    float big_yaw_ins_rc;
	//跟随
    float follow_tar_ins;
	//导航目标yaw
    float nav_tar_ins;
	//

    float lock_record_angle;
    //
    float big_yaw_Measure;
	float big_yaw_nav_measure;
	float big_yaw_rc_measure;
	//
	DM_Motor_Tx_Data_t Yaw_Motor_Tx_Message;
    //BIG_YAW_STATE_T BIG_YAW_STATE;
    //大yaw控制模式
	BIG_YAW_AGV_STATE_T BIG_YAW_AGV_STATE;
	Back_Center_handle_t back_center;
    bool big_yaw_if_enable;
	system_debug_test System_Debug;
	bool If_DBUS_TOE_ERROR;
} Big_Yaw_typedef_handle_t;
extern void End_Follow(Big_Yaw_typedef_handle_t * follow_cal);
extern void Big_Yaw_run(Big_Yaw_typedef_handle_t *Big_Yaw_Task);
extern void Big_Yaw_Disable_Cal(Big_Yaw_typedef_handle_t *Big_Yaw_AGV);
extern void BIG_Yaw_Nav(Big_Yaw_typedef_handle_t *Big_Yaw_Task);
extern void Big_Yaw_Follow_Small_Yaw(Big_Yaw_typedef_handle_t *Big_Yaw_Task);
extern void Big_Yaw_RC(Big_Yaw_typedef_handle_t *big_yaw_rc);
extern void Big_Yaw_Cruise(Big_Yaw_typedef_handle_t *big_yaw_cruise);
extern void Big_Yaw_LOCK(Big_Yaw_typedef_handle_t *big_yaw_rc);
extern void Big_Yaw_Init(Big_Yaw_typedef_handle_t *init_big_yaw);
extern Big_Yaw_typedef_handle_t big_yaw_typedef_handle;
extern void Big_Yaw_Pid_Init(void);
void Big_Yaw_Back_Center(Big_Yaw_typedef_handle_t * follow_cal);
void Big_Yaw_Mesage_Push_To_Queue(Big_Yaw_typedef_handle_t *Big_Yaw_Handle);
void Big_Yaw_Lock_Pos(Big_Yaw_typedef_handle_t *Big_Yaw_AGV);
extern void Motor_Tx_Message_Reset(DM_Motor_Tx_Data_t *Motor_Tx_Disable);
#endif
