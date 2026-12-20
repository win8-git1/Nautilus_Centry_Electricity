#ifndef TRIGGER_H
#define TRIGGER_H
#include "main.h"
#include "pid_my.h"
#include "bsp_dwt.h"
#include "bsp_can.h"
#include "CAN_receive.h"
#include "stdbool.h"
#define MAX_HEAT_REMAIN_VAL 40
//#include "small_yaw_ctrl.h"

#define SINGAL_MAX_TIME 3000
/******拨弹盘相关的参数******/
#define trig_1rps_speed 2160.0f  //一秒转一圈的速度

#define trig_num 8.0f  // 拨盘格数
#define trig_1fps_speed (trig_1rps_speed/trig_num)
//#define trig_motor_power_limit 35
#define VISIONN_SHOOT_BY_ELECTRICITY 1

//一秒转   发
#define con_freq_22 22
#define con_freq_20 20
#define con_freq_18 18
#define con_freq_10 10
#define con_freq_15 15
#define con_freq_12 12
#define con_freq_1   1
#define con_freq_5   5

#define trig_max_power         400
#define trig_outpost_power_limit 80
#define trig_normol_power_limit 80
//typedef
//bool friction_wheel_enable=false;
#define trig_max_power         400
#define trig_outpost_power_limit 80
//预留热量
#define trig_10_power_limit 60
#define trig_30_power_limit 50
#define trig_60_power_limit 50
#define trig_90_power_limit 50
typedef struct
{
	//是否允许发弹
	bool if_vision_allow_fire;
	float now_diff_angle;
}fire_control_t;
typedef enum
{
	TRIGGER_RC_CTRL=0,
	TRIGGER_PC_CTRL=1
}trigger_ctrl_mode_t;
//
typedef enum
{
	TRIGGER_IDLE=0,
	SINGAL_MODE=1,
	RAPID_MODE=2,
}trigger_mode_t;
typedef enum
{
	//卡弹
	TRIGGER_JAM=0,
	//正常
	TRIGGER_FREE=1
}TRIG_ERR_STATE_T;
typedef enum
{
	SHOOT_DAFU=1,
	SHOOT_ARMER=0
}vision_mode_t;

typedef struct
{
	TRIG_ERR_STATE_T TRIG_ERR_STATE;
	bool if_jam;
	bool if_back_over;
}trigger_back_t;
//
typedef struct
{
	float rapid_tar_speed;
	uint8_t shoot_freq;
	uint32_t trigger_rapid_cnt;
}Rapid_Mode_t;
typedef struct
{
	/* data */
	int32_t singal_tar_ecd;
	int32_t singal_record_ecd;//
	uint32_t singal_time;
	uint32_t singal_cnt;
}Singal_mode_t;
typedef struct
{
    int32_t  idle_record_ecd;
	int32_t idle_tar_ecd;
}idle_mode_t;
typedef struct
{
	vision_mode_t VISION_MODE;
	trigger_mode_t PREVIOUS_TRIGGER_MODE;
	bool if_shoot_allow;
	trigger_mode_t TRIGGER_STATE;
	trigger_mode_t LAST_TRIGGER_STATE;
	Singal_mode_t singal_mode;
	Rapid_Mode_t rapid_mode;
	idle_mode_t idle_mode;
	int32_t back_ecd;
	int32_t  back_record_ecd;//反拨记录的ecd
	fire_control_t fire_ctrl;
	//
	float current_send;
	uint32_t trigger_total_cnt;
	//热量余量，根据不同冷却给不同余量
	uint16_t shoot_remain_limit;
}trigger_t;
typedef struct
{
	/* data */
	float fff;
}Heat_Control_t;

extern int singal_time_cnt;
extern trigger_t  Trigger_s;
extern int16_t JAM_CNT;
extern void idle_handle(trigger_t *Trigger_S);
void trigger_state_judge(trigger_t *Trigger_S);
void trigger_calculate(trigger_t *Trigger_S);
//
void singal_to_idle(trigger_t *Trigger_S);
void triggr_init(trigger_t *Trigger_S);
void Vision_Fire_Control(fire_control_t * fire_control);
void rapid_calculate(trigger_t *Trigger_S);
void singal_calculate(trigger_t *Trigger_S);
void Heat_Control(trigger_t *Trigger_S);
void back_calculate(trigger_t *Trigger_S);
void Heat_Control(trigger_t *Trigger_S);
void Trigger_RC_State_Choose(trigger_t *RC_Choose);
extern void Trigger_Vision_State_Choose(trigger_t *Vision_Choose);
#endif
