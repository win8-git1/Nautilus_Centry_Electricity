#ifndef SHOOT_H
#define SHOOT_H
#include "main.h"
#include "pid_my.h"
#include "bsp_transmit.h"
#include "slope_plan.h"
#define THREE_FRICTIONN 1
#define MAX_BULLET_SPEED 23.7
#define MIN_BULLET_SPEED 22.0
#define FRICTION_MAX_INC_VAL 80
#define FRIVTION_MAX_DEC_VAL 25
//弹速校准递增递减速度
#define BULLET_CAL_INC_VAL 25
#define BULLET_CAL_DEC_VAL 60
#define SHOOT_BASE_SPEED 6600
typedef struct
{
    float cooling_temper;
	float max_temp;
	float now_temp;
	 //温度校准
    float shoot_temper_cal_speed;
}speed_temp_cal_t;
//弹速校准
typedef struct
{
    //最大，最小速度
    float min_speed;
    float max_speed;

    float bullet_speed_cal;
    //递增和递减速度，初始化时赋值

    float Inc_vel;
    float Dec_vel;
    uint8_t speed_low_cnt;
}bullet_speed_cal_t;
typedef struct
{
    //两个摩擦轮斜坡规划
    slope_t slope_friction;
    //slope_t slope_friction_right;
    //
    SHOOT_STATE_T SHOOT_STATE;
    //最终目标转速
    float shoot_tar_speed;
    //斜坡规划后转速
    float real_time_tar_speed;
    speed_temp_cal_t speed_temp_cal;
    //弹速校准
    bullet_speed_cal_t bullet_speed_calibration;
    //弹速校准

    float bullet_speed;
	uint16_t shoot_number;
	uint16_t last_time_shoot_number;
    //
    float friction_left_set_current;
    float friction_right_set_current;
    float friction_down_set_current;
}shoot_handle_typedef;
extern shoot_handle_typedef shoot_handle;
extern void Shoot_PID_Init(void);
extern void Shoot_Init(shoot_handle_typedef *shoot_init);
extern float Temp_Cal(speed_temp_cal_t *shoot_cal);
extern float Bullet_Speed_Cal(bullet_speed_cal_t *shoot_cal);
extern void Shoot_Cal(shoot_handle_typedef *shoot_cal);
extern void Shooot_State_up_Data(shoot_handle_typedef *shoot_state);
extern void Temp_Cal_Init(speed_temp_cal_t *temp_cal);
extern void Bullet_Speed_init(bullet_speed_cal_t *speed_init,float inc,float dec,float max_S,float min_S);
extern void Shoot_Mechine_Send_Current(void);
#endif
