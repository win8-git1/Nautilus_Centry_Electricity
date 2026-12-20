#ifndef CHASSIS_CTRL_H
#define CHASSIS_CTRL_H
#include "main.h"
#include "pid_my.h"
#include "stdbool.h"
#include "CAN_receive.h"
#include "bsp_transmit.h"
#include "string.h"
#include "slope_plan.h"
#include "arm_math.h"
#define USE_STEER_WHEEL 1
#define  QUENUE_SEND 1
#define USE_CHASSIS_SLIP_JUDGE 1
//y轴
#define AGV_RADIUS 1
//底盘电机编号，与 SPEED_/STEER_ 宏保持同一顺序：FR, FL, RR, RL
#define AGV_FR 0
#define AGV_FL 1
#define AGV_RR 2
#define AGV_RL 3
//四个电机正置的时候的ecd
#define INIT_ECD_FR 6284.0f
#define INIT_ECD_FL 320.0f
#define INIT_ECD_RL 5126.0f
#define INIT_ECD_RR 5813.0f
//
#define WHEEL_RADIUS 0.06f
#define RADIUS_CHASSIS 0.325f
#define DIAMETER_CHASSIS 0.65f
#define REDUCE_RATE (3591.0f/187.0f)
#define MIN_PATH_IN_RAD(measure,reference) \
{ \
	if((reference-measure)>PI)\
	{ \
		measure+=2*PI;\
	}\
	else if((reference-measure)<-PI)\
	{ \
		measure-=2*PI;\
	}\
}
extern pid_alg speed_v_a[4];
extern pid_alg steer_x_v[4];
extern pid_alg steer_v_a[4];
//typedef enum
//{
//	CHASSIS_DISABLE=0,
//	//CHASSIS_LOCK=1,
//	CHASSIS_ENABLE=1
//}chassis_state_t;
typedef enum
{
    moving=0,
    no_moving
}chassis_move_state;

typedef struct
{
    float steer_directionn[4];
    float K;
	float measure_yaw_in_rad;
	float chassis_tar_yaw;
    float big_yaw_diff_angle;
	//车体三轴速度
	float chassis_v_x;
	float chassis_v_y;
    //车体自转
    float chassis_z_w;
    //车体平移时的xy轴分解后的线速度
	float Z_liner_vel;
	float X_liner_vel[4];
    //车体自转时的切向线速度

	float Y_liner_vel[4];
    float follow_mear_angle;
    float speed_liner_vel[4];
	//
	float tar_speed[4];
	float steer_tar_ecd[4];
    float steer_last_tar_ecd[4];
    float steer_front_ecd[4];
	bool chassis_if_enable;	float steer_diff_angle[4];
	float steer_diff_angle_real[4];
	//舵向电机测量值
	float steer_measure_ecd[4];
	//
	//四个电机的目标电流
	float speed_current[4];
	float steer_current[4];
    int8_t direction[4];
    float A;
    float B;
    float x;
    float time;
    float period;
    uint32_t last_cnt;
    //两种模式
    GYRO_SPEED_MODE GRYO_MODE;
    CHASSIS_MOVE_MODE_T MOVE_MODE;
}chassis_t;
#define DJI_OVER_ZERO(TAR)\
{\
    if(TAR > 8191)\
    {\
        TAR-=8191; \
    }\
    else if(TAR < 0) \
    {\
        TAR+=8191;\
    }\
}
#define DJI_MIN_PATH(TAR,FED)\
{\
    if(TAR-FED> 4096)\
    {\
        FED+=8191; \
    }\
    else if(TAR-FED<-4096) \
    {\
        FED-=8191;\
    }\
}
void Chassis_Cal(chassis_t *Chassis_speed);
chassis_move_state chassis_real_move_get();
extern chassis_t Chassis;
extern float pow_uint(float x, uint32_t n);
void Get_Steer_Angle(chassis_t *Chassis_handle);
extern slope_t chassis_speed_slope_x;
extern slope_t chassis_speed_slope_y;
extern slope_t chassis_speed_slope_w;
float Steer_angle_handle(float raw_tar_ecd,float down_edge,float up_edge);
extern void speed_calculate(chassis_t *AGV_chassis);
extern void steer_angle_calculate(chassis_t *AGV_chassis);
extern void get_chassis_message(chassis_t *Chassis_handle);
extern void chassis_set_motor_current(chassis_t *Chassis_handle);
extern void chassis_motor_init(chassis_t *AGV_chassis);
extern void chassis_vel_solve(chassis_t * Chassis_handle);
extern void chassis_motor_disable(void);
extern float LowPass_SetSteer(float old,float In);
extern void Chassis_Sent_Motor_Message(void);
#endif
