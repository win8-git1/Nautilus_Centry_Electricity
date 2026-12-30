#ifndef CHASSIS_CTRL_H
#define CHASSIS_CTRL_H
#include "main.h"
#include "pid_my.h"
#include "stdbool.h"
#include "Can_Receive.h"
#include "bsp_transmit.h"
#include "string.h"
#include "slope_plan.h"
#include "arm_math.h"
#define SPEED_MOTOR_INC_MAX 10
#define SPEED_MOTOR_DEC_MAX 10

#define V_X_INCREASE_RATE_MAX 0.01
#define V_X_DECREASE_RATE_MAX 0.05

#define V_Y_INCREASE_RATE_MAX 0.01
#define V_Y_DECREASE_RATE_MAX 0.05

#define V_Z_INCREASE_RATE_MAX 0.2
#define V_Z_DECREASE_RATE_MAX 0.2
#define USE_STEER_WHEEL 1
#define  QUENUE_SEND 1
#define USE_CHASSIS_SLIP_JUDGE 1
//y轴
#define AGV_RADIUS 1

//四个电机正置的时候的ecd
#define INIT_ECD_FR 7170.0f
#define INIT_ECD_FL 2349.0f
#define INIT_ECD_RL 308.0f
#define INIT_ECD_RR 5117.0f   //0
//
#define WHEEL_RADIUS 0.0525f//单位m 轮子半径
//对角线半径
#define RADIUS_CHASSIS_DIAGONAL 0.2f
//对角线直径
#define DIAMETER_CHASSIS_DIAGONAL (2.0f*RADIUS_CHASSIS_DIAGONAL)
//新车底盘是正方形，不需要考虑别的
#define RADIUS_CHASSIS_Y (RADIUS_CHASSIS_DIAGONAL*arm_cos_f32(PI/4.0f))
#define RADIUS_CHASSIS_X (RADIUS_CHASSIS_DIAGONAL*arm_cos_f32(PI/4.0f))
//原装减速箱
#define REDUCE_RATE (3591.0f/187.0f)
//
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

typedef struct
{

}Steer_Chassis_Torque_ctrl_t;
typedef enum
{
    moving=0,
    no_moving
}chassis_move_state;
typedef struct
{
    pid_alg add_speed_loop;
    float speed_ref;
    float speed_mea;
    //
    float speed_compensate;
    float out_max;
}speed_compensate_t;
typedef struct
{
    float A;
    float B;
    float x;
    float time;
}change_speed_formual;
typedef struct
{
    //轮速衰减
    float K;
    //单轮xy轴线速度
    float X_liner_vel;
    float Y_liner_vel;
    //单论轮沿线速度绝对值
    float speed_liner_vel;
    //带方向
    float wheel_liner_vel;
    //转子目标转速
    float tar_speed;
    //下发电机的电流控制值
    float speed_current;
    change_speed_formual speed_change;
}Wheel_Handle_typedf_t;
typedef struct
{
    //当前舵轮朝向和正方向的差角
    float steer_directionn;
    //正方向舵轮
    float steer_front_ecd;

	float steer_tar_ecd;
    float steer_last_tar_ecd;
    //目标角度和正方向的差角
    float steer_diff_angle;
    //目标ecd和当前ecd差值
	float steer_diff_angle_real;
	//舵向电机测量值
	float steer_measure_ecd;
	//下发电机的电流控制值
	float steer_current;
    //
    float direction;
}steer_handle_typedef_t;
typedef struct
{
	float measure_yaw_in_rad;
	float chassis_tar_yaw;
    float big_yaw_diff_angle;
    //云台坐标系下的平移速度
    float gimbal_v_x;
    float gimbal_v_y;
	//车体三轴速度
	float chassis_v_x;
	float chassis_v_y;
    //车体自转
    float chassis_z_w;
    //车体平移时的xy轴分解后的线速度
	float Z_liner_vel;
    speed_compensate_t v_x_cmp;
    speed_compensate_t v_y_cmp;
}vehicle_handle_typedef_t;

typedef struct
{
    vehicle_handle_typedef_t vehicle_handle;
    steer_handle_typedef_t steer_data[4];
    Wheel_Handle_typedf_t wheel_data[4];
	bool chassis_if_enable;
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
extern float Chassis_Speed_Compensate(speed_compensate_t *speed_comp);
#endif
