#ifndef POWER_CONTROL_H
#define POWER_CONTROL_H
#include "main.h"
#include "Can_Receive.h"
#include "SuperCAP.h"

#define MOTOR_3508_KT 5.0323e-07f  //3508扭矩平方系数
#define MOTOR_3508_KV 2.0854e-07f //3508转速平方系数
#define MOTOR_3508_KP 1.99688994e-6f
#define MOTOR_3508_CONSTANT 0.72f

#define MOTOR_6020_KT  3.0609e-07f //6020扭矩平方系数
#define MOTOR_6020_KV 8.9596e-07f  //6020转速平方系数
#define MOTOR_6020_KP 1.42074e-6f
#define MOTOR_6020_CONSTANT 0.69f

 #define motor_3508_kw 2.0854e-07f
 #define motor_3508_ki 5.0323e-07f

 //#define motor_3508_kw 6.1485e-07
 //#define motor_3508_ki 2.2471e-07
 #define motor_3508_kp 1.99688994e-6f
 #define motor_3508_constant 0.72f


 #define motor_6020_kw   8.9596e-07
 #define motor_6020_ki  3.0609e-07
 #define motor_6020_kp 1.42074e-6f
 #define motor_6020_constant 0.69

#define AGV_CHASSIS_POWER_MAX_LIMIT 100

typedef struct
{
	float chassis_up_limit; //底盘功率上限
	uint16_t chassis_buffer_energy;   //当前底盘缓冲能量
	float Chassis_available_power_no_cuper_cap;
	float Chassis_available_power;   //底盘总可用功率
	//
	float Steer_Power_available;  //四个舵向电机可用能量
	float Speed_Power_available;  //四个轮向电机可用能量
	//
	float current_speed_power_consumption;  //当前轮向电机功率消耗
	float speed_motor_consumption[4];
	float speed_motor_corrected_power[4]; //轮向电机功率修正值
	float Speed_Power_Scale;  //轮向电机功率修正比例
    //
	float steer_motor_consumption[4];
	float steer_motor_corrected_power[4]; //舵向电机功率修正值
	float current_steer_power_consumption;  //当前舵向电机功率消耗
	float Steer_Power_Scale;  //舵向电机功率修正比例
	//求根公式参数，知道每个轮子分配的功率后，定速度，解出电流
	float b;
	float c;
	float a;
	float delta_speed;
	float delta_steer;
}chassis_power_limit_t;
#define POWER_40_W    40
#define POWER_45_W    45
#define POWER_50_W    50
#define POWER_60_W    60
#define POWER_70_W    70
#define POWER_80_W    80
#define POWER_100_W   100
#define POWER_120_W   120

#define power40_wzspeed 2200
#define power45_wzspeed 2400
#define power50_wzspeed 2700
#define power55_wzspeed 2900
#define power60_wzspeed 3200
#define power65_wzspeed 3500
#define power70_wzspeed 3900
#define power75_wzspeed 4100
#define power80_wzspeed 4350
#define power85_wzspeed 4650
#define power90_wzspeed 4850
#define power95_wzspeed 5150
#define power100_wzspeed 5150
#define power105_wzspeed 5300
#define power110_wzspeed 5600
#define power120_wzspeed 5800
extern chassis_power_limit_t Chassis_power_limit;
void Chassis_Power_Limit(chassis_power_limit_t *Power);
void Chassis_Power_Control_init(chassis_power_limit_t * Power_init);
void chassis_power_limit_set(void);
#endif
