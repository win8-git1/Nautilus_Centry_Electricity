/*
 * @Author: 赵立祥
 * @Date: 2026-11-10 17:54:51
 * @LastEditors: zlaolixiang 1637938206@qq.com
 * @LastEditTime: 2026-12-28 17:09:34
 * @Telephone: 13356347292
 * @QQ: 1637938206
 * @Description: Do not edit
 */
#ifndef SYSTEM_DATA_UPDATA_H
#define SYSTEM_DATA_UPDATA_H
#include "main.h"
#include  "stdbool.h"
#include "chassis_odom.h"


#define CHASSIS_ODOM_STEER_SPEED_PENALTY 0.005f   // 舵速降权系数，舵转动时属于转向瞬态，软降权不硬剔除
#define CHASSIS_ODOM_STEER_ERR_PENALTY 0.02f      // 舵角跟踪滞后降权系数
//XY轴安装偏移，暂定2.5cm
#define IMU_MECHINE_OFFEST_X 0.0025
#define IMU_MECHINE_OFFEST_Y 0.0025
//底盘轮速计直接观测值
typedef struct
{
	float steer_angle_err_in_ecd[4];
	float steer_angle_err_in_angle[4];
	float steer_angle_speed[4];
	//底盘舵向差角
	float chassis_sterr_diff_angle[4];
	float chassis_steer_diff_angle_in_rad[4];
	//舵向电机初始正方向编码器值
	float steer_init_ecd[4];
	//底盘轮向电机转子转速
	int16_t chassis_motor_speed_rpm[4];
	//底盘轮向电机线速度
	float chassis_wheel_liner_speed_in_ms[4];
	//底盘相对大yaw的转速
	float chassis_relative_w;
	//底盘相对地面的绝对转速
	float chassis_abs_w;
	//陀螺仪原始数据
	float big_yaw_accel_x_raw;
	float big_yaw_accel_y_raw;
	float big_yaw_w_raw;
	//xy轴向心加速度
	float accel_centr_x;
	float accel_centr_y;
	//
	float big_yaw_w_filtered;
	//经过坐标系转换去除重力后的实际加速度
	float big_yaw_accel_except_gravity_x;
	float big_yaw_accel_except_gravity_y;
	//弧度制差角
	float big_yaw_diff_angle_in_rad;
	//
	float run_period;
	uint32_t last_cnt;

}measure_direction_t;
typedef struct
{
	float raw_chassis_v_x;
	float raw_chassis_v_y;
	float raw_gimbal_v_x;
	float raw_gimbal_v_y;
	//轮速算出来的底盘自转速度
	float raw_chassis_w_by_wheel;
	//========== 轮速里程计 + IMU 融合后的速度 ==========
	//融合后的速度（底盘坐标系）
	float fused_chassis_v_x;
	float fused_chassis_v_y;
	//融合后的底盘自转角速度（底盘坐标系，陀螺+轮速融合，rad/s）
	float fused_chassis_rotate_w;
	//融合后的速度（yaw坐标系）
	float fused_gimbal_v_x;
	float fused_gimbal_v_y;
	//扣除重力后的车体加速度（底盘坐标系，已低通）
	float imu_accel_chassis_x;
	float imu_accel_chassis_y;
	//========== 打滑检测 ==========
	bool  chassis_slip;         //整车打滑：轮速不可信，速度改用IMU
	bool  wheel_slip[4];        //单轮打滑标志
	float slip_ratio;           //0~1 打滑程度（调试用）
}mear_data_ultimate_t;
//获取底盘实际速度
typedef struct
{
	//未经处理的原始数据
	measure_direction_t mea_raw_data;
	//轮速里程计内部状态（速度估计、打滑标志）
	chassis_odom_t odom;
	//最终数据
	mear_data_ultimate_t ultimate_date;
}chassis_speed_get_t;

typedef struct
{
	/* data */
	//小yaw原始编码器值（来自板间通信）
	int16_t temp_yaw_ecd;
	//得到小yaw与大yaw的差角，单位为度
	float small_yaw_diff_angle;
    //小yaw在大yaw坐标系下的值
    float small_yaw_val_in_big_yaw_system;
    float small_yaw_total_val_in_big_yaw_system;
    int16_t small_yaw_front_ecd;
	//
	float big_yaw_fold_pos;
	//
	float big_yaw_pos;
	float big_yaw_diff_rad;
	float big_yaw_diff_angle;
}small_yaw_angle_t;
//视觉/导航目标yaw参考（目标角、角速度、角加速度）
typedef struct
{
	float vision_tar_now_yaw_rad; //1
		float vision_tar_now_yaw_angle; //1

	float vision_tar_last_yaw;   //2
	float vision_tar_previous_yaw;  //3

	float vision_tar_vel_yaw_now;
	float vision_tar_vel_yaw_last;

	float  vision_tar_accel_w_now;

	float temp_yaw_delta;
	uint32_t time_cnt;
	double run_cycle_period;
}yaw_get_reference_t;
typedef struct
{
	//灯珠颜色值
	uint8_t ws2812_red_number;
	uint8_t ws2812_green_number;
	uint8_t ws2812_blue_number;
	int8_t red_dir;
		int8_t green_dir;

}ws2812_data_t;
typedef enum
{
	COM_NORMAL=0,
	DBUS_OFF_LINE=1,
	NAV_OFF_LINE_LINE=2,
	MOTOR_OFF_LINE=3,
	BOARD_TO_BOARD_OFF_LINE=4,
}COMMUNICATION_STATE_t;

typedef struct
{
	ws2812_data_t led_color;
	bool if_dbus_off_line;
	bool if_board_to_board_off_line;
	bool if_motor_off_line;
	bool if_nav_off_line;
	COMMUNICATION_STATE_t comm_unication_state;
}warn_data_t;

typedef struct
{
	float diff_angle;
	bool if_chassis_back;
	bool if_chassis_still;//判断底盘是否静止
	uint32_t back_time;
	uint32_t back_cnt;
}chassis_angle_judge;
float Odom_Wheel_Weight(float steer_speed,float err_angle);
void User_Key_Call_Bcak();
void Update_Can_Queue_Debug(void);
extern void chassis_Detect(chassis_angle_judge * angle_judge);
extern void Big_Yaw_LED_Waring(warn_data_t *warninng);
void Chassis_Speed_Init(chassis_speed_get_t *ord_init);
extern void Chassis_Speed_Up_Data(chassis_speed_get_t *chassis_speed);
extern small_yaw_angle_t small_yaw_angle;
extern void Get_Small_Yaw_Base_Angle(small_yaw_angle_t *Small_Yaw_Base_Angle);
extern chassis_speed_get_t chassis_speed_get;
extern chassis_angle_judge angle_judge;
extern void Get_Chassis_Measure_data(measure_direction_t *mea_raw_data);
extern void Wait_Ins_Task_Init(void);
extern void Power_Enable(void);
extern float my_fabsf(float x);
#endif
