#ifndef SYSTEM_H
#define SYSTEM_H
#include "main.h"
#include "stdbool.h"
#include "trigger.h"
//折叠电机
#define UNFOLD_ANGLE -1.5159f
#define FOLD_ANGLE -0.8159f
//pitch轴电机折叠时应处于的位置
#define PITCH_FOLD_POS_VAL 1.1
//pitch轴电机和yaw轴垂直时电机的编码器值
#define PITCH_VERTICAL_POS_VAL 0
//
#define YAW_FRONT_ECD 2093
#define JAM_TORQUE 5
#define JAM_VEL_LIMIT 10
#define JAM_OVER_TIME_LIMIT 5000
//
#define CAR_FIRE_CONTROL_YAW 0.4
#define CAR_FIRE_CONTROL_PITCH 0.6

#define OUTPOST_FIRE_CONTROL_YAW 1
#define OUTPOST_FIRE_CONTROL_PITCH  1

#define JAM_SPEED_LIMIT 20
#define JAM_CURRENT 7700
//
//
#define K_THEAT_GAIN_CAR 30.0f;  // 打车角度反馈增益
#define K_OMEGA_GAIN_CAR 1.20824629f;     //打车角速度反馈增益

#define K_THEAT_GAIN_OUTPOST 30.0f;  // 打前哨角度反馈增益
#define K_OMEGA_GAIN_OUTPOST 1.24730946f;     //打车角速度反馈增益
#define K_ACC_FF_CAR 1.0f
#define K_VEL_FF_CAR 1.8f
//
#define K_ACC_FF_OUTPOST 1.2f
#define K_VEL_FF_OUTPOST 2.2f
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
	NOW_FOLD=0,
	NOW_TEMP_STATE=1,
	NOW_UNFOLD=2
}REAL_TIME_FOLD_STATE_T;
typedef enum
{
	TARGET_FOLD_ANGLE=0,
	TARGET_UNFOLD_ANGLE=1
}REAL_TIME_FOLD_TARGET_T;
typedef struct
{
	//实时检测当前是否展开，只要不到位就是折叠
	REAL_TIME_FOLD_STATE_T  REAL_TIME_STATE;
	//
	REAL_TIME_FOLD_TARGET_T REAL_TIME_TARGET;
	//云台折叠状态
	fold_gimbal_state_t  FOLD_STATE;
    fold_gimbal_state_t  LAST_FOLD_STATE;
    //记录执行折叠的时间戳
    uint32_t folding_time;
    //折叠执行时长
    uint32_t folding_cnt;
    //堵转的时刻
    uint32_t JAM_TIME;
    //堵转计时
    uint32_t JAM_CNT;
	//折叠失败，重新折叠
	bool if_reset_folding;
    bool if_reset_over;
	//防止多次折叠失败
	uint8_t fold_time;
	bool yaw_if_back_mid;
	bool real_time_yaw_if_back_center;
    bool pitch_if_horizon;
	bool pitch_if_fold;
	bool chassis_if_back_center;
}fold_gimbal_t;

typedef struct
{
	/* data */
	//处理yaw编码器值，避免过零现象发生
	int16_t temp_yaw_ecd;
	//得到小yaw和大yaw的相对角度，以折叠时的ecd为正方向
	float small_yaw_diff_angle;
    //小yaw坐标系下的大yaw
    float big_yaw_val_in_small_yaw_system;
    int16_t small_yaw_front_ecd;
}Small_yaw_angle_t;
typedef struct
{
	float yaw_tar_angle_now;
	float yaw_tar_angle_last;
}vision_reference_t;
typedef struct
{
	//计算所需要的数据
	float last_yaw_gryo;
	uint32_t time_record;
	float  dt;
	//观测数据
	float gryo_yaw;
	float angel_yaw;
	float accel_yaw;
	float torque_yaw;
	//要进行拟合的参数
	float J_ma;
	float B_damp;
	float disturb;
}fitting_data_t;
typedef struct
{
	//三原色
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
	bool if_board_to_board_off_line;
	bool if_motor_off_line;
	bool if_external_imu_offline;
	bool if_vision_off_line;
	COMMUNICATION_STATE_t comm_unication_state;
}Warning_data_t;
//卡弹检测
typedef struct
{
	uint32_t JAM_TIME;
    uint32_t JAM_CNT;
	bool  if_need_back;
	//记录执行卡弹时刻
	uint32_t jaming_time;
    //记录执行卡弹时间
	uint32_t jaming_cnt;
}trigger_detect_t;

extern void Judge_If_Jam(trigger_detect_t * trigger_det);
extern void Trigger_Jam_Detect(trigger_detect_t * trigger_det);
extern void Trigger_Data_Updata(trigger_t *Trigger_S);
extern fire_control_t fire_control;
extern fold_gimbal_t FOLD_GIMBAL_STATE;
extern Small_yaw_angle_t Small_Yaw_Base_Angle;
extern trigger_detect_t trigger_detect;
extern void Small_Yaw_LED_Waring(Warning_data_t *warninng);
extern void Fold_Detect(fold_gimbal_t * fold_state);
extern void Unfold_Detect(fold_gimbal_t * fold_state);
extern void Disable_Gimbal_Detect(fold_gimbal_t * fold_state);
extern void Small_Yaw_State_Detect(fold_gimbal_t * fold_state);
extern void Get_Small_Yaw_Base_Angle(Small_yaw_angle_t *Small_Yaw_Base_Angle);
extern void Reset_Over_Detect(fold_gimbal_t * fold_state);
extern void Folding_Over_Time_Detect(fold_gimbal_t * folding_time_out);
extern void Vision_Fire_Conttrol(fire_control_t * fire_control);
extern void LQR_Curve_fitting(void);
extern void End_Back(trigger_detect_t * trigger_det);
extern void Trigger_fire_updata(void);
void Power_Enable(void);
#endif
