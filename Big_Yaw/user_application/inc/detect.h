#ifndef __DETECT_TASK_H
#define __DETECT_TASK_H
#include "struct_typedef.h"
#include "stdbool.h"

#define DETECT_TASK_INIT_TIME 57
#define DETECT_CONTROL_TIME 5

#define COMMUNICATION_NORMAL   0
#define COMMUNICATION_NONE     1

#define USE_DETECT


#define DBUS_MAX_OFFLINE_FRAME_RATE               150
#define CHASSIS_MOTOR_1_MAX_OFFLINE_FRAME_RATE    100
#define CHASSIS_MOTOR_2_MAX_OFFLINE_FRAME_RATE    100
#define CHASSIS_MOTOR_3_MAX_OFFLINE_FRAME_RATE    100
#define CHASSIS_MOTOR_4_MAX_OFFLINE_FRAME_RATE    100
//舵向
#define CHASSIS_STEER_MOTOR_1_MAX_OFFLINE_FRAME_RATE    100
#define CHASSIS_STEER_MOTOR_2_MAX_OFFLINE_FRAME_RATE    100
#define CHASSIS_STEER_MOTOR_3_MAX_OFFLINE_FRAME_RATE    100
#define CHASSIS_STEER_MOTOR_4_MAX_OFFLINE_FRAME_RATE    100
#define IMU_MAX_OFFLINE_FRAME_RATE 1000
//

#define BIG_YAW_MAX_OFFLINE_FRAME_RATE            500
#define PITCH_MAX_OFFLINE_FRAME_RATE              50
#define NAVIGATION_MAX_OFFLINE_FRAME_RATE         300
#define BOARD_TO_BOARD_MAX_OFFLINE_FRAME_RATE     100

#define  REFEREE_RADAR_MSG_MAX_OFFLINE_FRAME_RATE 300
//设备列表
enum TOEList
{
    DBUS_TOE = 0,
    BOARD_TO_BOARD_TOE,
	//
    CHASSIS_MOTOR1_TOE,
    CHASSIS_MOTOR2_TOE,
    CHASSIS_MOTOR3_TOE,
    CHASSIS_MOTOR4_TOE,
	//
	STEER_MOTOR1_TOE,
	STEER_MOTOR2_TOE,
	STEER_MOTOR3_TOE,
	STEER_MOTOR4_TOE,

    BIG_YAW_GIMBAL_MOTOR_TOE,
    NAVIGATION_TOE,
    IMU_TOE,
    MAP_MESSAGE_TOE,
    ERROR_LIST_LENGHT,
};
typedef enum
{
	SYSTEM_TASK=0,
	SYSTEM_DATA_UPDATA_TASK,
	CHASSIS_TASK,
	BIG_YAW_TASK,
	DETECT_TASK,
	TRANSMIT_TASK,

	TASK_LIST_LENTH,
}TASK_list;
typedef struct
{

	TASK_list TASK_LIST;
	//任务剩余可用空间 -》单位 ： 字
	uint16_t task_stack_remain_word;
	//初始分配的大小
	uint16_t task_attribute_word;
	//当前任务使用了多少
	uint16_t task_consumed_woed;
	void  *what_task;
}task_detect_t;
typedef struct
{
  /* data */
  uint32_t offline_frame_rate;                  //设备失联帧率
  uint32_t max_offline_frame_rate;              //设备最大失联帧率
  uint8_t communication_state;                  //通信状态
  void (*toe_offline_data_handle_f)(void);    //设备失联数据处理
  void (*toe_unable_f)(void);                      //设备失联后失能
  void (*toe_connect_soft_restart_f)(void);          //设备失联后重新使能

}toe_offline_t;





/**
  * @brief          get toe error status
  * @param[in]      toe: table of equipment
  * @retval         true (eror) or false (no error)
  */
bool toe_is_error(uint8_t err);

/**
  * @brief          communication_frame_rate_update
  * @param[in]      toe: table of equipment
  * @retval         none
  */
/**
  * @brief          通信帧率更新
  * @param[in]      toe:设备序号
  * @retval         none
  */
void communication_frame_rate_update(uint8_t toe);

extern toe_offline_t toe_offline[ERROR_LIST_LENGHT];


#endif

