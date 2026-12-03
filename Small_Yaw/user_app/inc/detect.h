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
#define YAW_MOTOR_MAX_OFFLINE_FRAME_RATE    100
#define PITCH_MOTOR_MAX_OFFLINE_FRAME_RATE    100
#define ROLL_MOTOR_MAX_OFFLINE_FRAME_RATE    100
//#define CHASSIS_MOTOR_4_MAX_OFFLINE_FRAME_RATE    100
//舵向
#define FRICTION_R_MOTOR_MAX_OFFLINE_FRAME_RATE    100
#define FRICTION_L_MOTOR_MAX_OFFLINE_FRAME_RATE    100
#define FRICTION_D_MOTO_MAX_OFFLINE_FRAME_RATE    100
//
#define TRIGGER_MOTOR_MAX_OFFLINE_FRAME_RATE    100

//

#define BIG_YAW_MAX_OFFLINE_FRAME_RATE            50
#define IMU_MAX_OFFLINE_FRAME_RATE              500
#define VISION_MAX_OFFLINE_FRAME_RATE         300
#define BOARD_TO_BOARD_MAX_OFFLINE_FRAME_RATE     100 

#define  REFEREE_RADAR_MSG_MAX_OFFLINE_FRAME_RATE 300
//设备列表
enum TOEList
{
    BOARD_TO_BOARD_TOE=0,
	//
    YAW_MOTOR_TOE,
	ROLL_MOTOR,
	PITCH_MOTOR,
	FRICTION_L,
	FRICTION_R,
	TRIGGER_TOE,
	
	IMU_TOE,
    VISION_TOE,
    ERROR_LIST_LENGHT,
};



typedef struct 
{
  /* data */
  uint32_t offline_frame_rate;                  //设备失联帧率
  uint32_t max_offline_frame_rate;              //设备最大失联帧率
  uint8_t communication_state;                  //通信状态
  bool_t (*toe_offline_data_handle_f)(void);    //设备失联数据处理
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

bool_t RC_offline_handle(void);
void RC_connect_soft_restart(void);
extern toe_offline_t toe_offline[ERROR_LIST_LENGHT];


#endif

