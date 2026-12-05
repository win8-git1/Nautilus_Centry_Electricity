/*******************************************************************
  * File Name   : Nautilus_Vision
  * Description : 视觉相关代码
  * Author      : 孙羽
  * QQ          ：984464809
  * Telephone   : 15235320302  
********************************************************************
  *
  * Copyright (c) 2022 Nautilus - Wuhan Institute of Technology
  * All rights reserved.
  *

ps: 见.c
*******************************************************************/

#ifndef __NAUTILUS_Vision_H
#define __NAUTILUS_Vision_H
#include "user_lib.h"
#include "stdbool.h"
#include "stdio.h"
#include "stm32h7xx_hal.h"
#include "pid_my.h"
//#include "remote_control.h"
//#include "Auto.h"
//任务开始空闲一段时间
#define Algorithm_TASK_INIT_TIME    5
//自动化任务控制间隔 1ms
#define Algorithm_CONTROL_TIME_MS   1

#define SEND_DATA_COUNT 29
#define VISION_RX_COUNT 17
#define VISION_TX_COUNT 24

#define VISION_TX_HEAD    0XA5 
#define VISION_TX_TAIL    0XAA 

#define VISION_RX_HEAD    0XA5 
#define VISION_RX_TAIL    0XAA 

#define CONST_HEAD0             0XA5     // 帧头
#define CONST_END0              0XAA     // 帧尾

#define CONST_HEAD1             0XB0     // 帧头
#define CONST_END1              0XBB    // 帧尾

#define CONST_HEAD2             0XB1    // 帧头
#define CONST_END2              0XBB    // 帧尾

#define PC_DATA_COUNT 48

#define GRAVITY 9.78

#define WUST
typedef struct
{
	uint8_t  Vision_mode;              // 视觉模式
	uint32_t target_sight_count;       // 跑打跑时连续射击的时间
	uint32_t target_lostsight_count;   // 目标丢失次数
	uint32_t target_found_count;       // 视觉发现次数
	uint8_t target_lost_flag;          // 目标是否丢失标志
	uint8_t vision_Error_Flag;         // 错误标志
} Vision_state_t;

typedef __packed struct 
{  
	uint8_t detect_color : 1;      // 当前车的颜色
	bool reset_tracker : 1;             
	uint8_t reserved : 6; 
}VisionBits_t;


typedef __packed struct 
{  
	bool tracking : 1;      
	uint8_t id : 3;             
	uint8_t armors_num : 3; 
  uint8_t reserved : 1;	
}Rx_VisionBits_t;

typedef unsigned char uint8_t;
enum ARMOR_ID
{
    ARMOR_HERO = 1,
    ARMOR_ENGINEER = 2,
    ARMOR_INFANTRY3 = 3,
    ARMOR_INFANTRY4 = 4,
    ARMOR_INFANTRY5 = 5,
    ARMOR_SENTRY = 6,
     ARMOR_OUTPOST= 7,
     ARMOR_BASE= 8,
     
};
#define diff_pitch 3
typedef struct
{
	uint8_t head;                    // 帧头

	float pitch_obj;
	float yaw_obj;
	
  
  float yaw_add;
  float total_yaw;
  float pitch_add;
	uint8_t Flag_Found;
	enum ARMOR_ID armor_id;
	uint8_t fire;
	uint8_t Fire_Mode;
	
	uint8_t Vision_seq;
	
	uint8_t  IF_stay;
	
  
  uint8_t Back_Found;
  
  uint8_t armor_dist;//目标装甲板距离
	uint8_t tail;
	
  
  
  
  
}Vision_rx_Data_t;




/********************同济视觉通信************************/
#define Tj_Tx_count 43
#define Tj_Rx_count 29

typedef enum
{
  no_control=0,
  control_nfre,
  control_fire,
}Vision_gimbal_mode_t;

typedef struct
{
  uint8_t head[2];
  Vision_gimbal_mode_t Vision_gimbal_mode; //0 不控制  1控制但不开火  2控制且开火
  float yaw;
  float yaw_vel;
  float yaw_acc;
  float pitch;
  float pitch_vel;
  float pitch_acc;
  float target_distance;
  uint16_t crc16;
  
  float total_yaw;
  float yaw_add;
}TJ_Vision_Rx_t;



typedef enum
{
  gimbal_free=0,
  gimbal_armor,
  gimbal_small_buff,
  gimbal_big_buff,
}Vision_Tx_gimbal_mode_t;

typedef struct
{
  uint8_t head[2];
  Vision_Tx_gimbal_mode_t Vision_Tx_gimbal_mode;    //0：空闲  1: 自瞄  2:小符  3:大符
  float q[4];
  float yaw;
  float yaw_vel; 
  float pitch;
  float pitch_vel;
  float fire_speed;
  uint16_t fire_count;
  uint16_t crc16;
}TJ_Vision_Tx_t;


extern  TJ_Vision_Rx_t TJ_Vision_Rx;
extern TJ_Vision_Tx_t TJ_Vision_Tx;




/*wust视觉通信*/

#define wust_Tx_count 67
#define wust_Rx_count 47
typedef struct
{
 //原生协议
  uint8_t cmd_id;
  uint32_t time_stamp;
  uint8_t appear;
  uint8_t shoot_rate;
  float pitch;
  float yaw;
  float target_yaw;
  float target_pitch;
  float enable_yaw_diff;
  float enable_pitch_diff;
  float v_yaw;
  float v_pitch;
  float a_yaw;
  float a_pitch;
  int8_t armor_dist;
  
  uint8_t back_state;
  uint8_t detect_color; //0 r 1 b
	uint8_t target_id;
	uint8_t source_camera;
  //转换协议
  float yaw_total_target;
  float yaw_add;
  float last_yaw;
  bool if_shoot_outpost;
  //弧度制
  float yaw_vel_rad_s;
  float yaw_accel_rad_s2;
  //调试值
  float last_total_yaw;
  float last_pitch;
  bool fire_advice;
}wust_vision_rx_t;

typedef struct
{ 
  uint8_t cmd_id;
    uint32_t time_stamp_pc; //????????????PC????
    uint32_t time_stamp_receive_micro; //???????????STM32??????
    uint32_t time_stamp_send_micro; //???????STM32??????
  float yaw;
  float pitch;
  float roll;
  float yaw_vel;
  float pitch_vel;
  float roll_vel;
  
  float v_x;
  float v_y;
  float v_z;
  float bullet_speed;
  uint8_t detect_color;
  
	uint32_t bullute_cnt;
	float operator_yaw_offset;
	float operator_pitch_offset;
	uint8_t AGV_mode;
	float big_yaw_in_world;
}wust_vision_tx_t;

extern wust_vision_tx_t wust_vision_tx;
extern wust_vision_rx_t wust_vision_rx;
void wust_send_data(wust_vision_tx_t *data );
void wust_receive_data(wust_vision_rx_t *data,uint8_t *buff,uint32_t Len);
extern bool if_target_no_change;


extern int usb_stste;

extern Vision_rx_Data_t Rx_Vision;
extern Vision_state_t Vision_state;

//extern first_order_filter_type_t vision_filter_yaw;
//extern first_order_filter_type_t vision_filter_pitch;


//void Recive_Data_Handle(uint8_t *buff,uint32_t Len,Rx_Data_t *data);
//void Serial_Send_Data(Auto_t*auto_data,Chassis_Move_t*Move,Tx_Data_t *data);
//static void Serial_Data_Handle(Auto_t*auto_data,Chassis_Move_t*Move,Tx_Data_t*data);
void Rx_Vision_Handle(Vision_rx_Data_t *data,uint8_t *buff,uint32_t Len);
void Vision_Task(void);
void Vision_Gimbal_Init(void);
extern int usb_state;

  void Tj_Send_Data(TJ_Vision_Tx_t *data);
void Tj_Receive_Data(TJ_Vision_Rx_t *data,uint8_t *buff,uint32_t Len);

#endif /* __NAUTILUS_Vision_H */

