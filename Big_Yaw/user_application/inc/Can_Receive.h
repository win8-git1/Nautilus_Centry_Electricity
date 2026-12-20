/*
 * @Author: 赵立祥
 * @Date: 2026-11-10 17:54:51
 * @LastEditors: Nautilus_zhaolixiang 1637938206@qq.com
 * @LastEditTime: 2026-12-19 02:26:32
 * @Telephone: 13356347292
 * @QQ: 1637938206
 * @Description: Do not edit
 */
#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H

#include "bsp_can.h"
#include "fdcan.h"
#include "stm32h7xx_it.h"
//
#define P_MIN        -3.141593f // 12.5
#define P_MAX         3.141593f
//#define P_MIN        -10.5f // 12.5
//#define P_MAX         10.5f
#define V_MIN        -30.0f
#define V_MAX         30.0f
#define KP_MIN        0.0f
#define KP_MAX        500.0f
#define KD_MIN        0.0f
#define KD_MAX        5.0f
#define T_MIN        -10.0f
#define T_MAX         10.0f
//宇树电机
#define UNITTREE_FRAME_HEAD_ONE  0xFE
#define UNITTREE_FRAME_HEAD_TWO  0xEE

//电机结构体数组序号
#define SPEED_FR 0
#define SPEED_FL 1
#define SPEED_RR 2
#define SPEED_RL 3


#define STEER_FR 0
#define STEER_FL 1
#define STEER_RR 2
#define STEER_RL 3
typedef enum
{
	CAN1_NUMBER=1,
	CAN2_NUMBER=2,
	CAN3_NUMBER=3,
}Queue_Number;
//
#define CAN1_TX_QUEUE_LENTH 4
#define CAN2_TX_QUEUE_LENTH 4
#define CAN3_TX_QUEUE_LENTH 2

typedef enum
{
	//
	SPEED_MOTOR_FR=0X201,
	SPEED_MOTOR_FL=0x202,
	SPEED_MOTOR_RR=0x203,
	SPEED_MOTOR_RL=0x204,
}SPEED_MOTOR_RX_ID;
typedef enum
{
    STEER_MOTOR_FR=0X205,
	STEER_MOTOR_FL=0X206,
	STEER_MOTOR_RR,
    STEER_MOTOR_RL,
}STEER_MOTOR_RX_ID;
//大yaw发送id
#define YAW_BOARD_TX_ID 0X301
#define YAW_BOARD_RX_ID 0X300

#define	BIG_YAW_TX_ID 0X02
#define	BIG_YAW_RX_ID 0X01
#define	SPEED_MOTOR_TX_ID
#define	STEER_MOTOR_TX_ID
typedef struct
{
    FDCAN_TxHeaderTypeDef basic_can_head;
   uint8_t tx_buf_can_stand[8];
}stand_can_frame_t;
typedef struct

{
	FDCAN_TxHeaderTypeDef fd_can_head;
	//
   uint8_t tx_buf_can_fd[64];
}FD_can_frame_t;
//
typedef struct __attribute__((packed))

{
    FDCAN_HandleTypeDef *hfdcan;
	//
		FDCAN_TxHeaderTypeDef fd_can_head;
	//
   uint8_t tx_buf_can_fd[64];
	//
        FDCAN_TxHeaderTypeDef basic_can_head;
   uint8_t tx_buf_can_stand[8];
}fdcan_tx_message_handel;
/*******以下为电机各项数据的结构体******/
//DJI电机通用
typedef struct
{
    // 以下是电机电调直接回传的数据
    int16_t ecd;                    //电机的编码器数值
    int16_t last_ecd;               //上一次电机的编码器数值
    int16_t  speed_rpm;              //电机的转速值
    int16_t  given_current;				 	//电机实际电流
    uint8_t temperate;							 //电机温度

    // 以下是计算出来的电机相关数据
    int32_t  round_cnt;              //电机旋转的总圈数
    int32_t  total_ecd;              //电机旋转的总编码器数值
    int32_t  total_angle;            //电机旋转的总角度
    int32_t  set_current;						 //电机设定的电流值
    uint32_t msg_cnt;								//每次接收到一次信息就加一
    // 以下电机计算相关数据时的中间变量，可以忽略
    uint16_t offset_ecd;
} dj_motor_measure_t;
//达妙电机
typedef struct
{
	int ERR;            //故障类型，8超压、9欠压、A过电流、BMOS过温、C电机线圈过温、D通讯丢失、E过载

	//转换出的实际值
	float POS_int;
	float POS;	  	    //位置_弧度
	float Angle;		//位置_角度
	float VEL;		    //速度
	float Torque;		//扭矩
	//电调传回的值
	uint8_t T_MOS;		//驱动MOS温度
	uint8_t T_Rotor;	//电机内部线圈的平均温度
    //发送的值
    float p_des;        //位置给定
    float v_des;        //速度给定

	// 中间处理
	float last_pos;     //上一次获取到的位置
	int32_t round_cnt;  //转过的圈数
	float offset_pos;   //补偿位置信息
} Dm_Motor_measure_t;
//宇树电机
typedef struct
{
}Unitree_Date_handle;

//以下为变量声明区
//
extern dj_motor_measure_t speed_motor_3508[4];
extern dj_motor_measure_t steer_motor_6020[4];
extern Dm_Motor_measure_t yaw_motor_4310;
extern QueueHandle_t can3_tx_queue;
extern QueueHandle_t can1_tx_queue;
extern QueueHandle_t can2_tx_queue;

extern fdcan_tx_message_handel can3_tx_handle;
extern fdcan_tx_message_handel can2_tx_handle;
extern fdcan_tx_message_handel can1_tx_handle;
//以下为函数声明区
void Can_Tx_Init(fdcan_tx_message_handel *the_can_handle,FDCAN_HandleTypeDef * the_can);
extern void Enable_DM4310_motor(fdcan_tx_message_handel *hfdcan_handle,uint16_t id_range);
extern void Disable_DM4310_motor(fdcan_tx_message_handel *hfdcan_handle,uint16_t id_range);
extern void jd_set_motor_current(fdcan_tx_message_handel *hfdcan_handle,uint32_t motor_id ,int16_t v1,int16_t v2,int16_t v3,int16_t v4);
extern void Get_Dj_Motor_Measure(dj_motor_measure_t *motor,uint8_t *rx_buf);
extern float uint_to_float(int x_int, float x_min, float x_max, int bits);
extern int float_to_uint(float x, float x_min, float x_max, int bits);
extern void MIT_ctrl_motor(fdcan_tx_message_handel *hfdcan_handle,uint16_t id_range, float _pos, float _vel, float _KP, float _KD, float _torq);
extern float DM4310_P_to_POS(int x_int);
extern void get_DM4310_moto_measure(Dm_Motor_measure_t *ptr, uint8_t RXdata[8]);
extern void DMmotor_Clear_WrongID(fdcan_tx_message_handel *hfdcan_handle,uint16_t id_range);
extern void Disable_DM4310_motor(fdcan_tx_message_handel *hfdcan_handle,uint16_t id_range);
extern void Enable_DM4310_motor(fdcan_tx_message_handel *hfdcan_handle,uint16_t id_range);
extern void MIT_ctrl_motor(fdcan_tx_message_handel *hfdcan_handle,uint16_t id_range, float _pos, float _vel, float _KP, float _KD, float _torq);
extern void Vel_ctrl_motor(fdcan_tx_message_handel *hfdcan_handle,uint16_t id_range, float _vel);
extern void Pos_ctrl_motor(fdcan_tx_message_handel *hfdcan_handle,uint16_t id_range, float _pos, float _vel);
extern void Creat_can_tx_queue(void);
void CAN1_Timer_Callback(void);
void CAN2_Timer_Callback(void);
void CAN3_Timer_Callback(void);
void Can_Timer_Callback(TIM_HandleTypeDef *htim);
void Push_Dji_Motor_current_to_queue(uint8_t CAN_NUMBER,uint16_t ID_range,int16_t v1,int16_t v2,int16_t v3,int16_t v4);
void Push_DM_Motor_MIT_To_queue(uint8_t CAN_NUMBER,uint16_t ID_range,float _pos, float _vel, float _KP, float _KD, float _torq);
void Push_DM_Motor_Enable_To_queue(uint8_t CAN_NUMBER,uint8_t ID_range);
void Push_DM_Motor_Disable_To_queue(uint8_t CAN_NUMBER,uint8_t ID_range);
void Push_DM_Pos_ctrl_To_queue(uint8_t CAN_NUMBER,uint16_t id_range, float _pos, float _vel);
void Push_StandCan_Frame_To_Queue(stand_can_frame_t *object_motor ,uint8_t CAN_NUMBER);
void Push_FD_Can_Frame_To_Queue(FD_can_frame_t *object_motor ,uint8_t CAN_NUMBER);
extern uint8_t tx_data[64];

#endif
