#ifndef BSP_TRANSMIT_H
#define BSP_TRANSMIT_H
#include "main.h"
#include "stdbool.h"
#include "Can_Receive.h"
#include "dm_02_rc_control.h"


//#include "remote_control.h"
#define SMALL_YAW_UART_RX_FRAME_HEAD  'S'
#define SMALL_YAW_UART_RX_FRAME_TAIL  'M'

#define SMALL_YAW_UART_TX_FRAME_HEAD 'R'
#define SMALL_YAW_UART_TX_FRAME_TAIL 'M'

#define SMALL_YAW_RX_LENTH 64
#define SMALL_YAW_RX_SEG 96
#define SMALL_YAW_TX_LENTH 64
#define SMALL_YAW_TX_SEG 96
typedef union
{
	uint8_t seg_buf[1];
	uint8_t real_data;
}temp_data_u8;
typedef union
{
	uint8_t seg_buf[2];
	uint16_t real_data;
}temp_data_u16;
typedef union
{
	uint8_t seg_buf[2];
	int16_t real_data;
}temp_data_16;
typedef union
{
	uint8_t seg_buf[4];
	float real_data;
}temp_data_fp32;
typedef union
{
	uint8_t seg_buf[4];
	float real_data;
}temp_data_u32;

typedef struct
{
	float temp;
}uart_error_handle_t;
//typedef enum 
//{
//	//掉自瞄
//	VISION_LOST=0,
//	//未索敌
//	ENEMY_LOST=1,
//	//主相机索敌
//	ENEMY_FRONT=2,
//	//两个感知相机索敌
//	ENEMY_BACK=3,
//	// ENEMY_LEFT=3,
//	// ENEMY_RIGHT=4,
//}VISION_STATE_T;
typedef union
{
	uint8_t tx_buf;
	
	struct
	{
		//折叠云台状态
		uint8_t GIMBAL_ROLL_STATE :2;
		uint8_t GIMBAL_VISION_STATE :3;
		uint8_t reserve_bit :3;
	}tx_mode;
}State_tx_package_t;
typedef struct
{
	uint16_t Small_Yaw_ecd;
	uint16_t small_yaw_front_ecd;
	float enemy_distance;
	// float now_fold_motor_pos;
	// float now_yaw_motor_pos;

    State_tx_package_t	TX_STATE;//
	
	//zc 决策代码中的通信失联检测，先加上
    uint32_t buff_seq;
	uint32_t last_seq;
	//
	uint32_t usart_rx_error_count;

}small_yaw_tx_message_t;
//typedef enum
//{
//	ZERO=0,
//	DOWN_SHORT=1,
//	DOWN_LONG=2,
//	UP_SHORT=3,
//	UP_LONG=5
//}Wheel_State_t;
typedef enum
{
    RC_CTRL=0,
    PC_AGV=1
}AGV_CTRL_MODE;
typedef enum
{
	SMALL_YAW_DISABLE=0,//小yaw失能
	SMALL_YAW_AUTO=1,//
	SMALL_YAW_RC=2,
	SMALL_YAW_FOLD=3,
    SMALL_YAW_LOCK=4
}small_yaw_state_t;
//射击模式
typedef enum 
{
	//装甲板
	SHOOT_ARMOR_T=0,
	//大福
	SHOOT_FU=1
}SHOOT_MODE_T;
typedef enum
{
    SHOOT_ENABLE=0,
    SHOOT_DISABLE=1
}SHOOT_STATE_T;
typedef enum
{
    TRIGGER_RC=0,
    TRIGGER_DISABLE=1,
    TRIGGER_VISION=2
}TRIGGER_STATE_T;typedef enum
{
    BIG_YAW_DISABLE=0,
	BIG_YAW_CRUISE=1,
	BIG_YAW_FOLLOW_SMALL_YAW=2,
	BIG_YAW_RC=3,//折叠模式遥控器控制
    BIG_YAW_NAVIGATE=4,//导航大yaw赋值
	BIG_YAW_BACK_CENTER=5,
	BIG_YAW_LOCK=6
}BIG_YAW_AGV_STATE_T;
typedef union 
{
	uint16_t rx_package;
	struct __attribute__((packed)) 
	{
		AGV_CTRL_MODE ctrl_mode : 1;      //pc或者遥控器
		BIG_YAW_AGV_STATE_T Big_Yaw_state :3;  //大yaw状态机
		small_yaw_state_t Small_yaw_stste :3;  //小yaw状态机
		SHOOT_STATE_T SHOOT_STATE_TX :1; //是否开摩擦轮
		bool chassis_if_back_center: 1;  //折叠时判断底盘是否对槽完成
		bool if_small_yaw_enable :1 ;   //遥控器离线
		SHOOT_MODE_T shoot_whate :1;     //大福还是打板
		Wheel_State_t wheel_state : 3;   //遥控器滚轮状态
		TRIGGER_STATE_T TRIGGER_STATE :2;  //拨弹盘
	}AGV_MODE_T;
}mode_Rx_t;

//
typedef struct
{
	int16_t rc_yaw_channel;
	int16_t rc_pitch_channel;
	mode_Rx_t mode_rx;
	//大yaw陀螺仪
	float yaw_val;
	float pitch_val;
	//弹速
	float bullet_speed;
	bool if_moving;
	//冷却值
	uint16_t shoot_cooling_val;
	uint16_t shoot_heat_limit;
	uint16_t shoot_heat_val_now;
	//大yaw里面计算发弹数发给小yaw或者小yaw自己算
	uint16_t shoot_number;
}small_yaw_rx_message_t;
void Small_Yaw_Tx_Message(fdcan_tx_message_handel * what_can,small_yaw_tx_message_t *tx_message);
void FDcan_Tx_data_run(fdcan_tx_message_handel * whate_can,uint32_t tx_id);
void Big_Yaw_tx_run(fdcan_tx_message_handel * whate_can,small_yaw_tx_message_t * tx_message);
void Small_Yaw_Rx_Message_Decode(small_yaw_rx_message_t * rx_Message,uint8_t *rx_buf,uint32_t frame_data_lenth);
extern uint8_t board_to_board_rx_buf[SMALL_YAW_RX_LENTH];
extern small_yaw_rx_message_t small_Yaw_Rx_Message;
extern small_yaw_tx_message_t small_Yaw_Tx_Message;
#endif
