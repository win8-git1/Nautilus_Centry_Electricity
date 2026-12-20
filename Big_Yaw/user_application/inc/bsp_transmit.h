
#ifndef BSP_TRANSMIT_H
#define BSP_TRANSMIT_H
#include "main.h"
#include "stdbool.h"
#include "Can_Receive.h"

#include "system.h"
#include "dm_02_rc_control.h"

//#include "remote_control.h"
#define BIG_YAW_UART_RX_FRAME_HEAD  'S'
#define BIG_YAW_UART_RX_FRAME_TAIL  'M'

#define BIG_YAW_UART_TX_FRAME_HEAD 'R'
#define BIG_YAW_UART_TX_FRAME_TAIL 'M'

#define BIG_YAW_RX_LENTH 64
#define BIG_YAW_RX_SEG 96
#define BIG_YAW_TX_LENTH 64
#define BIG_YAW_TX_SEG 96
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
typedef enum
{
	MESSAGE_OFFLINE=0,
	MESSAGE_LENTH_ERROR=1,
	MESSAGE_ID_ERROR=2
}CAN_ERROR_STATAE;
typedef struct
{
	/* data */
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
  //调试值
  float last_total_yaw;
  float last_pitch;
}Vision_data_t;

typedef struct
{
	float temp;
}uart_error_handle_t;
typedef enum
{
	//掉自瞄
	VISION_LOST=0,
	//未索敌
	ENEMY_LOST=1,
	//主相机索敌
	ENEMY_FRONT=2,
	//两个感知相机索敌
	ENEMY_BACK=3,
	// ENEMY_LEFT=3,
	// ENEMY_RIGHT=4,
}VISION_STATE_T;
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
typedef union
{
	uint16_t rx_buf;
	struct
	{
		//折叠云台状态
		uint16_t GIMBAL_FOLD_STATE :2; //小yaw当前执行状态
		uint16_t GIMBAL_VISION_STATE :3; //视觉状态
		uint16_t NOW_FOLD_TARGET:2;     //当前实际折叠电机目标角度
		uint16_t REAL_TIME_FOLD_STATE :2;  //实时折叠电机真实状态
		uint16_t reserve_bit:7;
	}rx_mode;
}State_rx_package_t;
typedef struct
{
	State_rx_package_t stste_rx_package;
	fold_gimbal_state_t FOLD_GIMBAL_STATE;
	REAL_TIME_FOLD_TARGET_T NOW_FOLD_TARGET;
	REAL_TIME_FOLD_STATE_T REAL_TIME_FOLD_STATE;
	uint16_t Small_Yaw_ecd;
	uint16_t small_yaw_front_ecd;
	VISION_STATE_T VISION_STATE;
	float enemy_distance;
	uint32_t data_lenth;

	bool if_lock_enemy;
	//自瞄状态

	//
	//zc 决策代码中的通信失联检测，先加上
    uint32_t buff_seq;
	uint32_t last_seq;
	//
	uint32_t usart_rx_error_count;

}big_yaw_rx_message_t;
//射击模式
typedef enum
{
	//装甲板
	SHOOT_ARMOR_T=0,
	//大福
	SHOOT_FU=1
}SHOOT_MODE_T;
typedef union
{
	uint16_t tx_package;
	struct __attribute__((packed))
	{
		uint16_t ctrl_mode : 1;      //pc或者遥控器
		uint16_t Big_Yaw_state :3;  //大yaw状态机
		uint16_t Small_yaw_stste :3;  //小yaw状态机
		uint16_t SHOOT_STATE_TX :1; //是否开摩擦轮
		uint16_t chassis_if_back_center: 1;  //折叠时判断底盘是否对槽完成
		uint16_t if_small_yaw_enable :1 ;   //遥控器离线
		uint16_t shoot_whate :1;     //大福还是打板
		uint16_t wheel_state : 3;   //遥控器滚轮状态
		uint16_t TRIGGER_STATE :2;  //拨弹盘
	}AGV_MODE_T;
}mode_Tx_t;
//
typedef struct
{
	int16_t rc_yaw_channel;
	int16_t rc_pitch_channel;
	mode_Tx_t mode_tx;
	//大yaw陀螺仪
	float yaw_val;
	float pitch_val;
	//弹速
	float bullet_speed;
	//冷却值
	uint16_t shoot_cooling_val;
	uint16_t shoot_heat_limit;
	uint16_t shoot_heat_val_now;
	//大yaw里面计算发弹数发给小yaw或者小yaw自己算
	uint16_t shoot_number;
}big_yaw_tx_message_t;
extern void Can_Transmit(void);
extern void Transmit_Data_Init(fdcan_tx_message_handel * whate_can,big_yaw_tx_message_t * tx_message);
extern void Big_Yaw_tx_run(big_yaw_tx_message_t * tx_message,uint8_t * tx_buf);
extern void Get_Big_Yaw_Tx_Message(big_yaw_tx_message_t * tx_message);
extern void FDcan_Tx_data_run(uint32_t tx_id,uint8_t * tx_buf_fdcan);
extern big_yaw_rx_message_t Big_Yaw_Rx_Message;
extern uint8_t board_to_board_rx_buf[BIG_YAW_RX_LENTH];
extern void Big_Yaw_Com_Error(big_yaw_rx_message_t * Error_Handler);
extern void Big_Yaw_tx_handle(big_yaw_tx_message_t * tx_data_encode,uint8_t *tx_buf);
extern void Big_Yaw_Rx_Buf_Decode(big_yaw_rx_message_t * rx_message,uint8_t * rx_buf,uint32_t rx_lenth);
#endif
