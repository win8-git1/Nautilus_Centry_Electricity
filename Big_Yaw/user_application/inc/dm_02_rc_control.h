#ifndef DM_02_RC_CONTROL_H
#define DM_02_RC_CONTROL_H
#include "main.h"
#include "bsp_rc_t.h"
#define SBUS_RX_BUF 36U
#define ONE_FRAME_LEMTH 18u
#define PC 1
#define RC 0
//
#define SBUS_RX_BUF_NUM 36u

#define RC_FRAME_LENGTH 18u

#define RC_CH_VALUE_MIN         ((uint16_t)364)
#define RC_CH_VALUE_OFFSET      ((uint16_t)1024)
#define RC_CH_VALUE_MAX         ((uint16_t)1684)

/* ----------------------- RC Switch Definition----------------------------- */
#define SWITCH_UP                ((uint16_t)1)
#define SWITCH_MIDDLE               ((uint16_t)3)
#define SWITCH_DOWN              ((uint16_t)2)
#define switch_is_down(s)       (s == RC_SW_DOWN)
#define switch_is_mid(s)        (s == RC_SW_MID)
#define switch_is_up(s)         (s == RC_SW_UP)

#define WHEEL_MAX_RIGHT 660
#define WHEEL_MIN_LEFT -660

#define RC_CHANNEL_MAX 660
#define RC_CHANNEL_MIN -660

#define KEY_DOWN 0
#define KEY_UP 1

#define FLAG_ON 0
#define FLAG_OFF 1

#define REMOTE_MODE 0
#define KEYBORD_MODE 1
//
#define HAL_RC 0

typedef enum
{
	ZERO=0,
	DOWN_SHORT=1,
	DOWN_LONG=2,
	UP_SHORT=3,
	UP_LONG=5
}Wheel_State_t;
//按键的状态判断枚举
typedef enum
{
	NO_PRESS=0,
	SHORT_PRESS=1,
	LONG_PRESS=2
}BOARD_STSTE_t;
//按键状态判断结构体
typedef struct{
	uint8_t press_time; //单个键盘按下计数
	uint8_t last_press_time;  //记录上一次的时间
	uint8_t last_board;  //记录上一次的按键值
	BOARD_STSTE_t BOARD_STSTE;   //按键状态
}key_board_state_handle;
typedef struct
{
	int16_t ch[4];
	uint8_t s_l;
	uint8_t s_r;
	uint8_t last_s_l;
	uint8_t last_s_r;
	//
	int16_t wheel_vel;
	int16_t last_wheel_vel;

	Wheel_State_t WHEEL_STATE;
	Wheel_State_t LAST_WHEEL;
}RC_t;
typedef struct
{
		unsigned short v;
		uint8_t key_W;
		uint8_t key_S;
		uint8_t key_A;
		uint8_t key_D;
		uint8_t key_Shift;
		uint8_t key_CTRL;
		uint8_t key_Q;
		uint8_t key_E;

		uint8_t key_R;
		uint8_t key_F;
		uint8_t key_G;
		uint8_t key_Z;
		uint8_t key_X;
		uint8_t key_C;
		uint8_t key_V;
		uint8_t key_B;

		uint8_t last_Z;
		uint8_t last_X;
		uint8_t last_C;
		uint8_t last_V;
		uint8_t last_Ctrl;
		uint8_t last_Q;
		uint8_t last_G;
		uint8_t last_E;
		uint8_t last_F;

		uint8_t flag_Z;
		uint8_t flag_X;
		uint8_t flag_C;
		uint8_t flag_V;
		uint8_t flag_Ctrl;
		uint8_t flag_Q;
		uint8_t flag_G;
		uint8_t flag_E;
		uint8_t flag_F;

		float vx;
		float vy;

		key_board_state_handle key_board[16];

}keyboard_t;
typedef struct
{
    int16_t v_x;
    int16_t v_y;
    int16_t z_w;
	uint8_t press_L;
	uint8_t press_R;
	uint8_t last_press_L;
	uint8_t last_press_R;
	BOARD_STSTE_t MOUSE_STATE_L;
	BOARD_STSTE_t LAST_MOUSE_STATE_L;
	//右按键状态
	BOARD_STSTE_t MOUSE_STATE_R;
	BOARD_STSTE_t LAST_MOUSE_STATE_R;
}mouse_t;
typedef struct
{
   RC_t rc;
   mouse_t mouse;
	//mouse
   keyboard_t keyboard;
}rc_ctrl_t;
extern uint8_t rx_buf_1[SBUS_RX_BUF];
extern uint8_t rx_buf_2[SBUS_RX_BUF];
extern rc_ctrl_t rc_ctrl;
extern void WHEEL_STATE_Ctrl(void);
extern void dm_02_remote_control_init(void);
extern void sbus_to_buf(rc_ctrl_t *rc_rx_message, uint8_t * rx_data);
extern void UART5_RX_Handler(void);
extern void KEY_STATE_Ctrl(rc_ctrl_t * rc_ctrl);
#endif

