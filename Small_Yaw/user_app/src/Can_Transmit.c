#include "Can_Transmit.h"
#include "cmsis_os.h"
#include "CAN_receive.h"
#include "Shoot.h"
#include "detect.h"
#include "bsp_transmit.h"
#define SHOOT_EN
#define PITCH_EN
#define YAW_EN
#define FOLD_MOTOR_EN

#define YAW_CAN &hcan1
#define PITCH_CAN &hcan1
#define FOLD_MOTOR_CAN  &hcan2
#define FRICTION_CAN &hcan2
/*如果两个发电流函数的can不是同一个那么就不用加delay，这样可以看作两个can同时发数据，不会丢包can发送函数不是堵塞发送*/
//#define FRICTION
void Small_Yaw_Motor_Current_DisTribute(void)
{
	/*yaw发电流*/
//		#ifdef YAW_EN
//		Small_Yaw_Normal_Send();
//		//Small_Yaw_Error_Send();
//		#else
//		Small_Yaw_Error_Send();
//		#endif
//		//一个can1,一个can2,中间不用加延时
//		/*折叠电机发电流*/
//		#ifdef FOLD_MOTOR_EN
//		Fold_Motor_Normal_Send();
//		osDelay(1);
//		#else
//		fold_motor_disable();
//		osDelay(1);
//		#endif
//		/*PITCH发电流*/
//		#ifdef PITCH_EN
//		Pitch_Normal_Send();
//		//osDelay(1);
//		#else
//		pitch_motor_disable();
//		//osDelay(1);
//		#endif
//		/*摩擦轮发电流*/
//		#ifdef SHOOT_EN
//		Shoot_Normal_Send();
//		#else
//		Shoot_Error_Send();
//		#endif
		osDelay(1);

}
//
void Ritch_Motor_Disable(void)
{
	Disable_DM4310_motor(&can2_tx_handle,PITCH_MOTOR_TX_ID);
}
void Pitch_Motor_Enable(void)
{
	if(fold_motor_4310.ERR==0)
	{
		Enable_DM4310_motor(&can2_tx_handle,PITCH_MOTOR_TX_ID);
	}
}
//折叠电机使能失能
void Roll_motor_disable(void)
{
	Disable_DM4310_motor(&can2_tx_handle,FOLD_MOTOR_TX_ID);
}
void Roll_motor_enable(void)
{
	if(fold_motor_4310.ERR==0)
	{
		Enable_DM4310_motor(&can2_tx_handle,FOLD_MOTOR_TX_ID);
	}
}
void Pitch_Set_Torque()
{
	MIT_ctrl_motor(&can2_tx_handle,PITCH_MOTOR_TX_ID,0,0,0,0,small_yaw.Pitch_motor.Torque_Set);
}
//
void ROLL_Motor_Set_Pos()
{
	//Pos_ctrl_motor(&hcan2,0x05,0,0);
}
//
void Small_Yaw_Normal_Send(void)
{
	if(small_yaw.small_yaw_state !=SMALL_YAW_DISABLE&& small_yaw.small_yaw_if_enable==true )
	{
		jd_set_motor_current(&can1_tx_handle,YAW_MOTOR_TX_ID,0,small_yaw.yaw_set_current,0,0);
	}
	else
	{
		Small_Yaw_Error_Send();
	}
}
void Fold_Motor_Normal_Send(void)
{
	if(small_yaw.small_yaw_state!=SMALL_YAW_DISABLE && small_yaw.small_yaw_if_enable==true)
	{
		Roll_motor_enable();
		osDelay(1);
		ROLL_Motor_Set_Pos();
	}
	else
	{
		Roll_motor_disable();
	}
}
void Pitch_Normal_Send(void)
{
//			pitch_motor_enable();
//		Pitch_Set_Torque();

	if(small_yaw.small_yaw_state != SMALL_YAW_DISABLE && small_yaw.small_yaw_if_enable==true)
	{
		Pitch_Motor_Enable();
		osDelay(1);
		Pitch_Set_Torque();
	}
	else
	{
		Ritch_Motor_Disable();
//		pitch_motor_enable();
//		osDelay(1);
	}
}

void Small_Yaw_Error_Send(void)
{
	jd_set_motor_current(&can1_tx_handle,YAW_MOTOR_TX_ID,0,0,0,0);
}
void Shoot_Normal_Send(void)
{
	if(toe_is_error(BOARD_TO_BOARD_TOE)==true || small_Yaw_Rx_Message.mode_rx.AGV_MODE_T.if_small_yaw_enable==true)
	{
		//通信正常时转发算出来的电流
     	jd_set_motor_current(&can2_tx_handle,0x200,shoot_handle.friction_left_set_current,shoot_handle.friction_right_set_current,shoot_handle.friction_down_set_current,0);

		//jd_set_motor_current(&can1_tx_handle,0x200,shoot_handle.friction_left_set_current,shoot_handle.friction_right_set_current,0,0);
	}
	else
	{
		//通信异常
		Shoot_Error_Send();
	}
}
void Shoot_Error_Send(void)
{
	jd_set_motor_current(&can2_tx_handle,0x200,0,0,0,0);
}
