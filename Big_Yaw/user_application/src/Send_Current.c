/*
 * @Author: 赵立祥
 * @Date: 2026-11-10 17:54:51
 * @LastEditors: 赵立祥
 * @LastEditTime: 2026-11-17 19:45:10
 * @Telephone: 13356347292
 * @QQ: 1637938206
 * @Description: Do not edit
 */
#include "Send_Current.h"
#include "Can_Receive.h"
//#include "Chassis_Control.h"
//#include "Big_Yaw.h"
//#include "trigger.h"
#include "system.h"
#include "detect.h"
//#include "trigger.h"
//
#define CHASSIS_ENABLE
#define BIG_YAW_ENABLE
#define TRIGGER_ENABLE
//已弃用，转到Start_Transmit_Task

void Chassis_Send_Current()
{
	//set_motor_current(&hcan1,CHASSIS_MOTOR_ID,Chassis_handle.chassis_set_current[RL_NUMBER],Chassis_handle.chassis_set_current[RR_NUMBER],Chassis_handle.chassis_set_current[FR_NUMBER],Chassis_handle.chassis_set_current[FL_NUMBER]);
}
void Chassis_Disable()
{
	//set_motor_current(&hcan1,CHASSIS_MOTOR_ID,0,0,0,0);
}
void Trigger_Normal_Send()
{
	if(AGV_system.Shoot_Handle.SHOOT_STATE==SHOOT_DISABLE || toe_is_error(DBUS_TOE)==true)
	{
		Trigger_Disable();
	}
	else
	{
		Trigger_Send_Current();
	}
}
void Trigger_Send_Current()
{
	//set_motor_current(&hcan2,0x200,Trigger_s.current_send,0,0,0);
}
void Trigger_Disable()
{
	//set_motor_current(&hcan2,0x200,0,0,0,0);
}
void Big_Yaw_Disable(void)
{
	if(yaw_motor_4310.ERR==MOTOR_ENABLED_4310)
    {
		Disable_DM4310_motor(&can1_tx_handle,YAW_MOTOR_TX_ID);
    }
}
void Big_Yaw_Enable(void)
{
    if(yaw_motor_4310.ERR==MOTOR_DISABLED_4310)
    {
		Enable_DM4310_motor(&can1_tx_handle,YAW_MOTOR_TX_ID);
    }
}
void Big_Yaw_Set_Motor_Current(void)
{
	MIT_ctrl_motor(&can1_tx_handle,YAW_MOTOR_TX_ID,0,0,0,0,0);
  //  MIT_ctrl_motor(BIG_YAW_CAN_ADDRESS,BIG_YAW_TX_ID,0,0,0,0,0);
}
