#include "Shoot.h"
#include "slope_plan.h"
#include "CAN_receive.h"
#include "cmsis_os.h"
#include "detect.h"
#include "bsp_transmit.h"
#include "dm_02_rc_control.h"
#include "trigger.h"
#define SHOOT_MECHINE_EN 1
#define THREE_FRICTION 1
//两个摩擦轮
shoot_handle_typedef shoot_handle;
pid_alg friction_left_pid;
pid_alg friction_right_pid;
pid_alg friction_down_pid;

void Start_Shoot_Task(void const * argument)
{
    /* USER CODE BEGIN Start_Shoot_Task */
    Shoot_Init(&shoot_handle);
    /* Infinite loop */
    for(;;)
    {
        Shooot_State_up_Data(&shoot_handle);
        Shoot_Cal(&shoot_handle);
		Shoot_Mechine_Send_Current();
        osDelay(3);
    }
    /* USER CODE END Start_Shoot_Task */
}
uint16_t SHOOT_NUM_1=0;
int now_speed=0,last_speed=0;
/*反馈打弹数量*/
//1:采用裁判系统的数据
uint32_t Report_Shoot_NUM(void)
{
	now_speed=small_Yaw_Rx_Message.bullet_speed;
	if(now_speed!=last_speed)
		SHOOT_NUM_1++;
	last_speed=now_speed;
	return SHOOT_NUM_1;
}
void Shoot_Init(shoot_handle_typedef *shoot_init)
{
    slope_init(&shoot_init->slope_friction,FRICTION_MAX_INC_VAL,FRIVTION_MAX_DEC_VAL,0);
  //  Slope_Plan_Init(&shoot_init->slope_friction_right,FRICTION_MAX_INC_VAL,FRIVTION_MAX_DEC_VAL,0);
    Shoot_PID_Init();
	Bullet_Speed_init(&shoot_init->bullet_speed_calibration,BULLET_CAL_INC_VAL,BULLET_CAL_DEC_VAL,MAX_BULLET_SPEED,MIN_BULLET_SPEED);
    shoot_init->SHOOT_STATE=SHOOT_DISABLE;
    shoot_init->friction_left_set_current=0;
    shoot_init->friction_right_set_current=0;
    shoot_init->bullet_speed=0;
	shoot_init->bullet_speed_calibration.bullet_speed_cal=0;
	shoot_init->speed_temp_cal.shoot_temper_cal_speed=0;
}
void Shooot_State_up_Data(shoot_handle_typedef *shoot_state)
{
	shoot_state->bullet_speed=small_Yaw_Rx_Message.bullet_speed;
	shoot_state->shoot_number=Report_Shoot_NUM();
    if(toe_is_error(BOARD_TO_BOARD_TOE)==false  && small_Yaw_Rx_Message.mode_rx.AGV_MODE_T.if_small_yaw_enable==false)
    {
		shoot_state->SHOOT_STATE=small_Yaw_Rx_Message.mode_rx.AGV_MODE_T.SHOOT_STATE_TX;
    }
    else
    {
        shoot_state->SHOOT_STATE=SHOOT_DISABLE;
    }
}
bool if_updata_cal=false;
int test=0;

void Shoot_Cal(shoot_handle_typedef *shoot_cal)
{
	if(shoot_cal->shoot_number!= shoot_cal->last_time_shoot_number)
	{
		if_updata_cal=true;
	}
	else
	{
		if_updata_cal=false;
	}
	//发一次弹校准一次
	if(if_updata_cal==true && small_Yaw_Rx_Message.bullet_speed>15)
	{
		test++;
		Temp_Cal(&shoot_cal->speed_temp_cal);
		Bullet_Speed_Cal(&shoot_cal->bullet_speed_calibration);
	}
	//
    if(shoot_cal->SHOOT_STATE==SHOOT_ENABLE)
    {
        //最终目标转速等于基准转速加温度校准加弹速校准
        shoot_cal->shoot_tar_speed=SHOOT_BASE_SPEED+shoot_cal->speed_temp_cal.shoot_temper_cal_speed+shoot_cal->bullet_speed_calibration.bullet_speed_cal;
    }
    else
    {
        shoot_cal->shoot_tar_speed=0;
    }
    slope_cal(&shoot_cal->slope_friction,shoot_cal->shoot_tar_speed);
    //slope_cal(&shoot_cal->slope_friction_right,shoot_cal->shoot_tar_speed);
    shoot_cal->real_time_tar_speed=shoot_cal->slope_friction.real_time_tar;
    //
    if(toe_is_error(BOARD_TO_BOARD_TOE)==false)
    {
        shoot_cal->friction_left_set_current=my_pid_alg(&friction_left_pid,friction_left_motor.speed_rpm,-shoot_cal->real_time_tar_speed);
        shoot_cal->friction_right_set_current=my_pid_alg(&friction_right_pid,friction_right_motor.speed_rpm,-shoot_cal->real_time_tar_speed);
		shoot_cal->friction_down_set_current=my_pid_alg(&friction_down_pid,friction_down_motor.speed_rpm,-shoot_cal->real_time_tar_speed);
    }
    else
    {
        shoot_cal->friction_left_set_current=0;
        shoot_cal->friction_right_set_current=0;
		shoot_cal->friction_down_set_current=0;
    }
	shoot_cal->last_time_shoot_number=shoot_cal->shoot_number;
}
void Shoot_PID_Init(void)
{
    my_pid_init(&friction_left_pid, 5, 0.0, 0.0, 0, 16000);
    my_pid_init(&friction_right_pid, 5, 0.0, 0.0, 0, 16000);
	my_pid_init(&friction_down_pid, 5, 0.0, 0.0, 0, 16000);
}
void Bullet_Speed_init(bullet_speed_cal_t *speed_init,float inc,float dec,float max_S,float min_S)
{
    speed_init->Dec_vel=dec;
    speed_init->Inc_vel=inc;

    speed_init->max_speed=max_S;
    speed_init->min_speed=min_S;
    speed_init->bullet_speed_cal=0;
    speed_init->speed_low_cnt=0;
}
float Bullet_Speed_Cal(bullet_speed_cal_t *shoot_cal)
{
    if(small_Yaw_Rx_Message.bullet_speed<shoot_cal->min_speed &&  small_Yaw_Rx_Message.bullet_speed>10)
    {
        shoot_cal->speed_low_cnt++;
		if(shoot_cal->speed_low_cnt>=1)
		{
			shoot_cal->bullet_speed_cal+=shoot_cal->Inc_vel;
		}
    }
	else if(small_Yaw_Rx_Message.bullet_speed>shoot_cal->max_speed)
    {
		shoot_cal->speed_low_cnt=0;
        shoot_cal->bullet_speed_cal-=shoot_cal->Dec_vel;
    }
	return shoot_cal->bullet_speed_cal;
//    else
//    {
//        shoot_cal->speed_low_cnt=0;
//    }

//    if(shoot_cal->speed_low_cnt==1)
//    {
//    }
    //

}
float Temp_Cal(speed_temp_cal_t *shoot_cal)
{
	#if THREE_FRICTIONN
	shoot_cal->now_temp=(friction_left_motor.temperate+friction_right_motor.temperate)/2.0;
	#else
	shoot_cal->now_temp=(friction_left_motor.temperate+friction_right_motor.temperate+friction_down_motor.temperate)/3.0;
	#endif
	if(shoot_cal->now_temp>shoot_cal->max_temp)
	{
		shoot_cal->shoot_temper_cal_speed=-168;
	}
	else if(shoot_cal->now_temp<=shoot_cal->max_temp && shoot_cal->now_temp>=shoot_cal->cooling_temper)
	{
		shoot_cal->shoot_temper_cal_speed=((shoot_cal->now_temp-shoot_cal->cooling_temper)*1.0f)/(shoot_cal->max_temp-shoot_cal->cooling_temper) *(-168.0f);
	}
	else
	{
		shoot_cal->shoot_temper_cal_speed=0;
	}
	return shoot_cal->shoot_temper_cal_speed;
}
void Temp_Cal_Init(speed_temp_cal_t *temp_cal)
{
	temp_cal->cooling_temper=35;
	temp_cal->max_temp=70;
}
void Shoot_Mechine_Send_Current(void)
{
	#if SHOOT_MECHINE_EN
	if(toe_is_error(BOARD_TO_BOARD_TOE)==false && small_Yaw_Rx_Message.mode_rx.AGV_MODE_T.if_small_yaw_enable==false)
	{
		Push_Dji_Motor_current_to_queue(CAN2_NUMBER,LAUNCH_MECHINE_TX_ID,0,0,0,0);
	}
	else
	{
		Push_Dji_Motor_current_to_queue(CAN2_NUMBER,LAUNCH_MECHINE_TX_ID,shoot_handle.friction_left_set_current,
			                                                             shoot_handle.friction_right_set_current,
																		 Trigger_s.current_send,0);
	}
	#else
	Push_Dji_Motor_current_to_queue(CAN2_NUMBER,LAUNCH_MECHINE_TX_ID,0,0,0,0);
	#endif
}
