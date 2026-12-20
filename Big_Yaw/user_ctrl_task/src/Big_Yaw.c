
#include "Big_Yaw.h"
#include "cmsis_os.h"
#include "pid_my.h"
#include "system.h"
#include "bsp_transmit.h"
#include "navigation.h"
#include "CAN_receive.h"
#include "detect.h"
#include "system_data_updata.h"
#include "ins_task.h"

pid_alg Big_Yaw_nav_pos;
pid_alg Big_Yaw_nav_vel;
//大yaw正常遥控器控制双环
pid_alg Big_Yaw_x_v;
pid_alg Big_Yaw_v_a;
//大yaw 巡航模式
pid_alg Cruise_x_v;
pid_alg Cruise_v_a;
//
pid_alg follow_x_v;
pid_alg follow_v_a;
int test2=0;
Big_Yaw_typedef_handle_t big_yaw_typedef_handle;
void Start_Big_Yaw_Task(void const * argument)
{
    /* USER CODE BEGIN Start_BIG_YAW_Task */
    Wait_Ins_Task_Init();
    Big_Yaw_Init(&big_yaw_typedef_handle);
    /* Infinite loop */
    for(;;)
    {
        test2++;
		Get_Small_Yaw_Base_Angle(&small_yaw_angle);
        Big_Yaw_run(&big_yaw_typedef_handle);
        #if BIG_YAW_EN
        Big_Yaw_Mesage_Push_To_Queue(&big_yaw_typedef_handle);
        #else
        Push_DM_Motor_Disable_To_queue(CAN1_NUMBER,BIG_YAW_TX_ID);
        #endif
        osDelay(2);
    }
    /* USER CODE END Start_BIG_YAW_Task */
}
//大yaw数据入队
void Big_Yaw_Mesage_Push_To_Queue(Big_Yaw_typedef_handle_t *Big_Yaw_Handle)
{
    Big_Yaw_Handle->If_DBUS_TOE_ERROR=toe_is_error(DBUS_TOE);
    //
    if(Big_Yaw_Handle->If_DBUS_TOE_ERROR==true)
    {
        Push_DM_Motor_Disable_To_queue(CAN1_NUMBER,BIG_YAW_TX_ID);
    }
    else
    {
        //
        if(Big_Yaw_Handle->BIG_YAW_AGV_STATE==BIG_YAW_DISABLE)
        {
           Push_DM_Motor_Disable_To_queue(CAN1_NUMBER,BIG_YAW_TX_ID);
        }
        else
        {
            if(yaw_motor_4310.ERR==0)
            {
                Push_DM_Motor_Enable_To_queue(CAN1_NUMBER,BIG_YAW_TX_ID);
            }
            else if(yaw_motor_4310.ERR==1)
            {
                Push_DM_Motor_MIT_To_queue(CAN1_NUMBER,BIG_YAW_TX_ID,
                                            Big_Yaw_Handle->Yaw_Motor_Tx_Message.p_set,
                                            Big_Yaw_Handle->Yaw_Motor_Tx_Message.v_set,
                                            Big_Yaw_Handle->Yaw_Motor_Tx_Message.K_P,
                                            Big_Yaw_Handle->Yaw_Motor_Tx_Message.K_V,
                                            Big_Yaw_Handle->Yaw_Motor_Tx_Message.Torque_Set
                                            );
                //Push_DM_Motor_MIT_To_queue(CAN1_NUMBER,YAW_MOTOR_TX_ID,0,5,0,1.5,0);
            }
        }
    }
}
void Big_Yaw_Pid_Init(void)
{
    my_pid_init(&Big_Yaw_nav_pos,0.25,0,0,0,5);
    my_pid_init(&Big_Yaw_nav_vel,1.5,0,0,0,5);
    //
    my_pid_init(&Big_Yaw_x_v,0.25,0,0,0,5);
    my_pid_init(&Big_Yaw_v_a,3.5,0,0,0,5);

	my_pid_init(&follow_x_v,0.28,0,0,0,5);
    my_pid_init(&follow_v_a,3.5,0,0,0,6);
    //
    my_pid_init(&Cruise_x_v,0.3,0,0,0,5);
    my_pid_init(&Cruise_v_a,1.5,0,0,0,6);
}
void Big_Yaw_Init(Big_Yaw_typedef_handle_t *init_big_yaw)
{
   Big_Yaw_Pid_Init();
   init_big_yaw->big_yaw_if_enable=false;
   init_big_yaw->If_DBUS_TOE_ERROR=true;
}
void Big_Yaw_State_Updata(Big_Yaw_typedef_handle_t *big_yaw_state)
{
    big_yaw_state->System_Debug.task_run_seq++;
    if(toe_is_error(DBUS_TOE)==true)
    {
        big_yaw_state->BIG_YAW_AGV_STATE=BIG_YAW_DISABLE;
    }
    else
    {
        big_yaw_state->BIG_YAW_AGV_STATE=AGV_system.big_yaw_handle.BIG_YAW_AGV_STATE;
    }
}
void Big_Yaw_run(Big_Yaw_typedef_handle_t *Big_Yaw_Task)
{
    Big_Yaw_State_Updata(Big_Yaw_Task);
    switch(Big_Yaw_Task->BIG_YAW_AGV_STATE)
    {
        case BIG_YAW_DISABLE :
        {
            Big_Yaw_Disable_Cal(Big_Yaw_Task);
            break;
        }
        case BIG_YAW_CRUISE :
        {
            //巡航模式下必须保证小yaw展开，没有展开完成大yaw不动
            if(Big_Yaw_Rx_Message.FOLD_GIMBAL_STATE==UNFOLD )
            {
                Big_Yaw_Cruise(Big_Yaw_Task);
            }
            else
            {
                Big_Yaw_LOCK(Big_Yaw_Task);
            }
            break;
        }
        case BIG_YAW_RC :
        {
            if(Big_Yaw_Rx_Message.FOLD_GIMBAL_STATE==UNFOLD)
            {
                Big_Yaw_RC(Big_Yaw_Task);
            }
            else
            {
                Big_Yaw_LOCK(Big_Yaw_Task);
            }
            break;
        }
        case BIG_YAW_FOLLOW_SMALL_YAW :
        {
            //自瞄时要么大yaw跟小yaw，要么跟高坚果一样过死区回正，到时候看哪个效果更好
			//瞄了一下感觉还是死区回正好一点
            if(Big_Yaw_Rx_Message.FOLD_GIMBAL_STATE==UNFOLD)
            {
				Big_Yaw_Follow_Small_Yaw(Big_Yaw_Task);
            }
            else
            {
                Big_Yaw_LOCK(Big_Yaw_Task);
            }
            break;
        }
        case BIG_YAW_NAVIGATE :
        {
            //果冻，此时必须让小yaw完成折叠才能动大yaw
            if(Big_Yaw_Rx_Message.FOLD_GIMBAL_STATE==UNFOLD)
            {
                BIG_Yaw_Nav(Big_Yaw_Task);
            //  Big_Yaw_RC(Big_Yaw_Task)
            }
            else
            {
                Big_Yaw_LOCK(Big_Yaw_Task);
            }
            break;
        }
		case BIG_YAW_BACK_CENTER :
		{
			if(Big_Yaw_Rx_Message.FOLD_GIMBAL_STATE==UNFOLD)
			{
				Big_Yaw_Back_Center(Big_Yaw_Task);
			}
			else
			{
				Big_Yaw_LOCK(Big_Yaw_Task);
			}
			break;
		}
        case BIG_YAW_LOCK_POS :
		{
			if(Big_Yaw_Rx_Message.FOLD_GIMBAL_STATE==FOLD)
			{
                //折叠
				Big_Yaw_Lock_Pos(Big_Yaw_Task);
			}
			else
			{
                //判断底盘是否静止，底盘自转超时或者底盘转到位后改用大yaw转对槽，超时检测部分目前先不考虑
                if((AGV_system.AGV_Chassis.GYRO_MODE==NO_GYRO && AGV_system.AGV_Chassis.chassis_move_mode==NO_MOVE && angle_judge.if_chassis_still==true))
                {
                    Big_Yaw_Lock_Pos(Big_Yaw_Task);
                }
                else
                {
                    Big_Yaw_LOCK(Big_Yaw_Task);
                }
			}
			break;
		}
        default :
        {
            Big_Yaw_Disable_Cal(Big_Yaw_Task);
            break;
        }
    }
}
void Big_Yaw_Motor_Lock()
{

}
void BIG_Yaw_Nav(Big_Yaw_typedef_handle_t *Big_Yaw_Task)
{
    // if(toe_is_error(NAVIGATION_TOE)==false)
    // {
        Big_Yaw_Task->nav_tar_ins=navigation_rx.navigate_yaw_target;
    // }
    // else
    // {
    //     Big_Yaw_Task->nav_tar_ins=INS.YawTotalAngle;
    // }
    Big_Yaw_Task->big_yaw_nav_measure=INS.YawTotalAngle;
                                                    my_pid_alg(&Big_Yaw_nav_pos, Big_Yaw_Task->big_yaw_nav_measure,Big_Yaw_Task->nav_tar_ins);
    Big_Yaw_Task->Yaw_Motor_Tx_Message.Torque_Set=-my_pid_alg(&Big_Yaw_nav_vel,INS.Gyro[2],Big_Yaw_nav_pos.tot_out);
    Motor_Tx_Message_Reset(&Big_Yaw_Task->Yaw_Motor_Tx_Message);
    Big_Yaw_Task->lock_record_angle=INS.Yaw;
    Big_Yaw_Task->curise_tar_ins=INS.Yaw;
	Big_Yaw_Task->big_yaw_ins_rc=INS.YawTotalAngle;
	Big_Yaw_Task->back_center.back_record_angle=INS.Yaw;
}
void Big_Yaw_Follow_Small_Yaw(Big_Yaw_typedef_handle_t *Big_Yaw_Task)
{
    Big_Yaw_Task->follow_tar_ins=INS.Yaw-small_yaw_angle.small_yaw_diff_angle;
    INS_OVER_ZERO(Big_Yaw_Task->follow_tar_ins);
    Big_Yaw_Task->big_yaw_Measure=INS.Yaw;
    BMI_MINIUM_PATH(Big_Yaw_Task->big_yaw_Measure,Big_Yaw_Task->follow_tar_ins);
                                      my_pid_alg(&follow_x_v, Big_Yaw_Task->big_yaw_Measure,Big_Yaw_Task->follow_tar_ins);
    Big_Yaw_Task->Yaw_Motor_Tx_Message.Torque_Set=-my_pid_alg(&follow_v_a,INS.Gyro[2],follow_x_v.tot_out);
    Motor_Tx_Message_Reset(&Big_Yaw_Task->Yaw_Motor_Tx_Message);
    Big_Yaw_Task->lock_record_angle=INS.Yaw;
    Big_Yaw_Task->curise_tar_ins=INS.Yaw;
	Big_Yaw_Task->big_yaw_ins_rc=INS.YawTotalAngle;
	Big_Yaw_Task->back_center.back_record_angle=INS.Yaw;
}
void Big_Yaw_LOCK(Big_Yaw_typedef_handle_t *big_yaw_rc)
{
    //big_yaw_rc->big_yaw_tar_ins=INS.yaw;
    big_yaw_rc->big_yaw_tar_ins=big_yaw_rc->lock_record_angle;
    INS_OVER_ZERO(big_yaw_rc->big_yaw_tar_ins);
    big_yaw_rc->big_yaw_Measure=INS.Yaw;
    BMI_MINIUM_PATH(big_yaw_rc->big_yaw_Measure,big_yaw_rc->big_yaw_tar_ins);
                                                my_pid_alg(&Big_Yaw_x_v, big_yaw_rc->big_yaw_Measure,big_yaw_rc->big_yaw_tar_ins);
    big_yaw_rc->Yaw_Motor_Tx_Message.Torque_Set=-my_pid_alg(&Big_Yaw_v_a,INS.Gyro[2],Big_Yaw_x_v.tot_out);
    big_yaw_rc->curise_tar_ins=INS.Yaw;
	big_yaw_rc->big_yaw_ins_rc=INS.YawTotalAngle;
	big_yaw_rc->back_center.back_record_angle=INS.Yaw;
}
void Big_Yaw_Cruise(Big_Yaw_typedef_handle_t *big_yaw_cruise)
{
    big_yaw_cruise->curise_tar_ins-=BIG_YAW_CRUISE_SPEED;
    INS_OVER_ZERO(big_yaw_cruise->curise_tar_ins);
    big_yaw_cruise->big_yaw_Measure=INS.Yaw;
    BMI_MINIUM_PATH(big_yaw_cruise->big_yaw_Measure,big_yaw_cruise->curise_tar_ins);
                                                    my_pid_alg(&Cruise_x_v,big_yaw_cruise->big_yaw_Measure,big_yaw_cruise->curise_tar_ins);
    big_yaw_cruise->Yaw_Motor_Tx_Message.Torque_Set=-my_pid_alg(&Cruise_v_a,INS.Gyro[2],Cruise_x_v.tot_out);
    Motor_Tx_Message_Reset(&big_yaw_cruise->Yaw_Motor_Tx_Message);
    big_yaw_cruise->lock_record_angle=INS.Yaw;
    big_yaw_cruise->big_yaw_tar_ins=INS.Yaw;
	big_yaw_cruise->big_yaw_ins_rc=INS.YawTotalAngle;
	big_yaw_cruise->back_center.back_record_angle=INS.Yaw;
}
void Big_Yaw_RC(Big_Yaw_typedef_handle_t *big_yaw_rc)
{
    big_yaw_rc->big_yaw_ins_rc-=rc_ctrl.rc.ch[2]*0.00025;
    //INS_OVER_ZERO(big_yaw_rc->big_yaw_ins_rc);
    big_yaw_rc->big_yaw_rc_measure=INS.YawTotalAngle;
    //BMI_MINIUM_PATH(big_yaw_rc->big_yaw_rc_measure,big_yaw_rc->big_yaw_ins_rc);
                                                my_pid_alg(&Big_Yaw_x_v,big_yaw_rc->big_yaw_rc_measure,big_yaw_rc->big_yaw_ins_rc);
    big_yaw_rc->Yaw_Motor_Tx_Message.Torque_Set=-my_pid_alg(&Big_Yaw_v_a,INS.Gyro[2],Big_Yaw_x_v.tot_out);
    Motor_Tx_Message_Reset(&big_yaw_rc->Yaw_Motor_Tx_Message);
    big_yaw_rc->lock_record_angle=INS.Yaw;
    big_yaw_rc->curise_tar_ins=INS.Yaw;
	big_yaw_rc->big_yaw_tar_ins=INS.Yaw;
	big_yaw_rc->back_center.back_record_angle=INS.Yaw;
}
//
void Big_Yaw_Back_Center(Big_Yaw_typedef_handle_t * follow_cal)
{
	if(fabs(small_yaw_angle.small_yaw_diff_angle)>BIG_YAW_DEAD_ANGLE)
	{
		follow_cal->back_center.if_need_back=true;
	}
	//是否需要回正
	if(follow_cal->back_center.if_need_back==true)
	{
		follow_cal->back_center.back_record_angle=INS.Yaw;
		follow_cal->follow_tar_ins=INS.Yaw-small_yaw_angle.small_yaw_diff_angle;
	}
	else
	{
		follow_cal->follow_tar_ins=follow_cal->back_center.back_record_angle;
	}
    INS_OVER_ZERO(follow_cal->follow_tar_ins);
    follow_cal->big_yaw_Measure=INS.Yaw;
    BMI_MINIUM_PATH(follow_cal->big_yaw_Measure,follow_cal->follow_tar_ins);
                                                my_pid_alg(&follow_x_v, follow_cal->big_yaw_Measure,follow_cal->follow_tar_ins);
    follow_cal->Yaw_Motor_Tx_Message.Torque_Set=-my_pid_alg(&follow_v_a,INS.Gyro[2],follow_x_v.tot_out);
    Motor_Tx_Message_Reset(&follow_cal->Yaw_Motor_Tx_Message);
    follow_cal->lock_record_angle=INS.Yaw;
    follow_cal->curise_tar_ins=INS.Yaw;
	follow_cal->big_yaw_ins_rc=INS.YawTotalAngle;
	End_Follow(follow_cal);
}
void End_Follow(Big_Yaw_typedef_handle_t * follow_cal)
{
	if(follow_cal->back_center.if_need_back==false)
	{
		follow_cal->back_center.back_time=HAL_GetTick();
		follow_cal->back_center.back_cnt=0;
	}
	else
	{
		follow_cal->back_center.back_cnt=HAL_GetTick()-follow_cal->back_center.back_time;
	}
	//回正完成
	if(follow_cal->back_center.if_need_back==true)
	{
		//允许差角
		if(fabs(small_yaw_angle.small_yaw_diff_angle)<BIG_YAW_ENABLE_DIFF)
		{
		    follow_cal->back_center.if_need_back=false;
		}
		else
		{
			if(follow_cal->back_center.back_cnt>2000)
			{
			    follow_cal->back_center.if_need_back=false;
				follow_cal->back_center.back_cnt=0;
			}
		}
	}
}
void Big_Yaw_Disable_Cal(Big_Yaw_typedef_handle_t *Big_Yaw_AGV)
{
    Motor_Tx_Message_Reset(&Big_Yaw_AGV->Yaw_Motor_Tx_Message);
    Big_Yaw_AGV->Yaw_Motor_Tx_Message.Torque_Set=0;
    Big_Yaw_AGV->nav_tar_ins=INS.YawTotalAngle;
    Big_Yaw_AGV->lock_record_angle=INS.Yaw;
    Big_Yaw_AGV->curise_tar_ins=INS.Yaw;
    Big_Yaw_AGV->big_yaw_tar_ins=INS.Yaw;
	Big_Yaw_AGV->big_yaw_ins_rc=INS.YawTotalAngle;
}
void Big_Yaw_Lock_Pos(Big_Yaw_typedef_handle_t *Big_Yaw_AGV)
{
    Big_Yaw_AGV->big_yaw_tar_ins=INS.Yaw+small_yaw_angle.big_yaw_diff_angle;
    INS_OVER_ZERO(Big_Yaw_AGV->big_yaw_tar_ins);
    Big_Yaw_AGV->big_yaw_Measure=INS.Yaw;
    BMI_MINIUM_PATH(Big_Yaw_AGV->big_yaw_Measure,Big_Yaw_AGV->big_yaw_tar_ins);
                                     my_pid_alg(&Big_Yaw_x_v, Big_Yaw_AGV->big_yaw_Measure,Big_Yaw_AGV->big_yaw_tar_ins);
    Big_Yaw_AGV->Yaw_Motor_Tx_Message.Torque_Set=-my_pid_alg(&Big_Yaw_v_a,INS.Gyro[2],Big_Yaw_x_v.tot_out);
    Big_Yaw_AGV->Yaw_Motor_Tx_Message.v_set=0;
    Big_Yaw_AGV->Yaw_Motor_Tx_Message.K_P=BIG_YAW_K_P;
    Big_Yaw_AGV->Yaw_Motor_Tx_Message.K_V=BIG_YAW_K_V;
    Big_Yaw_AGV->Yaw_Motor_Tx_Message.p_set=BIG_YAW_FOLD_POS;
    Big_Yaw_AGV->curise_tar_ins=INS.Yaw;
	Big_Yaw_AGV->big_yaw_ins_rc=INS.YawTotalAngle;
	Big_Yaw_AGV->back_center.back_record_angle=INS.Yaw;
}
void Motor_Tx_Message_Reset(DM_Motor_Tx_Data_t *Motor_Tx_Disable)
{
    Motor_Tx_Disable->K_P=0;
    Motor_Tx_Disable->K_V=0;
    Motor_Tx_Disable->v_set=0;
    Motor_Tx_Disable->p_set=yaw_motor_4310.POS;
}
