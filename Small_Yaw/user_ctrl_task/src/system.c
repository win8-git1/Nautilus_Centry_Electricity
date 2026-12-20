#include "system.h"
#include "cmsis_os2.h"
#include "bsp_transmit.h"
#include "CAN_receive.h"
#include "arm_math.h"
#include "ins_task.h"
#include "Small_Yaw.h"
#include "user_lib.h"
#include "Nautilus_Vision.h"
#include "detect.h"
#include "bsp_dwt.h"
#include "user_lib.h"
#include "ws2812.h"
Ordinary_Least_Squares_t  test_fit;
first_order_filter_type_t fit_order;
first_order_filter_type_t fitt_order;
trigger_detect_t trigger_detect;
Warning_data_t warning_data;
fold_gimbal_t FOLD_GIMBAL_STATE;
fire_control_t fire_control;
Small_yaw_angle_t Small_Yaw_Base_Angle;
void Start_System_Task(void const * argument)
{
	/* USER CODE BEGIN Start_System_Task */
	/* Infinite loop */
	for(;;)
	{
		Small_Yaw_State_Detect(&FOLD_GIMBAL_STATE);
		Trigger_Data_Updata(&Trigger_s);
		Small_Yaw_LED_Waring(&warning_data);
		Power_Enable();
		osDelay(1);
	}
	/* USER CODE END Start_System_Task */
}
void Real_Time_State_Detect(fold_gimbal_t * fold_state)
{
	if(fabs(fold_motor_4310.POS-UNFOLD_ANGLE)< 0.15f)
	{
		fold_state->REAL_TIME_STATE=NOW_UNFOLD;
	}
	else if(fabs(fold_motor_4310.POS-FOLD_ANGLE)< 0.15f)
	{
		fold_state->REAL_TIME_STATE=NOW_FOLD;
	}
	else
	{
		fold_state->REAL_TIME_STATE=NOW_TEMP_STATE;
	}
	//
	if (small_yaw.Fold_motor.p_set==FOLD_ANGLE)
	{
		fold_state->REAL_TIME_TARGET=TARGET_FOLD_ANGLE;
	}
	else if(small_yaw.Fold_motor.p_set==UNFOLD_ANGLE)
	{
		fold_state->REAL_TIME_TARGET=TARGET_UNFOLD_ANGLE;
	}
}
//检测小yaw折叠状态
void Small_Yaw_State_Detect(fold_gimbal_t * fold_state)
{
	Real_Time_State_Detect(fold_state);
	switch(small_Yaw_Rx_Message.mode_rx.AGV_MODE_T.Small_yaw_stste)
	{
		//失能时当前折叠电机是什么状态就保持原状态不变
		case SMALL_YAW_DISABLE :
		{
			Disable_Gimbal_Detect(fold_state);
			break;
		}
		case SMALL_YAW_AUTO :
		{
			Unfold_Detect(fold_state);
			break;
		}
		case SMALL_YAW_RC :
		{
			Unfold_Detect(fold_state);
			break;
		}
		case SMALL_YAW_FOLD :
		{
			if(fold_state->if_reset_folding==false)
			{
				Fold_Detect(fold_state);
			}
			else
			{
				Reset_Over_Detect(fold_state);
			}
			break;
		}
		case SMALL_YAW_LOCK:
		{
			Unfold_Detect(fold_state);
			break;
		}
		default :
		{
			Disable_Gimbal_Detect(fold_state);
			break;
		}
	}
	Folding_Over_Time_Detect(fold_state);
	//记录上一次的状态
	fold_state->LAST_FOLD_STATE=fold_state->FOLD_STATE;
}
//展开
void Unfold_Detect(fold_gimbal_t * fold_state)
{
	if(fabs(fold_motor_4310.POS-UNFOLD_ANGLE)< 0.15f)
	{
		fold_state->FOLD_STATE=UNFOLD;
		fold_state->yaw_if_back_mid=false;
		fold_state->chassis_if_back_center=true;
		fold_state->real_time_yaw_if_back_center=false;
	}
	else
	{
		fold_state->FOLD_STATE=UNFOLDING;
		fold_state->yaw_if_back_mid=true;
		fold_state->chassis_if_back_center=false;
	}
}
void Reset_Over_Detect(fold_gimbal_t * fold_state)
{
	if(fabs(fold_motor_4310.POS-UNFOLD_ANGLE)< 0.15f)
	{
		fold_state->FOLD_STATE=UNFOLD;
		fold_state->yaw_if_back_mid=false;
		fold_state->chassis_if_back_center=true;
		fold_state->if_reset_over=true;
	}
	else
	{
		fold_state->FOLD_STATE=UNFOLDING;
		fold_state->yaw_if_back_mid=true;
		fold_state->if_reset_over=false;
		fold_state->chassis_if_back_center=false;
	}
	if(fold_state->if_reset_over==true)
	{
		fold_state->if_reset_folding=false;
	}
	// else
	// {
	// 	fold_state->if_reset_folding=true;
	// }
}
void Fold_Detect(fold_gimbal_t * fold_state)
{
	//随时检测底盘是否回中，只要不回中就抬起来，允许误差角度按照实车辨识，防止的情况： 死时云台没用在槽中，同时pitch又到达目标限位
	if(small_Yaw_Rx_Message.mode_rx.AGV_MODE_T.chassis_if_back_center==true &&toe_is_error(BOARD_TO_BOARD_TOE)==false)
	{
		fold_state->chassis_if_back_center=true;
	}
	else
	{
		fold_state->chassis_if_back_center=false;
	}
	if(abs(yaw_motor_6020.ecd-YAW_FRONT_ECD)<2000)
	{
		fold_state->real_time_yaw_if_back_center=true;
	}
	else
	{
		fold_state->real_time_yaw_if_back_center=false;
	}
	//。
	if(fabs(fold_motor_4310.POS-FOLD_ANGLE)< 0.15f && fold_state->chassis_if_back_center==true)
	{
		fold_state->FOLD_STATE=FOLD;
		fold_state->yaw_if_back_mid=true;
		fold_state->pitch_if_horizon=true;
	}
	else
	{
		fold_state->FOLD_STATE=FOLDING;
	    //判断小yaw是否回正
		if(abs(yaw_motor_6020.ecd-YAW_FRONT_ECD)<75u)
		{
			fold_state->yaw_if_back_mid=true;
		}
		else
		{
		    fold_state->yaw_if_back_mid=false;
		}

		//判断pitch是否到位
		if(fold_state->yaw_if_back_mid==true && fold_state->chassis_if_back_center==true)
		{
			if(fabs(pitch_motor_4310.POS-PITCH_FOLD_POS_VAL)<0.1f)
			{
				fold_state->pitch_if_fold=true;
			}
			else
			{
				fold_state->pitch_if_fold=false;
			}
			fold_state->pitch_if_horizon=true;
		}
		else
		{
			if(fabs(pitch_motor_4310.POS-PITCH_VERTICAL_POS_VAL)<0.1f)
			{
				fold_state->pitch_if_horizon=true;
			}
			else
			{
				fold_state->pitch_if_horizon=false;
			}
			fold_state->pitch_if_fold=false;
		}
	}
	fold_state->if_reset_over=true;
	//
}
//判断是否进入reset
void Folding_Over_Time_Detect(fold_gimbal_t * folding_time_out)
{
	// if(folding_time_out->FOLD_STATE==FOLDING)
	// {
	// 	//
	// 	if(motor_fold_DM4310.Torque >JAM_TORQUE && motor_fold_DM4310.VEL<JAM_VEL_LIMIT && folding_time_out->if_reset_folding==false)
	// 	{
	// 		folding_time_out->JAM_TIME=HAL_GetTick();
	// 		folding_time_out->folding_cnt++;
	// 	}
	// 	else
	// 	{
	// 		folding_time_out->folding_cnt=0;
	// 	}
	// 	//大于超时时间
	// 	if(	folding_time_out->folding_cnt>JAM_OVER_TIME_LIMIT)
	// 	{
	// 		folding_time_out->if_reset_folding=true;
	// 		folding_time_out->folding_cnt=0;
	// 	}
	// }
    //检测折叠开始时间进行计时
	if(folding_time_out->FOLD_STATE==FOLDING && folding_time_out->LAST_FOLD_STATE!= FOLDING)
	{
		folding_time_out->folding_time=HAL_GetTick();
	}
	else if(folding_time_out->FOLD_STATE==FOLDING)
	{
		folding_time_out->folding_cnt=HAL_GetTick()-folding_time_out->folding_time;
	}
	else
	{
		folding_time_out->folding_cnt=0;
	}
	//超时后仍未折叠完成则重置
	if(folding_time_out->if_reset_folding==false)
	{
		if(folding_time_out->folding_cnt>3000)
		{
			folding_time_out->if_reset_folding=true;
		}
    }
//	else
//	{
//		folding_time_out->if_reset_folding=false;
//	}
}
void Disable_Gimbal_Detect(fold_gimbal_t * fold_state)
{
	if(fabs(fold_motor_4310.POS-FOLD_ANGLE)< 0.15f)
	{
		fold_state->FOLD_STATE=FOLD;
		fold_state->yaw_if_back_mid=true;
	}
	else
	{
		fold_state->FOLD_STATE=UNFOLD;
		fold_state->yaw_if_back_mid=false;
	}
}
void Get_Small_Yaw_Base_Angle(Small_yaw_angle_t *Small_Yaw_Base_Angle)
{
	//若机械限位有过零则消去，无过零则用原来的值
	//-4096~+4,096
	Small_Yaw_Base_Angle->temp_yaw_ecd=yaw_motor_6020.ecd;// > 4096 ? motor_yaw.ecd-8192 : motor_yaw.ecd;
	Small_Yaw_Base_Angle->small_yaw_front_ecd=YAW_FRONT_ECD;
	//得到小yaw相对大yaw的角度，左为正
	Small_Yaw_Base_Angle->small_yaw_diff_angle=(Small_Yaw_Base_Angle->temp_yaw_ecd-	Small_Yaw_Base_Angle->small_yaw_front_ecd)/8191.0f*360.0f;
	//
	if(Small_Yaw_Base_Angle->small_yaw_diff_angle>180.0f)
	{
		Small_Yaw_Base_Angle->small_yaw_diff_angle-=360.0f;
	}
	else if(Small_Yaw_Base_Angle->small_yaw_diff_angle<-180.0f)
	{
		Small_Yaw_Base_Angle->small_yaw_diff_angle+=360.0f;
	}

	//得到大yaw在小yaw坐标系下的值，1：传给视觉，2：巡航时用该值加上小yaw值的增量累加即可得到目标小yaw
	Small_Yaw_Base_Angle->big_yaw_val_in_small_yaw_system=INS.YawTotalAngle-Small_Yaw_Base_Angle->small_yaw_diff_angle;
}

//void LQR_Curve_fitting(fitting_data_t *fit_data)
//{
//
//	//反馈的扭矩电流
//	fit_data->dt=DWT_GetDeltaT(&fit_data->time_record);
//	if (fit_data->dt != fit_data->dt || fit_data->dt <= 0.0f || fit_data->dt > 0.02f)
//    {
//        //INS_DWT_Count = DWT->CYCCNT;
//        fit_data->dt = 0.01f;
//    }
//	fit_data->torque_yaw=motor_yaw.given_current/16384.0f*3.0f*TORQUE_CONST_6020;
//		//first_order_filter_cali(&fitt_order,INS.Gyro[2]);//OLS_Derivative(&test_fit,fit_data->dt,fit_data->gryo_yaw);

//
//	first_order_filter_cali(&fitt_order,INS.Gyro[2]);//OLS_Derivative(&test_fit,fit_data->dt,fit_data->gryo_yaw);
//	fit_data->gryo_yaw=fitt_order.out;
//	fit_data->angel_yaw=INS.YawTotalAngle/180.0*PI;
//	fit_data->accel_yaw=(fit_data->gryo_yaw-fit_data->last_yaw_gryo)/fit_data->dt;
//	fit_data->last_yaw_gryo=fit_data->gryo_yaw;
//
//	first_order_filter_cali(&fit_order,fit_data->accel_yaw);//OLS_Derivative(&test_fit,fit_data->dt,fit_data->gryo_yaw);
//	fit_data->accel_yaw=fit_order.out;
//
//	//fit_data->accel_yaw=
//}

void Trigger_Data_Updata(trigger_t *Trigger_S)
{
    Trigger_Jam_Detect(&trigger_detect);
	//不符合当前模式为单发且没有触发卡弹
	if(!(Trigger_S->TRIGGER_STATE==SINGAL_MODE && trigger_detect.if_need_back==false))
	{
		Trigger_S->singal_mode.singal_time=HAL_GetTick();
	}
}
void Trigger_Jam_Detect(trigger_detect_t * trigger_det)
{
    if(Trigger_s.TRIGGER_STATE==TRIGGER_IDLE)
    {
        trigger_det->if_need_back=false;
		trigger_det->JAM_TIME=HAL_GetTick();
		trigger_det->JAM_CNT=0;
		trigger_det->jaming_cnt=0;
		trigger_det->jaming_time=0;
    }
	else
	{
		Judge_If_Jam(trigger_det);
	}
}
void Judge_If_Jam(trigger_detect_t * trigger_det)
{
	//不符合卡弹时实时更新当前时间
	if((trigger_det->if_need_back==true) ||!(  (trigger_motor_2006.speed_rpm<JAM_SPEED_LIMIT   && trigger_motor_2006.speed_rpm >-JAM_SPEED_LIMIT)   &&  ((trigger_motor_2006.given_current>JAM_CURRENT)  || (trigger_motor_2006.given_current < -JAM_CURRENT))  ) )
	{
		trigger_det->JAM_TIME=HAL_GetTick();
	}
	//卡弹时该时间不再更新
	trigger_det->JAM_CNT=HAL_GetTick()-trigger_det->JAM_TIME;
	//
	if(small_Yaw_Rx_Message.mode_rx.AGV_MODE_T.TRIGGER_STATE==TRIGGER_RC)
	{
		if(trigger_det->JAM_CNT>400 && trigger_det->if_need_back==false)
		{
			trigger_det->if_need_back=true;
		}
    }
	else if(small_Yaw_Rx_Message.mode_rx.AGV_MODE_T.TRIGGER_STATE==TRIGGER_VISION)
	{
		if(trigger_det->JAM_CNT>100 && trigger_det->if_need_back==false)
		{
			trigger_det->if_need_back=true;
		}
	}
	else
	{
	     trigger_det->if_need_back=false;
	}
	End_Back(trigger_det);
}
void End_Back(trigger_detect_t * trigger_det)
{
	if(trigger_det->if_need_back==true)
	{
		if(abs(Trigger_s.back_ecd-trigger_motor_2006.total_ecd)<1500)
		{
			trigger_det->if_need_back=false;
		}
		else
		{
			//卡弹过程超时检测
			trigger_det->jaming_cnt=HAL_GetTick()-trigger_det->jaming_time;
			if(trigger_det->jaming_cnt>1000)
			{
				trigger_det->if_need_back=false;
			}
		}
	}
	else
	{
		trigger_det->jaming_time=HAL_GetTick();
		trigger_det->jaming_cnt=0;
	}
}
/***/
void Small_Yaw_LED_Waring(Warning_data_t *warninng)
{
	if(toe_is_error(BOARD_TO_BOARD_TOE)==false)
	{
		warninng->if_board_to_board_off_line=false;
	}
	else
	{
		warninng->if_board_to_board_off_line=true;
	}

	if(toe_is_error(VISION_TOE)==false)
	{
		warninng->if_vision_off_line=false;
	}
	else
	{
		warninng->if_vision_off_line=true;
	}
	warninng->if_motor_off_line=false;
	for(uint8_t j=YAW_MOTOR_TOE;j<IMU_TOE;j++)
	{
		if(toe_is_error(j)==true && warninng->if_motor_off_line== false)
		{
			warninng->if_motor_off_line=true;
		}
	}
	//电机失联优先级最高
	if(warninng->if_motor_off_line==true)
	{
		warninng->led_color.ws2812_blue_number=0;
		warninng->led_color.ws2812_green_number=0;
		warninng->led_color.ws2812_red_number+=warninng->led_color.red_dir;
		if(warninng->led_color.ws2812_red_number>200)
		{
			warninng->led_color.red_dir=-1;
		}
		else if(warninng->led_color.ws2812_red_number<10)
		{
			warninng->led_color.red_dir=1;
		}
	}
	else if(warninng->if_board_to_board_off_line==true)
	{
		warninng->led_color.ws2812_blue_number=0;
		warninng->led_color.ws2812_red_number=200;
		warninng->led_color.ws2812_green_number=0;
	}
	else if(warninng->if_vision_off_line==true)
	{
		//掉视觉 ：黄灯闪
		warninng->led_color.ws2812_blue_number=0;
		warninng->led_color.ws2812_red_number+=warninng->led_color.red_dir;
		warninng->led_color.ws2812_green_number=warninng->led_color.ws2812_red_number;
		if(warninng->led_color.ws2812_red_number>200)
		{
			warninng->led_color.red_dir=-1;
		}
		else if(warninng->led_color.ws2812_red_number<10)
		{
			warninng->led_color.red_dir=1;
		}
	}
	else if(warninng->if_external_imu_offline==true)
	{
		//imu
		warninng->led_color.ws2812_blue_number=0;
		warninng->led_color.ws2812_red_number=200;
		warninng->led_color.ws2812_green_number=200;
	}
	else
	{
		//绿灯 ：通信正常
		warninng->led_color.ws2812_blue_number=0;
		warninng->led_color.ws2812_red_number=0;
		warninng->led_color.ws2812_green_number=200;
	}
	ws2812_show_number_DMA(warninng->led_color.ws2812_red_number,warninng->led_color.ws2812_green_number,warninng->led_color.ws2812_blue_number);
}
/*对外供电使能引脚，一个是四路PWM对外5V供电的排针，
  另外两路分别管左右两个XT30对外供电，1，2对应can1，can2
  板载CAN收发器5V供电，只连烧录线无法收发数据，建议电脑usb5供电
  */
void Power_Enable(void)
{
	if (toe_is_error(BOARD_TO_BOARD_TOE)==false && small_Yaw_Rx_Message.mode_rx.AGV_MODE_T.if_small_yaw_enable==true)
	{
		HAL_GPIO_WritePin(En_Power_5V_GPIO_Port,En_Power_5V_Pin,GPIO_PIN_SET);
		HAL_GPIO_WritePin(Out1_24V_EN_GPIO_Port,Out1_24V_EN_Pin,GPIO_PIN_SET);
		HAL_GPIO_WritePin(Out2_24V_EN_GPIO_Port,Out2_24V_EN_Pin,GPIO_PIN_SET);
	}
	else
	{
		HAL_GPIO_WritePin(En_Power_5V_GPIO_Port,En_Power_5V_Pin,GPIO_PIN_RESET);
		HAL_GPIO_WritePin(Out1_24V_EN_GPIO_Port,Out1_24V_EN_Pin,GPIO_PIN_RESET);
		HAL_GPIO_WritePin(Out2_24V_EN_GPIO_Port,Out2_24V_EN_Pin,GPIO_PIN_RESET);
	}
}
#define GRAVITE_GAIN 1
float YAW_Gravite_compensate(float roll_angle,float yaw_ecd)
{
	float roll_rad=0;
	float yaw_rad=0;
	roll_rad=roll_angle/180.0f*PI;
	yaw_rad=(yaw_ecd-YAW_FRONT_ECD)/4096*PI;
	if(yaw_rad>PI)
	{
		yaw_rad-=2*PI;
	}
	else if(yaw_rad< -PI)
	{
		yaw_rad+=2*PI;
	}
	float output=0;
	output=GRAVITE_GAIN*arm_sin_f32(roll_rad)*arm_cos_f32(yaw_rad);
	return output;
}

void Wait_Event_Complete()
{

}
