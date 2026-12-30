
#include "system_data_updata.h"
#include "bsp_dwt.h"
#include "arm_math.h"
#include "Can_Receive.h"
#include "ins_task.h"
#include "navigation.h"
#include "cmsis_os.h"
#include "detect.h"
#include "Big_Yaw.h"
#include "kalman.h"
#include "Can_Receive.h"
#include "ws2812.h"
#include "chassis_ctrl.h"
#include "FreeRTOS.h"
#include "tim.h"
#include "arm_math.h"
int if_open=0;
int val_test=0;
int dir_steer=1;
int test1=0;
chassis_angle_judge angle_judge;
small_yaw_angle_t small_yaw_angle;
chassis_speed_get_t chassis_speed_get;
uint32_t updata=0;
warn_data_t warning={.led_color.red_dir=1};
int key_flag=0;
void Start_System_Up_Data_Task(void const * argument)
{
    /* USER CODE BEGIN Start_Control_Data_Up */
	Wait_Ins_Task_Init();
    Chassis_Speed_Init(&chassis_speed_get);
    /* Infinite loop */
    for(;;)
    {
		test1++;
		Update_Can_Queue_Debug();
		Chassis_Speed_Up_Data(&chassis_speed_get);
		chassis_Detect(&angle_judge);
		Big_Yaw_LED_Waring(&warning);
		Power_Enable();
        osDelay(1);
    }
    /* USER CODE END Start_Control_Data_Up */
}
volatile uint32_t dbg_can1_tx_free, dbg_can2_tx_free, dbg_can3_tx_free;
/*对外供电使能引脚，一个是四路PWM对外5V供电的排针，
  另外两路分别管左右两个XT30对外供电，1，2对应can1，can2
  板载CAN收发器5V供电，只连烧录线无法收发数据，建议电脑usb5供电
  */
void Power_Enable(void)
{
	// if (toe_is_error(DBUS_TOE)==false)
	// {
		/* code */
		HAL_GPIO_WritePin(En_Power_5V_GPIO_Port,En_Power_5V_Pin,GPIO_PIN_SET);
		HAL_GPIO_WritePin(Out1_24V_EN_GPIO_Port,Out1_24V_EN_Pin,GPIO_PIN_SET);
		HAL_GPIO_WritePin(Out2_24V_EN_GPIO_Port,Out2_24V_EN_Pin,GPIO_PIN_SET);
	// }
	// else
	// {
	// 	HAL_GPIO_WritePin(En_Power_5V_GPIO_Port,En_Power_5V_Pin,GPIO_PIN_RESET);
	// 	HAL_GPIO_WritePin(Out1_24V_EN_GPIO_Port,Out1_24V_EN_Pin,GPIO_PIN_RESET);
	// 	HAL_GPIO_WritePin(Out2_24V_EN_GPIO_Port,Out2_24V_EN_Pin,GPIO_PIN_RESET);
	// }
}
void Update_Can_Queue_Debug(void)
{
    if (can1_tx_queue != NULL) { dbg_can1_tx_free = uxQueueSpacesAvailable(can1_tx_queue); }
    if (can2_tx_queue != NULL) { dbg_can2_tx_free = uxQueueSpacesAvailable(can2_tx_queue); }
    if (can3_tx_queue != NULL) { dbg_can3_tx_free = uxQueueSpacesAvailable(can3_tx_queue); }
}
void Chassis_Speed_Init(chassis_speed_get_t *ord_init)
{
	Chassis_Odom_Init(&ord_init->odom);
	ord_init->mea_raw_data.steer_init_ecd[STEER_FR]=INIT_ECD_FR;
	ord_init->mea_raw_data.steer_init_ecd[STEER_RR]=INIT_ECD_RR;
	ord_init->mea_raw_data.steer_init_ecd[STEER_RL]=INIT_ECD_RL;
	ord_init->mea_raw_data.steer_init_ecd[STEER_FL]=INIT_ECD_FL;

}
//更新底盘速度数据
void Chassis_Speed_Up_Data(chassis_speed_get_t *chassis_speed)
{
	Get_Chassis_Measure_data(&chassis_speed->mea_raw_data);
	//更新当前四个轮子置信度权重
	for(uint8_t i=0;i<4;i++)
	{
		chassis_speed->odom.ctx.wheel[i].confidence_level_weight=Odom_Wheel_Weight(chassis_speed->mea_raw_data.steer_angle_speed[i],																	   chassis_speed->mea_raw_data.steer_angle_err_in_angle[i]);
	}
	Chassis_Odom_Update(
		               &chassis_speed->odom,
						chassis_speed->mea_raw_data.chassis_wheel_liner_speed_in_ms,
						chassis_speed->mea_raw_data.chassis_steer_diff_angle_in_rad,
						chassis_speed->mea_raw_data.big_yaw_accel_except_gravity_x,
						chassis_speed->mea_raw_data.big_yaw_accel_except_gravity_y,
						chassis_speed->mea_raw_data.chassis_abs_w,
						chassis_speed->mea_raw_data.big_yaw_w_raw,
						chassis_speed->mea_raw_data.big_yaw_diff_angle_in_rad,
						chassis_speed->mea_raw_data.run_period
					);
	//底盘原始速度（底盘自身坐标系）
	chassis_speed->ultimate_date.raw_chassis_v_x=chassis_speed->odom.ctx.chassis_v_x_estimate;
	chassis_speed->ultimate_date.raw_chassis_v_y=chassis_speed->odom.ctx.chassis_v_y_estimate;
	// chassis_speed->actual_chassis_v_z=0.0f;
	// chassis_speed->actual_chassis_w_z=INS.Gyro[Z];
	// /* 四轮轮速解算的底盘自转角速度 */
	 chassis_speed->ultimate_date.raw_chassis_w_by_wheel = chassis_speed->odom.ctx.w_est_by_wheel;

	//融合后的车体速度（底盘坐标系）
	chassis_speed->ultimate_date.fused_chassis_v_x=chassis_speed->odom.kf.v_out[0];
	chassis_speed->ultimate_date.fused_chassis_v_y=chassis_speed->odom.kf.v_out[1];
	//融合后的底盘自转角速度（陀螺+轮速）
	chassis_speed->ultimate_date.fused_chassis_rotate_w=chassis_speed->odom.ctx.w_est_mix;

	//融合后的车体加速度（底盘坐标系，已低通）
	chassis_speed->ultimate_date.imu_accel_chassis_x=chassis_speed->odom.imu_est.imu_acc_chassis[X_AXIS];
	chassis_speed->ultimate_date.imu_accel_chassis_y=chassis_speed->odom.imu_est.imu_acc_chassis[Y_AXIS];

	//打滑状态
	chassis_speed->ultimate_date.chassis_slip=chassis_speed->odom.slip_judge.slip;
	chassis_speed->ultimate_date.slip_ratio=chassis_speed->odom.slip_judge.slip_ratio;
	for(int i=0;i<4;i++)
	{
		chassis_speed->ultimate_date.wheel_slip[i]=chassis_speed->odom.slip_judge.wheel_slip[i];
	}
	chassis_speed->ultimate_date.raw_gimbal_v_x =
	     chassis_speed->ultimate_date.raw_chassis_v_x * arm_cos_f32(chassis_speed->mea_raw_data.big_yaw_diff_angle_in_rad)
	    -chassis_speed->ultimate_date.raw_chassis_v_y * arm_sin_f32(chassis_speed->mea_raw_data.big_yaw_diff_angle_in_rad);

	chassis_speed->ultimate_date.raw_gimbal_v_y =
	     chassis_speed->ultimate_date.raw_chassis_v_x * arm_sin_f32(chassis_speed->mea_raw_data.big_yaw_diff_angle_in_rad)
	    +chassis_speed->ultimate_date.raw_chassis_v_y * arm_cos_f32(chassis_speed->mea_raw_data.big_yaw_diff_angle_in_rad);

	chassis_speed->ultimate_date.fused_gimbal_v_x =
	     chassis_speed->ultimate_date.fused_chassis_v_x * arm_cos_f32(chassis_speed->mea_raw_data.big_yaw_diff_angle_in_rad)
	    -chassis_speed->ultimate_date.fused_chassis_v_y * arm_sin_f32(chassis_speed->mea_raw_data.big_yaw_diff_angle_in_rad);

	chassis_speed->ultimate_date.fused_gimbal_v_y =
	     chassis_speed->ultimate_date.fused_chassis_v_x * arm_sin_f32(chassis_speed->mea_raw_data.big_yaw_diff_angle_in_rad)
	    +chassis_speed->ultimate_date.fused_chassis_v_y * arm_cos_f32(chassis_speed->mea_raw_data.big_yaw_diff_angle_in_rad);
}
void Get_Small_Yaw_Base_Angle(small_yaw_angle_t *Small_Yaw_Base_Angle)
{
	Small_Yaw_Base_Angle->temp_yaw_ecd=Big_Yaw_Rx_Message.Small_Yaw_ecd;// > 4096 ?Big_Yaw_Rx_Message.Small_Yaw_ecd-8192 : Big_Yaw_Rx_Message.Small_Yaw_ecd;
	Small_Yaw_Base_Angle->small_yaw_front_ecd=Big_Yaw_Rx_Message.small_yaw_front_ecd;
	//获取大yaw数据
	Small_Yaw_Base_Angle->big_yaw_pos=yaw_motor_4310.POS;
	Small_Yaw_Base_Angle->big_yaw_fold_pos=BIG_YAW_FOLD_POS;
	//得到小yaw相对大yaw的差角，单位为度
	Small_Yaw_Base_Angle->small_yaw_diff_angle=(Small_Yaw_Base_Angle->small_yaw_front_ecd-Small_Yaw_Base_Angle->temp_yaw_ecd)/8192.0f*360.0f;
	if(Small_Yaw_Base_Angle->small_yaw_diff_angle>180.0f)
	{
		Small_Yaw_Base_Angle->small_yaw_diff_angle-= 360.0f;
	}
	else if(Small_Yaw_Base_Angle->small_yaw_diff_angle < -180.0f)
	{
		Small_Yaw_Base_Angle->small_yaw_diff_angle+=  360.0f;
	}
	//得到小yaw在大yaw坐标系下的值
	Small_Yaw_Base_Angle->small_yaw_total_val_in_big_yaw_system=INS.YawTotalAngle-Small_Yaw_Base_Angle->small_yaw_diff_angle;
	//
	Small_Yaw_Base_Angle->big_yaw_diff_rad=(Small_Yaw_Base_Angle->big_yaw_pos-Small_Yaw_Base_Angle->big_yaw_fold_pos);
	if(Small_Yaw_Base_Angle->big_yaw_diff_rad>PI)
	{
		Small_Yaw_Base_Angle->big_yaw_diff_rad-= 2*PI;
	}
	else if(Small_Yaw_Base_Angle->big_yaw_diff_rad < -PI)
	{
		Small_Yaw_Base_Angle->big_yaw_diff_rad+=2*PI;
	}
	Small_Yaw_Base_Angle->big_yaw_diff_angle=(Small_Yaw_Base_Angle->big_yaw_diff_rad/PI*180.0f);
}
void chassis_Detect(chassis_angle_judge * angle_judge)
{
	angle_judge->diff_angle=-(yaw_motor_4310.POS-BIG_YAW_FOLD_POS);
	if(angle_judge->diff_angle>PI)
	{
		angle_judge->diff_angle-=2*PI;
	}
	else if(angle_judge->diff_angle<-PI)
	{
		angle_judge->diff_angle+=2*PI;
	}
	//底盘回正判断：折叠完成且大yaw回到车头方向
	if(((Big_Yaw_Rx_Message.FOLD_GIMBAL_STATE==FOLDING) || (Big_Yaw_Rx_Message.FOLD_GIMBAL_STATE==FOLD))&&(toe_is_error(BOARD_TO_BOARD_TOE)==false))
	{
		if(fabs(angle_judge->diff_angle)<0.1)
		{
			angle_judge->back_cnt=HAL_GetTick()-angle_judge->back_time;
		}
		else
		{
			angle_judge->back_time=HAL_GetTick();
		}
		//防止小陀螺没有停的时候误检测
		if(angle_judge->back_cnt>1000)
		{
			angle_judge->if_chassis_back=true;
		}
		else
		{
			angle_judge->if_chassis_back=false;
		}
    }
	else
	{
		angle_judge->if_chassis_back=false;
		angle_judge->back_time=HAL_GetTick();
	}
	//
	if(chassis_real_move_get()==moving)
	{
		angle_judge->if_chassis_still=true;
	}
	else
	{
		angle_judge->if_chassis_still=false;
	}
}
void Big_Yaw_LED_Waring(warn_data_t *warninng)
{
	if(toe_is_error(DBUS_TOE)==false)
	{
		warninng->if_dbus_off_line=false;
	}
	else
	{
		warninng->if_dbus_off_line=true;
	}
	if(toe_is_error(BOARD_TO_BOARD_TOE)==false)
	{
		warninng->if_board_to_board_off_line=false;
	}
	else
	{
		warninng->if_board_to_board_off_line=true;
	}
    if(toe_is_error(NAVIGATION_TOE)==false)
	{
		warninng->if_nav_off_line=false;
	}
	else
	{
		warninng->if_nav_off_line=true;
	}
	warninng->if_motor_off_line=false;
	for(uint8_t j=CHASSIS_MOTOR1_TOE;j<BIG_YAW_GIMBAL_MOTOR_TOE;j++)
	{
		if(toe_is_error(j)==true && warninng->if_motor_off_line== false)
		{
			warninng->if_motor_off_line=true;
		}
	}
	//按通信状态选择灯效
	if(key_flag==0)
	{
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
			//板间通信掉线：红灯常亮
			warninng->led_color.ws2812_blue_number=0;
			warninng->led_color.ws2812_red_number=200;
			warninng->led_color.ws2812_green_number=0;
		}
		else if(warninng->if_dbus_off_line==true)
		{
			//遥控器掉线：黄灯常亮
			warninng->led_color.ws2812_blue_number=0;
			warninng->led_color.ws2812_red_number=200;
			warninng->led_color.ws2812_green_number=200;
		}
		else if(warninng->if_nav_off_line==true)
		{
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
		else
		{
			//正常：绿灯常亮
			warninng->led_color.ws2812_blue_number=0;
			warninng->led_color.ws2812_red_number=0;
			warninng->led_color.ws2812_green_number=200;
		}
    }
	else if(key_flag==1)
	{
		warninng->led_color.ws2812_blue_number=0;
		warninng->led_color.ws2812_red_number=0;
		warninng->led_color.ws2812_green_number=200;
	}
	else
	{
		warninng->led_color.ws2812_blue_number=0;
		warninng->led_color.ws2812_red_number=0;
		warninng->led_color.ws2812_green_number=0;
	}
	ws2812_show_number_DMA(warninng->led_color.ws2812_red_number,warninng->led_color.ws2812_green_number,warninng->led_color.ws2812_blue_number);
}
void Get_Chassis_Measure_data(measure_direction_t *mea_raw_data)
{
	//运行周期更新
	mea_raw_data->run_period=DWT_GetDeltaT(&mea_raw_data->last_cnt);
	if(mea_raw_data->run_period<=0.00005f || mea_raw_data->run_period>0.02f)
	{
		mea_raw_data->run_period=0.001f;
	}
	//获取大yaw相对于底盘的差角
	//mea_raw_data->big_yaw_diff_angle_in_rad=yaw_motor_4310.POS-BIG_YAW_FRONT_POS;
	mea_raw_data->big_yaw_diff_angle_in_rad=0;
	if(mea_raw_data->big_yaw_diff_angle_in_rad>PI)
	{
		mea_raw_data->big_yaw_diff_angle_in_rad-=2*PI;
	}
	else if(mea_raw_data->big_yaw_diff_angle_in_rad<-PI)
	{
		mea_raw_data->big_yaw_diff_angle_in_rad+=2*PI;
	}
	//大yaw坐标系下的原始速度
	mea_raw_data->big_yaw_w_raw=(INS.Gyro[Z]-BMI088.GyroOffset[Z]);
	if(mea_raw_data->big_yaw_w_raw<0.1)
	{
		mea_raw_data->big_yaw_w_raw=0;
	}
	//去除安装向心加速度
	mea_raw_data->accel_centr_x=(mea_raw_data->big_yaw_w_raw*mea_raw_data->big_yaw_w_raw)*IMU_MECHINE_OFFEST_X;
	mea_raw_data->accel_centr_y=(mea_raw_data->big_yaw_w_raw*mea_raw_data->big_yaw_w_raw)*IMU_MECHINE_OFFEST_Y;
	//
	mea_raw_data->big_yaw_accel_x_raw=(INS.Accel[X]-mea_raw_data->accel_centr_x);
	mea_raw_data->big_yaw_accel_y_raw=(INS.Accel[Y]-mea_raw_data->accel_centr_y);
	//此处可对角速度加一个低通滤波
	for(int i=0;i<4;i++)
	{
		mea_raw_data->steer_angle_speed[i]=steer_motor_6020[i].speed_rpm;
		mea_raw_data->steer_angle_err_in_ecd[i]=Chassis.steer_data[i].steer_tar_ecd-steer_motor_6020[i].ecd;
		if(mea_raw_data->steer_angle_err_in_ecd[i]>4096.0f)
		{
			mea_raw_data->steer_angle_err_in_ecd[i]-=8191.0f;
		}
		else if(mea_raw_data->steer_angle_err_in_ecd[i]<-4096.0f)
		{
			mea_raw_data->steer_angle_err_in_ecd[i]+=8191.0f;
		}
		mea_raw_data->steer_angle_err_in_angle[i]=(mea_raw_data->steer_angle_err_in_ecd[i]/8191.0f*360.0f);
		///转速
		mea_raw_data->chassis_motor_speed_rpm[i]=speed_motor_3508[i].speed_rpm;
		mea_raw_data->chassis_wheel_liner_speed_in_ms[i]=((float)mea_raw_data->chassis_motor_speed_rpm[i])*(2*PI*WHEEL_RADIUS)/(60.0f*REDUCE_RATE);
		mea_raw_data->chassis_sterr_diff_angle[i]=-(steer_motor_6020[i].ecd-mea_raw_data->steer_init_ecd[i]);
		if(mea_raw_data->chassis_sterr_diff_angle[i]>4096.0f)
		{
			mea_raw_data->chassis_sterr_diff_angle[i]-=8191.0f;
		}
		else if(mea_raw_data->chassis_sterr_diff_angle[i]<-4096.0f)
		{
			mea_raw_data->chassis_sterr_diff_angle[i]+=8191.0f;
		}
		mea_raw_data->chassis_steer_diff_angle_in_rad[i]=mea_raw_data->chassis_sterr_diff_angle[i]/8191.0*2.0f*PI;
		//
	}
	//相对速度
	mea_raw_data->chassis_relative_w=yaw_motor_4310.VEL;
	//绝对速度
	mea_raw_data->chassis_abs_w=mea_raw_data->chassis_relative_w+mea_raw_data->big_yaw_w_raw;
    float gravity_body[3]={0.0f,0.0f,0.0f};
	const float gravity_earth[3]={0.0f,0.0f,GRAVITE_VAL_IN_WUHAN};
	if((INS.q[0]*INS.q[0]+INS.q[1]*INS.q[1]+INS.q[2]*INS.q[2]+INS.q[3]*INS.q[3])>0.5f)
	{
		//去除重力影响
		EarthFrameToBodyFrame(gravity_earth,gravity_body,INS.q);
		mea_raw_data->big_yaw_accel_except_gravity_x=mea_raw_data->big_yaw_accel_x_raw-gravity_body[X];
		mea_raw_data->big_yaw_accel_except_gravity_y=mea_raw_data->big_yaw_accel_y_raw-gravity_body[Y];
	}
}
//float tar_yaw;
//void Vision_tar_updata(yaw_get_reference_t *get_ref)
//{
//	get_ref->run_cycle_period=DWT_GetDeltaT(&get_ref->time_cnt);
//	get_ref->vision_tar_now_yaw_angle=tar_yaw;
//	get_ref->vision_tar_now_yaw_rad=get_ref->vision_tar_now_yaw_angle/180.0f*PI;
//	//temp_yaw_delta
//	get_ref->vision_tar_vel_yaw_now=(get_ref->vision_tar_now_yaw_rad-get_ref->vision_tar_last_yaw)/get_ref->run_cycle_period;
//	//
//	get_ref->vision_tar_accel_w_now=(get_ref->vision_tar_vel_yaw_now-get_ref->vision_tar_vel_yaw_last)/get_ref->run_cycle_period;
//
//	get_ref->vision_tar_vel_yaw_last=get_ref->vision_tar_vel_yaw_now;
//	//
//	get_ref->vision_tar_previous_yaw=get_ref->vision_tar_last_yaw;
//	get_ref->vision_tar_last_yaw=get_ref->vision_tar_now_yaw_rad;
//}
void User_Key_Call_Bcak()
{
	if_open= ! if_open;
	key_flag++;
	if(key_flag >=3)
	{
		key_flag=0;
	}
}
/**
 * @brief 自定义浮点数绝对值函数(高效实现)
 * @param x 需要计算绝对值的浮点数
 * @return x的绝对值
 */
float my_fabsf(float x)
{
    union
    {
        float f;
        unsigned int u;
    } converter;

    converter.f = x;
    // 清除符号位(第31位)
    converter.u &= 0x7FFFFFFF;
    return converter.f;
}
float Odom_Wheel_Weight(float steer_speed,float err_angle)
{
	//steer_err = Limit_To_180(steer_motor_6020[i].angle_set - steer_motor_6020[i].angle_now);
	return 1.0f / (1.0f + CHASSIS_ODOM_STEER_SPEED_PENALTY * my_fabsf(steer_speed)) / (1.0f + CHASSIS_ODOM_STEER_ERR_PENALTY * my_fabsf(err_angle));
}
void Wait_Ins_Task_Init(void)
{

	if (xEventGroupWaitBits(system_event, IMU_TASK_READY|CAN_QUEUE_IF_CREATED, pdFALSE, pdTRUE, portMAX_DELAY) == 0)
    {
        Error_Handler();
    }
    /* 二值信号量只有一个令牌，但 System_Up_Data / Big_Yaw 两个任务都在等，
       取到后立刻归还，后面的等待者才能一起放行 */
   // xSemaphoreGive(imu_if_init);
}
