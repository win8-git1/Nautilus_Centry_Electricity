#include "power_control.h"
#include "math.h"
#include "bsp_transmit.h"
#include "pid_my.h"
#include "chassis_ctrl.h"
#include "referee.h"
#define STEER_CHASSIS 0
//#define OMNI_CHASSIS
pid_alg buffer_pid;
chassis_power_limit_t Chassis_power_limit;
void Chassis_Power_Control_init(chassis_power_limit_t * Power_init)
{
	Power_init->chassis_up_limit=robot_status.chassis_power_limit;
	Power_init->Steer_Power_Scale=1;
	my_pid_init(&buffer_pid,0.5,0,0,0,30);
}
/*
*param Power:底盘功率限制结构体指针
*param speed_current: 四个轮向电机的电流
*param steer_current: 四个舵向电机的电流   (全向底盘给零)
*/
void Chassis_Power_Limit(chassis_power_limit_t *Power)
{
	//每次初始化当前总功率消耗
    Power->current_steer_power_consumption=0;
	Power->current_speed_power_consumption=0;
	//比例
	Power->Speed_Power_Scale=1.0f;
	//实时更新底盘缓冲功率
	//Power->chassis_buffer_energy =power_heat_data.buffer_energy;
   // Power->chassis_up_limit=robot_status.chassis_power_limit;

	Power->chassis_buffer_energy =0;
    Power->chassis_up_limit=100;
	//获得当前可用功率，pid,注意 能量的导数是功率，而pid的返回值整就是目标值的一阶导
	Power->Chassis_available_power_no_cuper_cap = Power->chassis_up_limit-my_pid_alg(&buffer_pid,Power->chassis_buffer_energy,30);   //计算当前可用功率
	//SuperCAP.cap_v=0;//有无超电都没必要写，无超电写上更保险
	if(SuperCAP.cap_v>13.5f)
	{
		Power->Chassis_available_power = Power->Chassis_available_power_no_cuper_cap ;
	}
	else
	{
		Power->Chassis_available_power = Power->Chassis_available_power_no_cuper_cap;//没有超电时
	}
	/******以下为舵向电机数据处理*****/
	Power->Steer_Power_available =Power->Chassis_available_power * 0.8f;
	//预测舵向电机的功率消耗
	//27赛季新规舵向电机不计入底盘功率限制的计算，但由于DJI规则每年都变，这里保留舵电机的限制代码，需要时修改宏定义即可
    #if STEER_CHASSIS
	for(int i=0;i<4;i++)
	{
		Power->steer_motor_consumption[i]= MOTOR_6020_KP *Chassis.steer_data[i].steer_current * steer_motor_6020[i].speed_rpm +
		                                   MOTOR_6020_KT *Chassis.steer_data[i].steer_current * Chassis.steer_data[i].steer_current+
		                                   MOTOR_6020_KV * steer_motor_6020[i].speed_rpm * steer_motor_6020[i].speed_rpm+
		                                   MOTOR_6020_CONSTANT;
		if(Power->steer_motor_consumption[i]<0)
		{
			continue;
		}
		Power->current_steer_power_consumption += Power->steer_motor_consumption[i];
	}
	if(Power->current_steer_power_consumption > Power->Steer_Power_available )
	{
		Power->Steer_Power_Scale = Power->Steer_Power_available / Power->current_steer_power_consumption;
		Power->current_steer_power_consumption= Power->Steer_Power_available;
		for(char i=0;i<4;i++)
		{
			Power->steer_motor_corrected_power[i] = Power->steer_motor_consumption[i] * Power->Steer_Power_Scale;
			if(Power->steer_motor_corrected_power[i] < 0)
			{
				continue;
			}
			Power->b= MOTOR_6020_KP * steer_motor_6020[i].speed_rpm;
			Power->c= MOTOR_6020_KV * steer_motor_6020[i].speed_rpm * steer_motor_6020[i].speed_rpm -Power->steer_motor_corrected_power[i]+MOTOR_6020_CONSTANT;
			Power->a= MOTOR_6020_KT;
			if(Power->delta_steer>0)
			{
				if(Chassis.steer_data[i].steer_current>=0)
				{
					float temp_current = (-Power->b + sqrtf(Power->b * Power->b - 4 * Power->a * Power->c ))/(2 * Power->a);
					if(temp_current > 16000)
					{
						Chassis.steer_data[i].steer_current = 16000;
					}
					else
					{
						Chassis.steer_data[i].steer_current = temp_current;
					}
				}
				else
				{
					float temp_current = (-Power->b - sqrtf(Power->b * Power->b - 4 * Power->a * Power->c ))/(2 * Power->a);
					if(temp_current < -16000)
					{
						Chassis.steer_data[i].steer_current = -16000;
					}
					else
					{
						Chassis.steer_data[i].steer_current = temp_current;
					}
				}
			}
		}
	}
    #endif
	// else
	// {

	// }
	/********以下为轮向电机数据处理*********/
	//轮向电机可用功率
	Power->Speed_Power_available = Power->Chassis_available_power- Power->current_steer_power_consumption-3;
	if(Power->Speed_Power_available<0)
	{
		Power->Speed_Power_available=0;
	}
	for(int i=0;i<4;i++)
	{
		Power->speed_motor_consumption[i]= MOTOR_3508_KP * Chassis.wheel_data[i].speed_current* speed_motor_3508[i].speed_rpm +
		                                   MOTOR_3508_KT * Chassis.wheel_data[i].speed_current* Chassis.wheel_data[i].speed_current+
		                                   MOTOR_3508_KV * speed_motor_3508[i].speed_rpm * speed_motor_3508[i].speed_rpm+
		                                   MOTOR_3508_CONSTANT;
		if(Power->speed_motor_consumption[i]<0)
		{
			continue;
		}
		Power->current_speed_power_consumption += Power->speed_motor_consumption[i];	//得到轮向电机的总功率消耗
	}
	if(Power->current_speed_power_consumption > Power->Speed_Power_available)
	{
		Power->Speed_Power_Scale = Power->Speed_Power_available / Power->current_speed_power_consumption;
		for(char i=0;i<4;i++)
		{
			Power->speed_motor_corrected_power[i] = Power->speed_motor_consumption[i] * Power->Speed_Power_Scale;
			if(Power->speed_motor_corrected_power[i] < 0)
			{
				continue;
			}
			Power->b= MOTOR_3508_KP * speed_motor_3508[i].speed_rpm;
			Power->c= MOTOR_3508_KV
			        * speed_motor_3508[i].speed_rpm
					* speed_motor_3508[i].speed_rpm
					-Power->speed_motor_corrected_power[i]
					+ MOTOR_3508_CONSTANT;
			Power->a= MOTOR_3508_KT;
			Power->delta_speed=(Power->b * Power->b - 4 * Power->a * Power->c);
			//求根公式，得到修正后的电流限制值
			//保证有实数根
			if(Power->delta_speed>0)
			{
				if(Chassis.wheel_data[i].speed_current>=0)
				{
					float temp_current = (-Power->b + sqrtf(Power->delta_speed))/(2 * Power->a);

					if(temp_current >16000)
					{
						Chassis.wheel_data[i].speed_current = 16000;
					}
					else
					{
						Chassis.wheel_data[i].speed_current = temp_current;
					}
				}
				else
				{ 
					float temp_current = (-Power->b - sqrtf(Power->delta_speed))/(2 * Power->a);
					if(temp_current < -16000)
					{
						Chassis.wheel_data[i].speed_current = -16000;
					}
					else
					{
						Chassis.wheel_data[i].speed_current = temp_current;
					}
				}
		    }
		}
	}
}
uint8_t cap_state = 0;
float input_power = 0;		 // input power from battery (referee system)
float chassis_max_power_t;
//uint8_t cap_state = 0;
//float input_power = 0;		 // input power from battery (referee system)
/**
* @description: 有超电的底盘功率限制
* @brief:对于底盘的电机功率使用进行控制，以更好的控制车体功率
* @return none
Pm=CTIcmdω+k1ω2+k2Icmd2
*/
float get_power;
float remain_power;
void chassis_power_limit_set(void)
{
    uint16_t max_power_limit = 40;//最大功率初始化
    fp32 chassis_max_power = 0;
    fp32 chassis_steer_powe=0.0f;//舵轮的功率
    fp32 chassis_remain_power=0;//扣去舵轮的功率,剩余的轮向功率

    float initial_steer_power[4];
    float initial_give_power[4]; // initial power from PID calculation
    float initial_total_steer_power = 0;
    float initial_total_power = 0;
    fp32 scaled_give_power[4];
    int steer_power;
    fp32 chassis_power = 0.0f;
    fp32 chassis_power_buffer = 0.0f;

    //	fp32 toque_coefficient = 1.99688994e-6f; // (20/16384)*(0.3)*(187/3591)/9.55
    //	fp32 a = 1.23e-07;						 // k1
    //	fp32 k2 = 1.453e-07;					 // k2
    //	fp32 constant = 4.081f;


    chassis_power=100.0f;
    chassis_power_buffer=power_heat_data.buffer_energy;//缓冲功率


    max_power_limit =robot_status.chassis_power_limit;         //哨兵为100,其他车体根据裁判系统功率填入数据


	input_power = max_power_limit- my_pid_alg(&buffer_pid ,chassis_power_buffer ,30); ;//计算出的此时可用的功率

	//

   // SuperCAP.cap_v=0;//超电的电压，没有超电就填0，有超电注掉这一行


    //根据自己代码什么时候用超电什么时候cap_state为1,

	if(SuperCAP.cap_v >= 13.5f)
	{
        if(robot_status.chassis_power_limit<40)
        {
            chassis_max_power = input_power + 20;
        }
        else
        {
            chassis_max_power = input_power + 60;
        }
	}
	else
	{
		chassis_max_power = input_power;
	}
    chassis_max_power_t=chassis_max_power;
    // for(int i = 0;i < 4;i++)
    // {
    //     initial_steer_power[i]= motor_6020_kp*AGV_steer_motor[i].speed_rpm*Chassis.steer_data[i].steer_current
    //                         +motor_6020_kw*AGV_steer_motor[i].speed_rpm*AGV_steer_motor[i].speed_rpm
    //                         +motor_6020_ki*Chassis.steer_data[i].steer_current*Chassis.steer_data[i].steer_current+motor_6020_constant;

    // if(initial_steer_power<0)
    // {
    //     continue;
    // }

    //     initial_total_steer_power+=initial_steer_power[i];
    // }

    // //  if(chassis.speed_in.wz!=0)
    // //  {
    // steer_power=chassis_max_power*0.8;
    // //  }
    // //  else steer_power=chassis_max_power*0.8 ;
    // get_power=initial_total_steer_power;
    // if (initial_total_steer_power > steer_power) // 判断是否超过最大舵向功率
    // {


    // fp32 power_scale = steer_power / initial_total_steer_power;
    // initial_total_steer_power=steer_power;
    // for (uint8_t i = 0; i < 4; i++)
    // {
    //     scaled_give_power[i] = initial_steer_power[i] * power_scale; // get scaled power
    //     if (scaled_give_power[i] < 0)
    //     {
    //         continue;
    //     }

    //     fp32 b = motor_6020_kp * AGV_steer_motor[i].speed_rpm;
    //     fp32 c = motor_6020_kw * AGV_steer_motor[i].speed_rpm * AGV_steer_motor[i].speed_rpm - scaled_give_power[i] + motor_6020_constant;

    //     if (Chassis.steer_data[i].steer_current > 0) // Selection of the calculation formula according to the direction of the original moment
    //     {
    //         fp32 temp = (-b + sqrt(b * b - 4 * motor_6020_ki * c)) / (2 * motor_6020_ki);
    //         if (temp > 16000)
    //         {
    //             Chassis.steer_data[i].steer_current = 16000;//max_current_out 16384
    //         }
    //         else
    //             Chassis.steer_data[i].steer_current = temp;
    //     }
    //     else
    //     {
    //         fp32 temp = (-b - sqrt(b * b - 4 * motor_6020_ki * c)) / (2 * motor_6020_ki);
    //         if (temp < -16000)
    //         {
    //             Chassis.steer_data[i].steer_current = -16000;
    //         }
    //         else
    //             Chassis.steer_data[i].steer_current = temp;
    //     }
    // }
		//}



    //因为6020预测准确率没有3508好，加上只用第一个电机的数据拟合其他的参数，肯定会不准，在这里预留5w来做抵消误差
    chassis_remain_power=chassis_max_power-initial_total_steer_power-3;
    remain_power=chassis_remain_power;
    if(chassis_remain_power<0)
    {
        chassis_remain_power=0;
    }
	for(int i = 0;i < 4;i++)
	{
		initial_give_power[i] =  Chassis.wheel_data[i].speed_current* motor_3508_kp * speed_motor_3508[i].speed_rpm +
										motor_3508_kw * speed_motor_3508[i].speed_rpm * speed_motor_3508[i].speed_rpm +
										motor_3508_ki * Chassis.wheel_data[i].speed_current * Chassis.wheel_data[i].speed_current+ motor_3508_constant;
	    if(initial_give_power[i] < 0) // negative power not included (transitory)
		{
		  continue;
		}
		initial_total_power += initial_give_power[i];
	}
    if (initial_total_power > chassis_remain_power) // 判断是否超过最大轮向功率
    {
        fp32 power_scale = chassis_remain_power / initial_total_power;
        for (uint8_t i = 0; i < 4; i++)
        {
            scaled_give_power[i] = initial_give_power[i] * power_scale; // get scaled power
            if (scaled_give_power[i] < 0)
            {
                continue;
            }

            fp32 b = motor_3508_kp * speed_motor_3508[i].speed_rpm;
            fp32 c = motor_3508_kw * speed_motor_3508[i].speed_rpm * speed_motor_3508[i].speed_rpm - scaled_give_power[i] + motor_3508_constant;

            if (Chassis.wheel_data[i].speed_current > 0) // Selection of the calculation formula according to the direction of the original moment
            {
                fp32 temp = (-b + sqrt(b * b - 4 * motor_3508_ki * c)) / (2 * motor_3508_ki);
                if (temp > 16000)
                {
                    Chassis.wheel_data[i].speed_current = 16000;//max_current_out 16384
                }
                else
                {
                    Chassis.wheel_data[i].speed_current = temp;
                }
            }
            else
            {
                fp32 temp = (-b - sqrt(b * b - 4 * motor_3508_ki * c)) / (2 * motor_3508_ki);
                if (temp < -16000)
                {
                    Chassis.wheel_data[i].speed_current = -16000;
                }
                else
                {
                    Chassis.wheel_data[i].speed_current = temp;
                }
            }
        }
    }
}
