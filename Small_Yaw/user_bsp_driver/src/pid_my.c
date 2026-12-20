#include "pid_my.h"
#include "main.h"
#if  USE_DWT_CNT
#include "bsp_dwt.h"
#endif
//fuzzy_pid
#include "string.h"
feed_forward Feed_forward;
//PID初始化
void my_pid_init(pid_alg *pid,float kp,float ki,float kd ,float iout_max,float tot_out_max)
{
	pid->kp=kp;
	pid->ki=ki;
	pid->kd=kd;

	pid->tot_out_max=tot_out_max;
	pid->i_out_max=iout_max;

	pid->pout =0;
	pid->iout =0;
	pid->dout =0;
	pid->err[0]=0;
	pid->err[1]=0;
	pid->err[2]=0;
	pid->fed=0;
	pid->set=0;

	pid->tot_out=0;
	pid->DWT_CNT=0;
	pid->dt=0;
	#if  USE_DWT_CNT
	pid->DWT_CNT=DWT->CYCCNT;
	#endif
}
//void(pid)
//{
//}
//位置式PID
float my_pid_alg(pid_alg *pid , fp32 get,fp32 set )
{
	pid->fed=get;
    pid->set=set;

	#if USE_DWT_CNT
	pid->dt=DWT_GetDeltaT(&pid->DWT_CNT);
	#else
	pid->dt=0.001;
	#endif
	//保证运行周期正确
	if(pid->dt>0.02 || pid->dt<0.00002)
	{
		pid->dt=0.001;
	}
	//记录当前误差
	pid->err[0]=pid->set-pid->fed;
	//比例项
	pid->pout=pid->kp*pid->err[0];
	//积分项
	pid->iout+=pid->ki*(pid->err[0]+pid->err[1])/2*pid->dt;
	OUT_LIMIT(pid->iout,pid->i_out_max);
	//微分项
	pid->dout=pid->kd*(pid->err[0] - pid->err[1])/pid->dt;
	//pid总输出
	pid->tot_out=pid->pout + pid->iout + pid->dout;
	OUT_LIMIT(pid->tot_out,pid->tot_out_max);
	//记录上两次误差
	pid->err[2]=pid->err[1];
	pid->err[1]=pid->err[0];
	return pid->tot_out;
}
//增量式PID
float pid_increase (pid_alg *pid , fp32 get,fp32 set)
{
	pid->fed=get;
	pid->set=set;

	pid->err[0]=pid->set-pid->fed;
	//
	pid->inc_pout=pid->kp*(pid->err[0]-pid->err[1]);
	//
	pid->inc_iout=pid->ki*pid->err[0]*pid->dt;
	//
	pid->inc_dout=pid->kd*(pid->err[0]-2*pid->err[1]+pid->err[2])/pid->dt;
	//
	pid->inc_tot_out=(pid->inc_pout+pid->inc_iout+pid->inc_dout);
	pid->tot_out+=pid->inc_tot_out;
	if(pid->tot_out>pid->tot_out_max)
	{pid->tot_out=pid->tot_out_max;
	}
	if(pid->tot_out < -pid->tot_out_max)
	{pid->tot_out = - pid->tot_out_max;
	}
	pid->err[2]=pid->err[1];
	pid->err[1]=pid->err[0];

	return pid->tot_out;
}
void feed_forward_init(feed_forward * feed,float ka,float kb,float out_put_max)
{
	memset(feed,0,sizeof(*feed));
	feed->k_a=ka;
	feed->k_b=kb;
	feed->out_put_max=out_put_max;
}
float feed_forward_calculate(feed_forward * feed,float expect_tar)
{

	feed->expect_derivative[0]=expect_tar;

	feed->feed_forward_output=feed->k_a*(feed->expect_derivative[0]-feed->expect_derivative[1])+ \
	                          feed->k_b*(feed->expect_derivative[0]-2*feed->expect_derivative[1]+feed->expect_derivative[2]);
	OUT_LIMIT(feed->feed_forward_output,feed->out_put_max);

	feed->expect_derivative[2]=	feed->expect_derivative[1];
	feed->expect_derivative[1]= feed->expect_derivative[0];
	return (feed->feed_forward_output);
}
float Gravity_compensation(float pitch_angle)
{
  float compensation_output;
//  if(pitch_angle>0)
//  {
    compensation_output=-0.8f*cos((pitch_angle)/57.3f);
//  }
//  else compensation_output=0;
//  compensation_output=gimbal_gravity*Lever_arm*cos(pitch_angle/57.3);
//  compensation_output=Gravity_torque*cos(pitch_angle/57.3);
  return compensation_output;
}
void first_order_filter_init(first_order_filter_type_t *first_order_filter_type, float frame_period, const float num)
{
    first_order_filter_type->frame_period = frame_period;
    first_order_filter_type->num = num;
    first_order_filter_type->input = 0.0f;
    first_order_filter_type->out = 0.0f;
}

/**
  * @brief          一阶低通滤波计算
  * @author         RM
  * @param[in]      一阶低通滤波结构体
  * @param[in]      间隔的时间，单位 s
  * @retval         返回空
  */
void first_order_filter_cali(first_order_filter_type_t *first_order_filter_type, float input)
{
	first_order_filter_type->last_out = first_order_filter_type->out;
    first_order_filter_type->input = input;
    first_order_filter_type->out =
    first_order_filter_type->num / (first_order_filter_type->num + first_order_filter_type->frame_period) * first_order_filter_type->out +
	first_order_filter_type->frame_period / (first_order_filter_type->num + first_order_filter_type->frame_period) * first_order_filter_type->input;
//					first_order_filter_type->input * first_order_filter_type->num[0]+(1-first_order_filter_type->num[0])*first_order_filter_type->last_out;
}
