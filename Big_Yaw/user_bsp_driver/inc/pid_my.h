#ifndef __PID_MY_H
#define __PID_MY_H
#include "struct_typedef.h"
#include "main.h"
#include "Can_Receive.h"
//#include "INS_task.h"
/*****pid初?嬪寲式时要传入的参数，表示是否?筽id进?屼紭鍖?*****/
#define NO_IMPROVEMENT 0  //不进行优鍖? 对应优化枚举涓?鐨?0
#define GRAVITY_COMP 1  //重力补偿
#define FUZZY_CAL 2     //模糊鑷?适应pid
//
#define PITCH_INIT_ANGLE 5
#define KT 1
#define MASS 0.4
#define G 9.8
#define LENTH 0.2

//
#define NB -3
#define NM -2
#define NS -1
#define ZER0 0
#define PS 1
#define PM 2
#define PB 3
#define MECHANY_LIMIT(OUT,MAX,MIN)\
{\
	if(OUT>MAX)\
	{\
		OUT=MAX;\
	}\
	else if(OUT<MIN)\
	{\
		OUT=MIN;\
	}\
}
#define OUT_LIMIT(OUT,OUT_MAX) \
{                              \
	if(OUT>OUT_MAX)              \
	{OUT=OUT_MAX;                \
	}                            \
	else if(OUT<-OUT_MAX)         \
	{OUT=-OUT_MAX;                \
	}                             \
}
#define DM_over_zero(FED,SET)\
{\
	if(SET-FED>3.14)       	 \
	{                            \
		SET-=6.28;  	  \
	}					\
	else if(SET-FED< -3.14 )      	   \
	{\
		SET+=6.28;         \
	}  \
}
#define DM_FOLLOW_over_zero(FED,SET)\
{\
	if(SET-FED>180.0f)       	 \
	{                            \
		SET-=360.0f;  	  \
	}					\
	else if(SET-FED< -180.0f )      	   \
	{\
		SET+=360.0f;         \
	}  \
}
//大疆杩?0处理
#define dj_over_zero(ACTUAL,SET) \
{                                   \
	if(SET-ACTUAL>4096)       	 \
	{                            \
		ACTUAL+=8191;  	  \
	}					\
	else if(SET-ACTUAL< -4096)       	   \
	{   \
		ACTUAL-=8191;         \
	}                                        \
}
//陀螺仪杩?0处理
#define bmi_over_zero(FED,TAR) \
{                                  \
	if((TAR-FED)>180)					\
	{                          \
		FED+=360;                \
	}                           \
	else if((TAR-FED)<-180)     \
	{                            \
		FED-=360;               \
	}\
}
typedef  struct
{
    float input;        //输入数据
    float out;          //滤波输出的数据
    float num;          //滤波参数
    float frame_period; //滤波的ʱ间间隔 单λ s
	float last_out;
} first_order_filter_type_t;
typedef enum
{
	NO_IMPROVE =0,
	GRAVITY_COMPENSATE=1,
	FUZZY_PID=2

}pid_improve;
typedef struct
{
	float k_a;
	float k_b;
	float expect_derivative[3];
	float feed_forward_output;
	float out_put_max;
}feed_forward;
typedef enum pid
{
	POS_MODE=0,
	INC_MODE=1

}PID_MODE;
typedef struct
{
	fp32 kp;
    fp32 ki;
	fp32 kd;
	fp32 i_out_max;
	fp32 tot_out_max;

	fp32 set;
	fp32 fed;

	fp32 pout;
	fp32 iout;
	fp32 dout;
	fp32 tot_out;

	fp32 err[3];
	//增量式pid
	fp32 inc_pout;
	fp32 inc_iout;
	fp32 inc_dout;
	fp32 inc_tot_out;
	float dt;
	float DWT_CNT;
	PID_MODE PID_MODE;
	pid_improve pid_Improve ;

} pid_alg;
//前??
extern feed_forward Feed_forward;
void feed_forward_init(feed_forward * feed,float ka,float kb,float out_put_max);
float feed_forward_calculate(feed_forward * feed,float expect_tar);
//
void my_pid_init(pid_alg *pid,float kp,float ki,float kd ,float iout_max,float tot_out_max);
float my_pid_alg(pid_alg *pid,fp32 fed,fp32 set);
float pid_increase (pid_alg *pid , fp32 get,fp32 set );
//fp32 over_zero(fp32 actual,fp32 set);
void p_stay(fp32 *tar,fp32 *rc);
float gravity_compensate(float dif_angle);
void first_order_filter_cali(first_order_filter_type_t *first_order_filter_type, float input);
void first_order_filter_init(first_order_filter_type_t *first_order_filter_type, float frame_period, const float num);
#endif
