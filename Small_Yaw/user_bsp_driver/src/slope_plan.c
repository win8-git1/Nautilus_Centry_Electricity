#include "slope_plan.h"
#include "string.h"
#include "math.h"
void slope_init(slope_t *slope_test,float increase_val,float decrease_val,float init_ultimate_tar)
{
	memset(slope_test,0,sizeof(*slope_test));
	slope_test->max_speed_decrease=decrease_val;
	slope_test->max_speed_increase=increase_val;
//	slope_test->ultimate_tar=init_ultimate_tar;
//	slope_test->real_time_tar=slope_test->ultimate_tar;
}
float temp=0;

void slope_cal(slope_t * slope_cal,float tar_val)
{
	//kkk++;
	slope_cal->ultimate_tar=tar_val;
	if(slope_cal->now_measure>0.0f)
	{
		//大于测量值，正向加速
		if(	slope_cal->ultimate_tar>slope_cal->now_measure)
		{
			if(fabs(slope_cal->ultimate_tar-slope_cal->now_measure) >slope_cal->max_speed_increase)
			{
				slope_cal->real_time_tar+=slope_cal->max_speed_increase;
							//	temp+=slope_cal->max_speed_increase;
			}
			else
			{
				slope_cal->real_time_tar=slope_cal->ultimate_tar;
			}
		}
		//小于测量值： 反向减速
		else if(slope_cal->ultimate_tar < slope_cal->now_measure)
		{
			if(fabs(slope_cal->ultimate_tar-slope_cal->now_measure) >slope_cal->max_speed_decrease)
			{

				slope_cal->real_time_tar-=slope_cal->max_speed_decrease;
							//	temp-=slope_cal->max_speed_increase;

			}
			else
			{
				slope_cal->real_time_tar=slope_cal->ultimate_tar;
			}
		}
//		else
//		{
//			slope_cal->real_time_tar=slope_cal->ultimate_tar;
//		}
	}
	else if(slope_cal->now_measure<0.0f)
	{
		//当前值为负数
		//目标值大于反馈值时正向减速
		if(	slope_cal->ultimate_tar>slope_cal->now_measure)
		{
			if(fabs(slope_cal->ultimate_tar-slope_cal->now_measure) >slope_cal->max_speed_decrease)
			{
				slope_cal->real_time_tar+=slope_cal->max_speed_decrease;
								//temp+=slope_cal->max_speed_increase;

			}
			else
			{
				slope_cal->real_time_tar=slope_cal->ultimate_tar;
			}
		}
		//目标值小于当前值： 反向加速
		else if(slope_cal->ultimate_tar < slope_cal->now_measure)
		{
			if(fabs(slope_cal->ultimate_tar-slope_cal->now_measure) >slope_cal->max_speed_increase)
			{
				slope_cal->real_time_tar-=slope_cal->max_speed_increase;
							//temp-=slope_cal->max_speed_increase;

			}
			else
			{
				slope_cal->real_time_tar=slope_cal->ultimate_tar;
			}
		}
//		else
//		{
//			slope_cal->real_time_tar=slope_cal->ultimate_tar;

//		}
	}
	else
	{
		temp++;
		if(slope_cal->ultimate_tar>slope_cal->now_measure)
		{
			if(fabs(slope_cal->ultimate_tar-slope_cal->now_measure) >slope_cal->max_speed_increase)
			{
				slope_cal->real_time_tar+=slope_cal->max_speed_increase;
			//	temp+=slope_cal->max_speed_increase;
			}
			else
			{
				slope_cal->real_time_tar=slope_cal->ultimate_tar;
			}
		}
		else if (slope_cal->ultimate_tar < slope_cal->now_measure)
		{
			if(fabs(slope_cal->ultimate_tar-slope_cal->now_measure) >slope_cal->max_speed_increase)
			{
				slope_cal->real_time_tar-=slope_cal->max_speed_increase;
			//	temp-=slope_cal->max_speed_increase;
			}
			else
			{
				slope_cal->real_time_tar=slope_cal->ultimate_tar;
			}
		}
//		else 
//		{
//			slope_cal->real_time_tar=slope_cal->ultimate_tar;
//		}
	}
	slope_cal->now_measure=slope_cal->real_time_tar;
}