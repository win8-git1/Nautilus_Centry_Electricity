#ifndef SLOPE_PLAN_H
#define SLOPE_PLAN_H
#include "main.h"
typedef struct
{
	float max_speed_increase; //最大增长限幅
	float max_speed_decrease; //最大减小限幅

	float ultimate_tar;
	float last_time_tar;
	float real_time_tar;
}slope_t;
//
extern void slope_init(slope_t *slope_test,float increase_val,float decrease_val,float init_ultimate_tar);
extern void slope_cal(slope_t * slope_cal,float tar_val);
#endif
