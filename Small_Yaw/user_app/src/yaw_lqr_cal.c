#include "yaw_lqr_cal.h"
float gimbal_lqr_ctrl_cal
	(
		lqr_control_t  *lqr_ctrl,
		yaw_lqr_cfg_t  *lqr_cfg,
		yaw_ref_data_t *ref,
		yaw_mea_data_t *mear,
		lqr_out_t  *system_in
	)
{
	lqr_ctrl->angle_err=ref->theat_ref-mear->mear_angle_in_rad;
	lqr_ctrl->vel_err=ref->vel_ref-mear->mear_vel_in_rad_s;
	//
	system_in->angle_circle_torque=lqr_cfg->k_angle_gain*lqr_ctrl->angle_err;
	system_in->vel_circle_torque=lqr_cfg->k_vel_gain*lqr_ctrl->vel_err;
	//
	system_in->lqr_set_torque=system_in->angle_circle_torque+system_in->vel_circle_torque;
	//加速度前馈
	system_in->accel_feed_forward=lqr_cfg->J_kg_m2*ref->accel_ref;
	//速度前馈
	system_in->vel_feed_forward=lqr_cfg->B*ref->vel_ref;
	system_in->total_feed_forward=system_in->vel_feed_forward+system_in->accel_feed_forward;
	system_in->torque_set_i+=lqr_cfg->k_i*lqr_ctrl->angle_err;
	
	system_in->ultimate_set_torque=system_in->lqr_set_torque+system_in->total_feed_forward+system_in->torque_set_i;
	lqr_ctrl->torque_change_rate=(system_in->ultimate_set_torque-system_in->last_torque_set)/lqr_ctrl->cal_period;
	lqr_ctrl->torque_inc_max_val=lqr_ctrl->cal_period*lqr_cfg->torque_change_rate_limit;
	
	if(lqr_ctrl->torque_change_rate>lqr_cfg->torque_change_rate_limit)
	{
		system_in->ultimate_set_torque=system_in->last_torque_set+lqr_ctrl->torque_inc_max_val;
	}
	else if(lqr_ctrl->torque_change_rate< -lqr_cfg->torque_change_rate_limit)
	{
		system_in->ultimate_set_torque=system_in->last_torque_set-lqr_ctrl->torque_inc_max_val;
	}
    LQR_OUT_LIMIT(system_in->ultimate_set_torque,lqr_cfg->tau_max_limit);
	system_in->last_torque_set=system_in->ultimate_set_torque;
}