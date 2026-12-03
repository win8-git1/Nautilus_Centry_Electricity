/**
 ******************************************************************************
 * @file    yaw_auto_lqr_eso_controller.h
 * @school  南京理工大学（NJUST）
 * @author  戴子轩
 * @email   daizeming24@gmail.com
 * @date    2026/5/16
 * @brief   Standalone yaw auto-aim LQR-ESO controller matching the math summary.
 * //
 * @LastEditors: 赵立祥
 * @school  武汉工程大学（Nautilus）
 * @LastEditTime: 2026-10-17 
 * @Telephone: 13356347292
 * @QQ: 1637938206
 * @Description: 基于南理工来源的云台单yawlqr自瞄算法进行适配和修改
 * 
 * Copyright (c) 2023 by ${git_name_email}, All Rights Reserved. 
 */
 /*
 * This pair is a documentation companion for yaw-auto-lqreso-math-summary.docx.
 * It keeps only the continuous-time reference tracking, feedforward, LQR,
 * third-order ESO, disturbance compensation, torque limit, and slew limit chain.
 ******************************************************************************
 */

#ifndef YAW_AUTO_LQR_ESO_CONTROLLER_H
#define YAW_AUTO_LQR_ESO_CONTROLLER_H

#include <stdint.h>
#include "controller.h"
#ifdef __cplusplus
extern "C" {
#endif
///
//基于物理模型的扭矩前馈
#define MODE_FEED_FORWARD 1
//扩张状态控制器
#define ESO_COPMENSATER_ENABLE 0
//偏置自学习校准扭矩输出
#define BIAS_TORQUE_CALIBRATION_ENABLE 0
//角度误差积分
#define ANDLE_DIFF_INTEGRAL 0
typedef struct
{
	//前馈系数
	float S_K[3];
	//一阶低通滤波系数
	float lpf_number;
	float ff_accel_limit;
    uint8_t dot_stample_number;
    uint8_t ddot_stample_number;
}lqr_feed_forward_t;
typedef struct
{
    float j_kg_m2;//转动惯量
    float b_nms_rad;   //粘性阻尼系数

    float k_theta;      //角度误差增益
    float k_omega;      //角速度误差增益
    float k_i;  //积分增益
    //积分抗饱和 ->积分限幅
    float theta_integral_limit_rad_s;
    //
    float tau_coulomb_nm;
    float coulomb_smooth_rad_s;
    //
    float eso_bandwidth_rad_s;
    float eso_comp_gain;
    float eso_comp_limit_nm;
    //是否允许引入ESO z3扰动补偿的限幅
    float eso_omega_gate_rad_s;
    float eso_alpha_gate_rad_s2;
    //
    float tau_bias_ki;
    float tau_bias_limit_nm;
    float tau_meas_lpf_alpha;
    float theta_deadband_rad;
    //
    float torque_soft_limit_nm;
    float torque_min_nm;
    float torque_max_nm;
    float torque_slew_rate_nm_s;
    uint8_t eso_enable;
    uint8_t eso_comp_enable;
    uint8_t torque_slew_enable;
	
	lqr_feed_forward_t  lqr_ff;
} YawAutoLqrEsoConfig_t;
//系统状态方程
typedef struct
{
    float theta_rad;
    float omega_rad_s;
} YawAutoLqrEsoState_t;
//目标
typedef struct
{
    //角度
    float theta_rad;
    //角速度
    float omega_rad_s;
    //角加速度
    float alpha_rad_s2;
} YawAutoLqrEsoReference_t;
//反馈
typedef struct
{
    float theta_rad;
    float omega_rad_s;
    
    float tau_meas_nm;
    uint8_t feedback_ok;
} YawAutoLqrEsoFeedback_t;

typedef struct
{
    float z1; //估计角度 （滤波后）
    float z2;  //角速度
    float z3;   //未知扰动作为状态观测 ->加在角加速度上
    //
    float b0;  //1/j 扭矩除以转动惯量等于角加速度 
    //
    float w0;
    //角度修正
    float beta1;
    //角速度修正
    float beta2;
    //扰动修正
    float beta3;
    //
} YawAutoLqrEsoObserver_t;

typedef struct
{
    YawAutoLqrEsoObserver_t eso;
	//角度误差积分
    float theta_integral_rad_s;
	//角速度误差积分
	float omega_integral_rad_s2;
    float tau_bias_nm;
    float tau_meas_filt_nm;
    //上一次实际发的扭矩
    float tau_cmd_last_nm;
    uint8_t feedback_ready;
		Feedforward_t ff_handle;

} YawAutoLqrEso_t;

typedef struct
{
    //状态矩阵
    float a[2][2];
    //输入矩阵
    float b[2][2];   /* input vector is [tau, d] */
    //输出矩阵，输入是给扭矩 输出是得到当前角度
    float c[2];
} YawAutoLqrEsoStateSpace_t;

typedef struct
{
    //目标角度，视觉发送过来
    float theta_ref_rad;
    float omega_ref_rad_s;
    float alpha_ref_rad_s2;
    //误差
    float e_theta_rad;
    float e_omega_rad_s;
    //加速度前馈
    float tau_ff_accel_nm;
    //粘性前馈
    float tau_ff_vel_nm;
    //摩擦力前馈
    float tau_ff_friction_nm;
    //扭矩之和
    float tau_ff_nm;
    //积分
    float tau_i_nm;
    //
    float tau_lqr_nm;
    float tau_eso_raw_nm;
    float tau_eso_active_nm;
    float tau_bias_nm;
    float tau_pre_limit_nm;
    float tau_cmd_before_slew_nm;
    float tau_cmd_nm;
    uint8_t eso_comp_active;
    uint8_t soft_limit_active;
    uint8_t hard_limit_active;
    uint8_t slew_limit_active;
} YawAutoLqrEsoOutput_t;
//扭矩计算结构体
extern  YawAutoLqrEsoOutput_t lqr_output;
//视觉目标向量
extern YawAutoLqrEsoReference_t  vision_reference_val;
//状态空间方程的增益矩阵
extern YawAutoLqrEsoStateSpace_t   state_space_gain;
//参数配置
extern YawAutoLqrEsoConfig_t  parameter_config;
extern YawAutoLqrEsoFeedback_t  measure_state;
extern  YawAutoLqrEsoState_t state_tar;
extern YawAutoLqrEso_t lqr_control;
//
void YawAutoLqrEso_Init(YawAutoLqrEso_t *ctrl);
void YawAutoLqrEso_Reset(YawAutoLqrEso_t *ctrl, float theta_rad, float omega_rad_s);
uint8_t YawAutoLqrEso_GetStateSpace(const YawAutoLqrEsoConfig_t *cfg,
                                    YawAutoLqrEsoStateSpace_t *model);
void YawAutoLqrEso_Calc(YawAutoLqrEso_t *ctrl,
                        const YawAutoLqrEsoConfig_t *cfg,
                        const YawAutoLqrEsoFeedback_t *feedback,
                        const YawAutoLqrEsoReference_t *ref,
                        float dt_s,
                        YawAutoLqrEsoOutput_t *output);

#ifdef __cplusplus
}
#endif

#endif
