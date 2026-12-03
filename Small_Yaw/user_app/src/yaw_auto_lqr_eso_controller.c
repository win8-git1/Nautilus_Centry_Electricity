/**
 ******************************************************************************
 * @file    yaw_auto_lqr_eso_controller.c
 * @school  南京理工大学（NJUST）
 * @author  戴子轩
 * @email   daizeming24@gmail.com
 * @date    2026/5/16
 * @brief   Standalone yaw auto-aim LQR-ESO controller matching the math summary.
 ******************************************************************************
 */
/*
 * @LastEditors: 赵立祥
 * @school  武汉工程大学（Nautilus）
 * @LastEditTime: 2026-10-17 
 * @Telephone: 13356347292
 * @QQ: 1637938206
 * @Description: 基于南理工开源的云台单yawlqr自瞄算法进行适配和修改
 * 
 *  
 */
/*
 公式推导 ：
    各变量定义 ： 
	B : 粘性阻尼系数 
	J :  转动惯量
	T_Dist ：  总体扰动
	T_m : 电机扭矩  
	A 状态矩阵
	B 控制矩阵
	w_m ：角速度测量
	theat_m  角度测量
	X[theat_m,w_m]
	U:[T_m，T_Dist]
	
	状态空间方程公式通式：
	X_d= A*X+ B*U
	Y=C*X;
	物理建模：
	 J * w_m_d =  T_m +  b* theat_m + T_Dist
	 theat_m_D=   w_m
	 
	A 矩阵：   
	[ 
	   0  1
	   
	   0  -B/J
	]
	B 矩阵：
	[
	   0    0
	   
	   1/J  1/J
	]
	增益矩阵：
	K=
	[
		K_theat,
		k_w
	]
	离线MATLAB求增益矩阵k
	lqr闭环控制律
	TORQUE_SET=K_theat*err_vel+k_w*err_vel; 
*/
 
#include "yaw_auto_lqr_eso_controller.h"

#include <math.h>
#include <string.h>

#define YAW_AUTO_LQR_ESO_MIN_J       (1.0e-6f)

#define YAW_AUTO_LQR_ESO_MIN_DT_S    (1.0e-5f)
#define YAW_AUTO_LQR_ESO_MAX_DT_S    (0.05f)
#define YAW_AUTO_LQR_ESO_DEFAULT_DT_S (0.001f)
//扭矩计算结构体
YawAutoLqrEsoOutput_t lqr_output;
//视觉目标向量
YawAutoLqrEsoReference_t  vision_reference_val;
//状态空间方程的增益矩阵
YawAutoLqrEsoStateSpace_t   state_space_gain;
//参数配置
YawAutoLqrEsoConfig_t  parameter_config;
/* ---- LQR-ESO 参数初始化（示例，数值需实车整定）---- */

YawAutoLqrEsoFeedback_t  measure_state={.feedback_ok=1};
YawAutoLqrEsoState_t state_tar;
YawAutoLqrEso_t lqr_control;
//
//绝对值
static float YawAutoAbs(float value)
{
    return (value >= 0.0f) ? value : -value;
}
//限幅->双测
static float YawAutoClamp(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}
//对称限幅
static float YawAutoClampAbs(float value, float limit)
{
    if (limit <= 0.0f) {
        return value;
    }
    return YawAutoClamp(value, -limit, limit);
}
//整体平移一个死区
static float YawAutoDeadband(float value, float deadband)
{
    //取绝对值
    const float abs_value = YawAutoAbs(value);
    //死区小于0或者等于0 不进行限制
    if (deadband <= 0.0f) {
        return value;
    }
    //在死区范围内时 ：
    if (abs_value <= deadband) {
        return 0.0f;
    }
    //
    return (value > 0.0f) ? (value - deadband) : (value + deadband);
}
//周期限幅，防止出现 0/0的情况
static float YawAutoSanitizeDt(float dt_s)
{
    if (dt_s < YAW_AUTO_LQR_ESO_MIN_DT_S || dt_s > YAW_AUTO_LQR_ESO_MAX_DT_S) {
        return YAW_AUTO_LQR_ESO_DEFAULT_DT_S;
    }
    return dt_s;
}
/// @brief 限幅门控
/// @param value 
/// @param limit 
/// @return 
static uint8_t YawAutoGatePass(float value, float limit)
{
    if (limit <= 0.0f) {
        return 1U;
    }
    return (YawAutoAbs(value) <= limit) ? 1U : 0U;
}
//更新ESO增益
static void YawAutoUpdateEsoGains(YawAutoLqrEso_t *ctrl,
                                  const YawAutoLqrEsoConfig_t *cfg)
{
    float w0;

    if (ctrl == NULL || cfg == NULL || cfg->j_kg_m2 <= YAW_AUTO_LQR_ESO_MIN_J ||
        cfg->eso_enable == 0U) 
    {
        if (ctrl != NULL) 
        {
            ctrl->eso.b0 = 0.0f;
            ctrl->eso.w0 = 0.0f;
            ctrl->eso.beta1 = 0.0f;
            ctrl->eso.beta2 = 0.0f;
            ctrl->eso.beta3 = 0.0f;
        }
        return;
    }
    w0 = (cfg->eso_bandwidth_rad_s > 0.0f) ? cfg->eso_bandwidth_rad_s : 0.0f;
    ctrl->eso.b0 = 1.0f / cfg->j_kg_m2;
    ctrl->eso.w0 = w0;
    ctrl->eso.beta1 = 3.0f * w0;
    ctrl->eso.beta2 = 3.0f * w0 * w0;
    ctrl->eso.beta3 = w0 * w0 * w0;
}

static void YawAutoUpdateEso(YawAutoLqrEso_t *ctrl,
                             const YawAutoLqrEsoConfig_t *cfg,
                             float theta_meas_rad,
                             float u_nm,
                             float dt_s)
{
    float e;
    float z1_dot;
    float z2_dot;
    float z3_dot;
    float damping;

    if (ctrl == NULL || cfg == NULL || cfg->eso_enable == 0U ||
        cfg->j_kg_m2 <= YAW_AUTO_LQR_ESO_MIN_J || ctrl->eso.w0 <= 0.0f) 
    {
        return;   
    }

    damping = cfg->b_nms_rad / cfg->j_kg_m2;
    //误差 ： 测量和预测的角度的误差
    e = theta_meas_rad - ctrl->eso.z1;
    //预测角度的导数 等于预测角速度加上 角度修正增益乘以err
    z1_dot = ctrl->eso.z2 + ctrl->eso.beta1 * e;
    //预测的角速度的导数 ->角加速度 第一项：f=-kx  a=f/m  
    //  第二项 ： 控制输入扭矩/转动惯量
    //第三项 ： 实际输入扭矩
    z2_dot = -damping * ctrl->eso.z2 + ctrl->eso.b0 * u_nm +
             //补偿其他的扰动
             ctrl->eso.z3 + ctrl->eso.beta2 * e;
    z3_dot = ctrl->eso.beta3 * e;
    //积分
    ctrl->eso.z1 += dt_s * z1_dot;
    ctrl->eso.z2 += dt_s * z2_dot;
    ctrl->eso.z3 += dt_s * z3_dot;
}
//摩擦力
static float YawAutoCoulombComp(const YawAutoLqrEsoConfig_t *cfg, float omega_ref_rad_s)
{
    if (cfg == NULL || cfg->coulomb_smooth_rad_s <= 1.0e-6f ||
        cfg->tau_coulomb_nm == 0.0f) {
        return 0.0f;
    }
    //扭矩乘双曲正切函数（）
    return cfg->tau_coulomb_nm * tanhf(omega_ref_rad_s / cfg->coulomb_smooth_rad_s);
}

static float YawAutoCalcEsoComp(const YawAutoLqrEso_t *ctrl,
                                const YawAutoLqrEsoConfig_t *cfg)
{
    float tau_eso;

    if (ctrl == NULL || cfg == NULL || cfg->eso_enable == 0U ||
        ctrl->eso.b0 <= 1.0e-6f || cfg->eso_comp_gain == 0.0f) {
        return 0.0f;
    }
    //抵消异常扰动加速度
    tau_eso = -cfg->eso_comp_gain * ctrl->eso.z3 / ctrl->eso.b0;
    //对称限幅
    return YawAutoClampAbs(tau_eso, cfg->eso_comp_limit_nm);
}
//初始化
void YawAutoLqrEso_Init(YawAutoLqrEso_t *ctrl)
{
    if (ctrl == NULL) {
        return;
    }

    memset(ctrl, 0, sizeof(*ctrl));
}
//其他模式下重置输出
void YawAutoLqrEso_Reset(YawAutoLqrEso_t *ctrl, float theta_rad, float omega_rad_s)
{
    if (ctrl == NULL) 
    {
        return;
    }
    ctrl->eso.z1 = theta_rad;
    ctrl->eso.z2 = omega_rad_s;
    ctrl->eso.z3 = 0.0f;
    ctrl->theta_integral_rad_s = 0.0f;
    ctrl->tau_bias_nm = 0.0f;
    ctrl->tau_meas_filt_nm = 0.0f;
    ctrl->tau_cmd_last_nm = 0.0f;
    ctrl->feedback_ready = 0U;
}
//获取状态方程
uint8_t YawAutoLqrEso_GetStateSpace(const YawAutoLqrEsoConfig_t *cfg,
                                    YawAutoLqrEsoStateSpace_t *model)
{
    float inv_j;
    if (cfg == NULL || model == NULL || cfg->j_kg_m2 <= YAW_AUTO_LQR_ESO_MIN_J) 
    {
        return 0U;
    }
    memset(model, 0, sizeof(*model));
    inv_j = 1.0f / cfg->j_kg_m2;

    model->a[0][0] = 0.0f;
    model->a[0][1] = 1.0f;
    model->a[1][0] = 0.0f;
    model->a[1][1] = -cfg->b_nms_rad * inv_j;

    model->b[0][0] = 0.0f;
    model->b[0][1] = 0.0f;
    model->b[1][0] = inv_j;
    model->b[1][1] = inv_j;

    model->c[0] = 1.0f;
    model->c[1] = 0.0f;
    return 1U;
}
/*
param1 :   观测
param2 :lqr参数配置
param3 :系统反馈值
param4 : 系统参考值
param5 : 运行周期
param6 : 闭环计算输出
*/
//扭矩 组成 ： 1： LQR计算 2：基于拟合的物理模型得到的前馈 3 ：角度误差积分 4 ：ESO观测器算出来的扭矩 5 ： 偏置自学习得到的扭矩修正值
void YawAutoLqrEso_Calc(YawAutoLqrEso_t *ctrl,
                        const YawAutoLqrEsoConfig_t *cfg,
                        const YawAutoLqrEsoFeedback_t *feedback,
                        const YawAutoLqrEsoReference_t *ref,
                        float dt_s,
                        YawAutoLqrEsoOutput_t *output)
{
    YawAutoLqrEsoOutput_t out;
    //角度误差
    float e_theta;
    //角速度误差
    float e_omega;
    //不加偏置自学习的扭矩
    float tau_without_bias;
    //最终发送扭矩
    float tau_cmd;
    //扭矩测量低通滤波系数
    float tau_meas_alpha;
    //发送扭矩和实际扭矩的误差
    float tau_track_err;

    memset(&out, 0, sizeof(out));
    if (ctrl == NULL || cfg == NULL || feedback == NULL || ref == NULL)
	{
        if (output != NULL) 
		{
            *output = out;
        }
        return;
    }
    //周期限度  看过，基本上在1ms左右
    dt_s = YawAutoSanitizeDt(dt_s);
    //更新ESO增益
    YawAutoUpdateEsoGains(ctrl, cfg);
    if (feedback->feedback_ok == 0U) 
    {
        YawAutoLqrEso_Reset(ctrl, feedback->theta_rad, feedback->omega_rad_s);
        if (output != NULL) 
		{
            *output = out;
        }
        return;
    }
    if (ctrl->feedback_ready == 0U) 
    {
        ctrl->feedback_ready = 1U;
        ctrl->tau_meas_filt_nm = feedback->tau_meas_nm;
        ctrl->eso.z1 = feedback->theta_rad;
        ctrl->eso.z2 = feedback->omega_rad_s;
        ctrl->eso.z3 = 0.0f;
        out.theta_ref_rad = ref->theta_rad;
        out.omega_ref_rad_s = ref->omega_rad_s;
        out.alpha_ref_rad_s2 = ref->alpha_rad_s2;
        if (output != NULL) 
        {
            *output = out;
        }
        return;
    }
    //扭矩低通滤波系数  -> 系数越小表示对测量数据越不信任，数据越滞后，指数级上升
    tau_meas_alpha = YawAutoClamp(cfg->tau_meas_lpf_alpha, 0.0f, 1.0f);
    // yk=y(k-1)+a(xk-y(k-1))-> 类似低通滤波
    ctrl->tau_meas_filt_nm= ctrl->tau_meas_filt_nm+
                            tau_meas_alpha * (feedback->tau_meas_nm - ctrl->tau_meas_filt_nm);
    //更新ESO观测器
    YawAutoUpdateEso(ctrl, cfg, feedback->theta_rad, ctrl->tau_cmd_last_nm, dt_s);
    //角度误差->死区
    e_theta = YawAutoDeadband(feedback->theta_rad - ref->theta_rad,
                              cfg->theta_deadband_rad);
    //角速度误差
    e_omega = feedback->omega_rad_s - ref->omega_rad_s;
    //角度误差积分
    ctrl->theta_integral_rad_s += e_theta * dt_s;
	
    //积分上下限幅
    ctrl->theta_integral_rad_s =YawAutoClampAbs(ctrl->theta_integral_rad_s,cfg->theta_integral_limit_rad_s);
    //pos,vel,accel  目标赋值
    out.theta_ref_rad = ref->theta_rad;
    out.omega_ref_rad_s = ref->omega_rad_s;
    out.alpha_ref_rad_s2 = ref->alpha_rad_s2;
    //角度误差   
    out.e_theta_rad = e_theta;
    //角速度误差
    out.e_omega_rad_s = e_omega;
	/*以下为开源的基于物理模型的前馈，我只能说就是依托，加上这个曲线很烂，前馈就老老实实用之前的基于误差的前馈、
	目标 ： 补偿跟板时的稳态误差
	*/
    //前馈扭矩  转动惯量乘以 目标角加速度
    out.tau_ff_accel_nm = cfg->j_kg_m2 * ref->alpha_rad_s2;
    //粘性阻尼前馈
    out.tau_ff_vel_nm = cfg->b_nms_rad * ref->omega_rad_s;
    //摩擦力前馈
    out.tau_ff_friction_nm = YawAutoCoulombComp(cfg, ref->omega_rad_s);
    //总前馈
    #if MODE_FEED_FORWARD 
//	Feedforward_Calculate(&ctrl->ff_handle,ref->omega_radout.tau_ff_vel_nm_s);// out.tau_ff_vel_nm+
    out.tau_ff_nm = 0.6*cfg->j_kg_m2 *(ref->alpha_rad_s2)+out.tau_ff_vel_nm;
    #else 
    out.tau_ff_nm =0;
    #endif
    //积分
    #if ANDLE_DIFF_INTEGRAL
    out.tau_i_nm = -cfg->k_i * ctrl->theta_integral_rad_s;
    #else
    out.tau_i_nm=0;
    #endif
    //核心计算 ：lqr算出来的扭矩
    out.tau_lqr_nm =-cfg->k_theta * e_theta 
                    -cfg->k_omega * e_omega ;
                    
    //eso观测器->抵消z3  所观测的异常扰动（加上这个跟随时有一帧的小刺）
    out.tau_eso_raw_nm = YawAutoCalcEsoComp(ctrl, cfg);
    #if ESO_COPMENSATER_ENABLE  
    if (cfg->eso_comp_enable != 0U &&
        YawAutoGatePass(feedback->omega_rad_s, cfg->eso_omega_gate_rad_s) != 0U &&
        YawAutoGatePass(ref->alpha_rad_s2, cfg->eso_alpha_gate_rad_s2) != 0U) {
        out.eso_comp_active = 1U;
        out.tau_eso_active_nm = out.tau_eso_raw_nm;
    }
    else
    {
        out.tau_eso_active_nm =0;
    }
    #else
    out.tau_eso_active_nm =0;
    #endif
    //LQR+Z3抵消+积分+前馈
    tau_without_bias = out.tau_lqr_nm + out.tau_eso_active_nm+out.tau_i_nm+out.tau_ff_nm;
    //实际要发的扭矩和实际发的测量扭矩的差
    tau_track_err = tau_without_bias - ctrl->tau_meas_filt_nm;
    //偏置自学习计算
    #if BIAS_TORQUE_CALIBRATION_ENABLE
    ctrl->tau_bias_nm += cfg->tau_bias_ki * tau_track_err * dt_s;
    ctrl->tau_bias_nm = YawAutoClampAbs(ctrl->tau_bias_nm, cfg->tau_bias_limit_nm);
    #else
    ctrl->tau_bias_nm=0.0f;
    #endif
    out.tau_bias_nm = ctrl->tau_bias_nm;
    //扭矩赋值
    out.tau_pre_limit_nm = tau_without_bias + ctrl->tau_bias_nm;
    tau_cmd = out.tau_pre_limit_nm;
//软件限幅
//    if (cfg->torque_soft_limit_nm > 0.0f) 
//    {
//        const float limited_tau = YawAutoClampAbs(tau_cmd,
//                                                  cfg->torque_soft_limit_nm);
//        if (limited_tau != tau_cmd) {
//            out.soft_limit_active = 1U;
//        }
//        tau_cmd = limited_tau;
//    }

//    if (cfg->torque_min_nm < cfg->torque_max_nm) {
//        const float limited_tau = YawAutoClamp(tau_cmd,
//                                               cfg->torque_min_nm,
//                                               cfg->torque_max_nm);
//        if (limited_tau != tau_cmd) {
//            out.hard_limit_active = 1U;
//        }
//        tau_cmd = limited_tau;
//    }
//斜率限幅
	out.tau_cmd_before_slew_nm = tau_cmd;
	if (cfg->torque_slew_enable != 0U && cfg->torque_slew_rate_nm_s > 0.0f) 
	{
		const float max_delta = cfg->torque_slew_rate_nm_s * dt_s;
		const float limited_tau =
	    YawAutoClamp(tau_cmd,
					 ctrl->tau_cmd_last_nm - max_delta,
					 ctrl->tau_cmd_last_nm + max_delta);
		if (limited_tau != tau_cmd)
		{
			out.slew_limit_active = 1U;
		}
		tau_cmd = limited_tau;
    }
    out.tau_cmd_nm = tau_cmd;
    ctrl->tau_cmd_last_nm = tau_cmd;
    if (output != NULL)
    {
        *output = out;
    }
}
