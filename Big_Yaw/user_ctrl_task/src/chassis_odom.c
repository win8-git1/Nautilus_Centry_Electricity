/**
  ******************************************************************************
  * @file    chassis_odom.c
  * @brief   车体速度估计（轮速里程计 + IMU 卡尔曼滤波）与打滑检测
  ******************************************************************************
  */
#include "chassis_odom.h"
#include "chassis_ctrl.h"
#include "arm_math.h"
#include "string.h"
#include "system_data_updata.h"
#include "detect.h"
#if USE_NUC_VEL
#include "navigation.h"
#else

#endif
#define ODOM_WHEEL_NUM  4

/* 舵轮：与 Chassis_Cal() 中 speed_liner_vel 的 ±1 保持一致 */
static const float odom_wheel_dir[ODOM_WHEEL_NUM] =
{
    ODOM_WHEEL_DIR_FR,
    ODOM_WHEEL_DIR_FL,
    ODOM_WHEEL_DIR_RR,
    ODOM_WHEEL_DIR_RL
};
//底盘中心为原点，在右手坐标系下四个轮子的坐标，顺序 FR/FL/RR/RL（用于轮速角速度估计）
static const float odom_wheel_pos[ODOM_WHEEL_NUM][2] =
{
    { ODOM_CHASSIS_RADIUS_X, -ODOM_CHASSIS_RADIUS_Y },
    { ODOM_CHASSIS_RADIUS_X,  ODOM_CHASSIS_RADIUS_Y },
    {-ODOM_CHASSIS_RADIUS_X, -ODOM_CHASSIS_RADIUS_Y },
    {-ODOM_CHASSIS_RADIUS_X,  ODOM_CHASSIS_RADIUS_Y }
};
/**
  * @brief  根据加速度进行车速先验估计，更新协方差
  *         状态 x = [vx, vy, bias_x, bias_y]
  *         车体坐标系下 dv/dt = a - bias - ω × v
  *           vx' = vx + (ax - bx)*dt + ω*vy*dt
  *           vy' = vy + (ay - by)*dt - ω*vx*dt
  *         F = [ 1  a -dt 0 ; -a 1 0 -dt ; 0 0 1 0 ; 0 0 0 1 ]，a = ω*dt
  *         P = F*P*F' + Q
  */
static void Odom_KF_Predict(odom_KF_est_t *KF, float ax, float ay, float w, float dt)
{
    float a = 0.0f;
    float vx = KF->v_out[0];
    float vy = KF->v_out[1];
    float A[4][4];
    float N[4][4];

#if ODOM_USE_ROT_COUPLING
    a = w * dt;
#endif
    //速度先验估计
    KF->v_out[X_AXIS] = vx + a * vy + (ax- KF->bias[X_AXIS])*dt;
    KF->v_out[Y_AXIS] = vy - a * vx + (ay- KF->bias[Y_AXIS])*dt;
    //A = F*P
    for (uint8_t j = 0; j < 4; j++)
    {
        A[0][j] = KF->P[0][j] + a * KF->P[1][j] - dt * KF->P[2][j];
        A[1][j] = KF->P[1][j] - a * KF->P[0][j] - dt * KF->P[3][j];
        A[2][j] = KF->P[2][j];
        A[3][j] = KF->P[3][j];
    }
    //N = A*F'
    for (uint8_t i = 0; i < 4; i++)
    {
        N[i][0] = A[i][0] + a * A[i][1] - dt * A[i][2];
        N[i][1] = A[i][1] - a * A[i][0] - dt * A[i][3];
        N[i][2] = A[i][2];
        N[i][3] = A[i][3];
    }
    //对称化 + 过程噪声
    for (uint8_t i = 0; i < 4; i++)
    {
        for (uint8_t j = 0; j < 4; j++)
        {
            KF->P[i][j] = 0.5f * (N[i][j] + N[j][i]);
        }
    }
    KF->P[0][0] += ODOM_ACC_NOISE * ODOM_ACC_NOISE * dt * dt;
    KF->P[1][1] += ODOM_ACC_NOISE * ODOM_ACC_NOISE * dt * dt;
    KF->P[2][2] += ODOM_BIAS_RW * ODOM_BIAS_RW * dt;
    KF->P[3][3] += ODOM_BIAS_RW * ODOM_BIAS_RW * dt;
}
//新息 ： 传感器实际测量值和预测值的差值
/**
  * @brief  四状态量测联合更新，观测量为轮速里程计解算的 vx/vy
  *         新息 ν = z - H*x⁻
  *         S = H*P*H' + R（2x2，含 xy 交叉项）
  *         NIS = ν' * S^-1 * ν（2 自由度）
  *         K = P*H' * S^-1，x⁺ = x⁻ + K*ν，P⁺ = P⁻ - K*(H*P⁻)
  */
static void Odom_KF_Update(odom_KF_est_t *KF, float zx, float zy, bool apply)
{
    float det;
    float i00;
    float i01;
    float i11;
    //新息
    KF->innovation[0] = zx - KF->v_out[0];
    KF->innovation[1] = zy - KF->v_out[1];
    //S = H*P*H' + R，H 取前两行，R 为对角阵
    KF->s[0][0] =  KF->P[0][0] + ODOM_R_MEAS;
    KF->s[0][1] =  0.5f * (KF->P[0][1] + KF->P[1][0]);
    KF->s[1][0] =  0.5f * (KF->P[0][1] + KF->P[1][0]);
    KF->s[1][1] = KF->P[1][1] + ODOM_R_MEAS;
    //S^-1 = 1/det * [ s11 -s01 ; -s01 s00 ]
    det =  (KF->s[0][0]*KF->s[1][1])-(KF->s[0][1] * KF->s[1][0]);
    i00 =  KF->s[1][1] / det;
    i01 = -KF->s[0][1] / det;
    i11 =  KF->s[0][0] / det;
    //联合 NIS（2 自由度），两轴共用同一统计量
    KF->nis[0] = KF->innovation[0] * (i00 * KF->innovation[0] + i01 * KF->innovation[1])
               + KF->innovation[1] * (i01 * KF->innovation[0] + i11 * KF->innovation[1]);
    KF->nis[1] = KF->nis[0];
    if (!apply)
    {
        /* 打滑时轮速不可信：只更新新息/NIS，不更新状态与协方差 */
        return;
    }
    //K = P*H' * S^-1，P*H' 就是 P 的前两列
    for (uint8_t i = 0; i < 4; i++)
    {
        KF->kalman_gain[i][0] = KF->P[i][0] * i00 + KF->P[i][1] * i01;
        KF->kalman_gain[i][1] = KF->P[i][0] * i01 + KF->P[i][1] * i11;
    }

    //x⁺ = x⁻ + K*ν
    KF->v_out[0] += KF->kalman_gain[0][0] * KF->innovation[0] + KF->kalman_gain[0][1] * KF->innovation[1];
    KF->v_out[1] += KF->kalman_gain[1][0] * KF->innovation[0] + KF->kalman_gain[1][1] * KF->innovation[1];
    KF->bias[0] += KF->kalman_gain[2][0] * KF->innovation[0] + KF->kalman_gain[2][1] * KF->innovation[1];
    KF->bias[1] += KF->kalman_gain[3][0] * KF->innovation[0] + KF->kalman_gain[3][1] * KF->innovation[1];

    //P⁺ = P⁻ - K*(H*P⁻)，先保存 H*P⁻（P 的前两行）再改 P
    for (uint8_t j = 0; j < 4; j++)
    {
        KF->hp[0][j] = KF->P[0][j];
        KF->hp[1][j] = KF->P[1][j];
    }
    for (uint8_t i = 0; i < 4; i++)
    {
        for (uint8_t j = 0; j < 4; j++)
        {
            KF->P[i][j] -= KF->kalman_gain[i][0] * KF->hp[0][j] + KF->kalman_gain[i][1] * KF->hp[1][j];
        }
    }
    //保持协方差对称
    for (uint8_t i = 0; i < 4; i++)
    {
        for (uint8_t j = i + 1; j < 4; j++)
        {
            float p = 0.5f * (KF->P[i][j] + KF->P[j][i]);
            KF->P[i][j] = p;
            KF->P[j][i] = p;
        }
    }
}
/**
 * @brief  对各轮平移估计做加权平均
 * @note   返回权重和，供调用者复用于quality与sigma_insuf
 * @param  wheel 各轮工作集
 * @param  vx_bar 输出，加权平均后的x向估计，单位rpm
 * @param  vy_bar 输出，加权平均后的y向估计，单位rpm
 * @return 有效轮组的权重之和
 */
static float Odom_Weighted_Mean( odom_wheel_t wheel[4], float *vx_bar, float *vy_bar)
{
	float sum_w = 0.0f;
	float sum_x = 0.0f;
	float sum_y = 0.0f;

	for (int i = 0; i < 4; i++)
	{
		if (wheel[i].confidence_level_weight <= 0.0f)
		{
			continue;
		}
		sum_w += wheel[i].confidence_level_weight;
		sum_x += wheel[i].confidence_level_weight * wheel[i].wheel_v_x_expect_w;
		sum_y += wheel[i].confidence_level_weight * wheel[i].wheel_v_y_expect_w;
	}

	if (sum_w > 0.0f)
	{
		*vx_bar = sum_x / sum_w;
		*vy_bar = sum_y / sum_w;
	}
	else
	{
		*vx_bar = 0.0f;
		*vy_bar = 0.0f;
	}

	return sum_w;
}
/**
  * @brief  滤波器初始化
  */
void Chassis_Odom_Init(chassis_odom_t *odom)
{
    memset(odom, 0, sizeof(chassis_odom_t));

    odom->kf.P[0][0] = ODOM_P0_V;
    odom->kf.P[1][1] = ODOM_P0_V;
    odom->kf.P[2][2] = ODOM_P0_BIAS;
    odom->kf.P[3][3] = ODOM_P0_BIAS;
    odom->kf.w_p = ODOM_P0_W;
}

/**
  * @brief  速度估计 + 打滑检测
  * para1:  四个轮子线速度
  * para2:  舵向电机角度
  * para3:  大yaw系x轴加速度
  * para4： 大yaw系y轴加速度
  * papr5:  底盘观测自转角速度
  *
  */
void Chassis_Odom_Update(chassis_odom_t *odom,
                         const float wheel_speed[4],
                         const float wheel_angle[4],
                         float acc_x,
                         float acc_y,
                         float gyro_z,
                         float gyro_z_imu,
                         float big_yaw_diff_angle,
                         float dt)
{
    odom_ctx_t *ctx = &odom->ctx;
    float sum_x;
    float sum_y;
    //融合后底盘
    float w_chassis_mix;
    //纯论速计算出来的角速度
    float w_wheel;
    //
    float nis_max;
    float vg_x;
    float vg_y;
    float slip_res;
    bool gate;
    bool static_now;
    /* ---------------- 1. 轮速里程计：单轮速度矢量 ---------------- */
    for (uint8_t i = 0; i < ODOM_WHEEL_NUM; i++)
    {
        //轮子实际线速度
        float s = wheel_speed[i]*odom_wheel_dir[i];
        ctx->wheel[i].steer_cos = arm_cos_f32(wheel_angle[i]);
        ctx->wheel[i].steer_sin = arm_sin_f32(wheel_angle[i]);
        //估计的单个轮子的xy轴速度
        ctx->wheel[i].wheel_v_x_raw = s * ctx->wheel[i].steer_cos;
        ctx->wheel[i].wheel_v_y_raw = s * ctx->wheel[i].steer_sin;
    }
    //最小二乘法拟合w
    /* 轮速角速度：omega = Σ(r × v) / Σ|r|^2，与轮速同一坐标系，无需外部符号标定 */
    sum_x = 0.0f;
    sum_y = 0.0f;
    for (uint8_t i = 0; i < ODOM_WHEEL_NUM; i++)
    {
        sum_x +=(odom_wheel_pos[i][X_AXIS] *  ctx->wheel[i].wheel_v_y_raw -
                odom_wheel_pos[i][Y_AXIS] *  ctx->wheel[i].wheel_v_x_raw);
        sum_y +=(odom_wheel_pos[i][X_AXIS] * odom_wheel_pos[i][X_AXIS] +
                odom_wheel_pos[i][Y_AXIS] * odom_wheel_pos[i][Y_AXIS]);
    }
    w_wheel = (sum_y > 1.0e-6f) ? (sum_x / sum_y) : 0.0f;
    /* 纯底盘论速计观测值，不依赖 IMU，可在大yaw转动时作为自转角的观测量 */
    odom->ctx.w_est_by_wheel = w_wheel;
    odom->ctx.w_est_by_imu = gyro_z;
    //观测底盘自转速度
    float p = odom->kf.w_p + ODOM_W_Q * dt;
    float k;
    if (p > ODOM_W_P_MAX)
    {
        p = ODOM_W_P_MAX;
    }
    /* 观测1：陀螺仪角速度 */
    k = p / (p + ODOM_R_GYRO_W);
    odom->ctx.w_est_mix += k * (gyro_z - odom->ctx.w_est_mix);
    p *= (1.0f - k);
    /* 观测2：轮速角速度（慢速修正） */
    float y_w = w_wheel - odom->ctx.w_est_mix;
    odom->kf.innovation[2] = y_w;
    odom->kf.nis[2] = y_w * y_w / (p + ODOM_R_W_MEAS);
    k = p / (p + ODOM_R_W_MEAS);
    odom->ctx.w_est_mix += k * y_w;
    p *= (1.0f - k);
    odom->kf.w_p = p;
    w_chassis_mix = odom->ctx.w_est_mix;
    for (uint8_t i = 0; i < ODOM_WHEEL_NUM; i++)
    {
        //剥离车体自转在轮心处产生的线速度 v_rot = ω × r
        ctx->wheel[i].wheel_v_x_expect_w = ctx->wheel[i].wheel_v_x_raw + w_chassis_mix * odom_wheel_pos[i][Y_AXIS];
        ctx->wheel[i].wheel_v_y_expect_w = ctx->wheel[i].wheel_v_y_raw - w_chassis_mix * odom_wheel_pos[i][X_AXIS];
    }
    Odom_Weighted_Mean(ctx->wheel,&ctx->chassis_v_x_estimate,&ctx->chassis_v_y_estimate);
    //大yaw坐标系下陀螺仪加速度一阶低通
    odom->imu_est.acc_lpf_in_big_yaw_sys[X_AXIS] += ODOM_ACC_LPF_TAU*(acc_x- odom->imu_est.acc_lpf_in_big_yaw_sys[0]);
    odom->imu_est.acc_lpf_in_big_yaw_sys[Y_AXIS] += ODOM_ACC_LPF_TAU*(acc_y- odom->imu_est.acc_lpf_in_big_yaw_sys[1]);
    //大yaw系转底盘系
    odom->imu_est.imu_acc_chassis[X_AXIS] = arm_cos_f32(big_yaw_diff_angle)*odom->imu_est.acc_lpf_in_big_yaw_sys[0] - arm_sin_f32(big_yaw_diff_angle)*odom->imu_est.acc_lpf_in_big_yaw_sys[1];;
    odom->imu_est.imu_acc_chassis[Y_AXIS] = arm_sin_f32(big_yaw_diff_angle)*odom->imu_est.acc_lpf_in_big_yaw_sys[0] + arm_cos_f32(big_yaw_diff_angle)*odom->imu_est.acc_lpf_in_big_yaw_sys[1];;
    //
    #if USE_NUC_VEL
    odom->imu_est.v_imu[X_AXIS]=navigation_rx.big_Yaw_v_x_mea;
    odom->imu_est.v_imu[Y_AXIS]=navigation_rx.big_Yaw_v_y_mea;
    #else
    //积分得加速度
    odom->imu_est.v_imu[X_AXIS] += (odom->imu_est.acc_lpf_in_big_yaw_sys[0] + gyro_z_imu * odom->imu_est.v_imu[Y_AXIS]) * dt;
    odom->imu_est.v_imu[Y_AXIS] += (odom->imu_est.acc_lpf_in_big_yaw_sys[1] - gyro_z_imu * odom->imu_est.v_imu[X_AXIS]) * dt;
    #endif
    //先验估计：车体坐标系下 dv/dt = a - bias - ω × v
    Odom_KF_Predict(&odom->kf,
                    odom->imu_est.imu_acc_chassis[X_AXIS],
                    odom->imu_est.imu_acc_chassis[Y_AXIS],
                    w_chassis_mix, dt);
    if (odom->slip_judge.slip )
    {
        /* 打滑期间增加速度方差，反映模型不再准确 */
        odom->kf.P[0][0] += ODOM_SLIP_Q_V;
        odom->kf.P[1][1] += ODOM_SLIP_Q_V;
    }
    Odom_KF_Update(&odom->kf, ctx->chassis_v_x_estimate, ctx->chassis_v_y_estimate,
                   !odom->slip_judge.slip);
    /* ---------------- 5. 整车打滑判定 ---------------- */
    nis_max = (odom->kf.nis[0] > odom->kf.nis[1]) ? odom->kf.nis[0] : odom->kf.nis[1];
    vg_x =  arm_cos_f32(big_yaw_diff_angle)*ctx->chassis_v_x_estimate+ arm_sin_f32(big_yaw_diff_angle) * ctx->chassis_v_y_estimate;
    vg_y = -arm_sin_f32(big_yaw_diff_angle)*ctx->chassis_v_x_estimate+ arm_cos_f32(big_yaw_diff_angle) * ctx->chassis_v_y_estimate;
    arm_sqrt_f32((vg_x - odom->imu_est.v_imu[0]) * (vg_x - odom->imu_est.v_imu[0])+
                 (vg_y - odom->imu_est.v_imu[1]) * (vg_y - odom->imu_est.v_imu[1]),&slip_res);
    if(toe_is_error(NAVIGATION_TOE)==false)
    {
        if(fabs(slip_res)>ODOM_IMU_SLIP_TH)
        {
            odom->slip_judge.slip_cnt>20000 ? odom->slip_judge.slip_cnt=20000 : odom->slip_judge.slip_cnt++;
            odom->slip_judge.recover_cnt = 0;
        }
        else
        {
            odom->slip_judge.recover_cnt>20000 ? odom->slip_judge.recover_cnt=20000 : odom->slip_judge.recover_cnt++;
            odom->slip_judge.slip_cnt=0;
        }
        if(odom->slip_judge.slip==false &&odom->slip_judge.slip_cnt >1000)
        {
            odom->slip_judge.slip==true;
        }
        else if(odom->slip_judge.slip==true &&odom->slip_judge.recover_cnt>1000)
        {
            odom->slip_judge.slip  =false;
        }
    }
    else
    {

    }
    /* ---------------- 6. 单轮残差 / 单轮打滑 ---------------- */
    for (int8_t i = 0; i < ODOM_WHEEL_NUM; i++)
    {
        float dx = ctx->wheel[i].wheel_v_x_expect_w - ctx->chassis_v_x_estimate;
        float dy = ctx->wheel[i].wheel_v_y_expect_w - ctx->chassis_v_y_estimate;
        odom->slip_judge.residual[i] = sqrtf(dx * dx + dy * dy);
        if ((fabsf(w_chassis_mix) < ODOM_WHEEL_RES_GYRO_GATE) && (odom->slip_judge.residual[i] > ODOM_WHEEL_RES_TH))
        {
            if (odom->slip_judge.wheel_slip_cnt[i] < 0xFFFFU)
            {
                odom->slip_judge.wheel_slip_cnt[i]++;
            }
        }
        else if (odom->slip_judge.wheel_slip_cnt[i] > 0U)
        {
            odom->slip_judge.wheel_slip_cnt[i]--;
        }

        odom->slip_judge.wheel_slip[i] = (odom->slip_judge.wheel_slip_cnt[i] >= ODOM_WHEEL_SLIP_CNT);
    }
    /* ---------------- 7. 静止检测---------------- */
    static_now = (my_fabsf(ctx->chassis_v_x_estimate) < ODOM_STATIC_V_TH) &&
                 (my_fabsf(ctx->chassis_v_y_estimate) < ODOM_STATIC_V_TH) &&
                 (my_fabsf(odom->imu_est.acc_lpf_in_big_yaw_sys[X_AXIS]) < ODOM_STATIC_A_TH) &&
                 (my_fabsf(odom->imu_est.acc_lpf_in_big_yaw_sys[Y_AXIS]) < ODOM_STATIC_A_TH);
}
