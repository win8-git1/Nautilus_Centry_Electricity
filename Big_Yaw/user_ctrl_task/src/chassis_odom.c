/**
  ******************************************************************************
  * @file    chassis_odom.c
  * @brief   车体速度估计（轮速里程计 + IMU 卡尔曼滤波）与打滑检测
  ******************************************************************************
  */
#include "chassis_odom.h"
#include "chassis_ctrl.h"       /* 复用底盘类型预编译开关 USE_STEER_WHEEL */
#include "arm_math.h"
#include "string.h"

#define ODOM_WHEEL_NUM  4

// 轮子正转（沿轮子指向前进）对应的电机转速符号，顺序 FR/FL/RR/RL
#if USE_STEER_WHEEL
/* 舵轮：与 Chassis_Cal() 中 speed_liner_vel 的 ±1 保持一致 */
static const float odom_wheel_dir[ODOM_WHEEL_NUM] =
{
    ODOM_WHEEL_DIR_FR,
    ODOM_WHEEL_DIR_FL,
    ODOM_WHEEL_DIR_RR,
    ODOM_WHEEL_DIR_RL
};
#else
/* 全向：chassis_vel_solve() 中没有电机安装翻转，实测轮速与 tar_speed 同号 */
static const float odom_wheel_dir[ODOM_WHEEL_NUM] =
{
     1.0f,   /* FR */
     1.0f,   /* FL */
     1.0f,   /* RR */
     1.0f    /* RL */
};
#endif

// 轮心相对底盘中心的位置，顺序 FR/FL/RR/RL（用于轮速角速度估计）
static const float odom_wheel_pos[ODOM_WHEEL_NUM][2] =
{
    { ODOM_HALF_WHEELBASE_X, -ODOM_HALF_TRACK_Y },
    { ODOM_HALF_WHEELBASE_X,  ODOM_HALF_TRACK_Y },
    {-ODOM_HALF_WHEELBASE_X, -ODOM_HALF_TRACK_Y },
    {-ODOM_HALF_WHEELBASE_X,  ODOM_HALF_TRACK_Y }
};

#if !USE_STEER_WHEEL
/**
  * @brief  全向轮正解：四轮实测线速度 -> 四轮速度矢量（固定 ±45° 安装）
  *         与 chassis_ctrl.c 中 chassis_vel_solve() 互为反函数：
  *             s_FR = ( vx + vy)/cos45 + Z    s_FL = ( vy - vx)/cos45 + Z
  *             s_RR = ( vx - vy)/cos45 + Z    s_RL = (-vy - vx)/cos45 + Z
  *         这里只做"轮速 -> 单轮速度矢量"，后续的 ω 最小二乘、旋转补偿、
  *         中位数求均值、单轮残差全部与舵轮分支共用。
  */
static void Odom_Omni_Wheel_Vector(const float wheel_speed[ODOM_WHEEL_NUM],
                                   float wheel_v_x[ODOM_WHEEL_NUM],
                                   float wheel_v_y[ODOM_WHEEL_NUM])
{
    /* 顺序 FR/FL/RR/RL，与 odom_wheel_pos 一致；x 前、y 左、逆时针为正 */
    static const float omni_cos[ODOM_WHEEL_NUM] =
    {
         0.7071068f,   /* FR = +45°  */
        -0.7071068f,   /* FL = +135° */
         0.7071068f,   /* RR = -45°  */
        -0.7071068f    /* RL = -135° */
    };
    static const float omni_sin[ODOM_WHEEL_NUM] =
    {
         0.7071068f,   /* FR = +45°  */
         0.7071068f,   /* FL = +135° */
        -0.7071068f,   /* RR = -45°  */
        -0.7071068f    /* RL = -135° */
    };
    uint8_t i;

    for (i = 0; i < ODOM_WHEEL_NUM; i++)
    {
        float s = wheel_speed[i] * ODOM_WHEEL_SPEED_SCALE * odom_wheel_dir[i];

        wheel_v_x[i] = s * omni_cos[i];
        wheel_v_y[i] = s * omni_sin[i];
    }
}
#endif

/**
  * @brief  逐轴预测：v += (a - bias) * dt   （仅 vx/vy 两轴）
  *         P = F*P*F' + Q,  F = [1 -dt; 0 1]
  */
static void Odom_KF_Predict(chassis_odom_t *odom, uint8_t axis, float acc, float dt)
{
    //单轴协方差
    float p00 = odom->P[axis][0][0];
    float p01 = odom->P[axis][0][1];
    float p10 = odom->P[axis][1][0];
    float p11 = odom->P[axis][1][1];
    //速度先验估计
    odom->v[axis] += (acc - odom->bias[axis]) * dt;
    //协方差先验估计
    p00 = p00 - dt * p01 - dt * (p10 - dt * p11);
    p01 = p01 - dt * p11;
    p10 = p10 - dt * p11;
    //加速度计噪声
    p00 += ODOM_ACC_NOISE * ODOM_ACC_NOISE * dt * dt;
    //角速度零漂
    p11 += ODOM_BIAS_RW * ODOM_BIAS_RW * dt;

    odom->P[axis][0][0] = p00;
    odom->P[axis][0][1] = p01;
    odom->P[axis][1][0] = p10;
    odom->P[axis][1][1] = p11;
}
//新息 ： 传感器实际测量值和预测值的差值
/**
  * @brief  计算新息与归一化新息平方（打滑时不更新状态也要算，用于门限判断）
  */
static void Odom_Innovation(chassis_odom_t *odom, uint8_t axis, float mear_raw_data)
{
    //单维度协方差 s:越小表示预测值的不确定性越大，不确定性大就意味着不可靠，大意味着可靠，因此： nis代表预测值是否
    float s = odom->P[axis][0][0] + ODOM_R_MEAS;
    float y = mear_raw_data - odom->v[axis];

    if (s < 1.0e-9f)
    {
        s = 1.0e-9f;
    }

    odom->innovation[axis] = y;
    odom->nis[axis] = y * y / s;
}

/**
  * @brief  逐轴量测更新，观测量为轮速里程计解算值（新息已提前算好）
  */
static void Odom_KF_Update(chassis_odom_t *odom, uint8_t axis)
{
    float p00 = odom->P[axis][0][0];
    float p01 = odom->P[axis][0][1];
    float p10 = odom->P[axis][1][0];
    float p11 = odom->P[axis][1][1];
    //误差
    float y = odom->innovation[axis];
    float s_meas = p00 + ODOM_R_MEAS;
    float k0;
    float k1;
    float np01;
    float np10;

    if (s_meas < 1.0e-9f)
    {
        s_meas = 1.0e-9f;
    }
    //卡尔曼增益
    k0 = p00 / s_meas;
    k1 = p10 / s_meas;
    //速度后验预测
    odom->v[axis] += k0 * y;
    //加速度噪声后验更新
    odom->bias[axis] += k1 * y;

    /* P = (I - K*H) * P */
    np01 = (1.0f - k0) * p01;
    np10 = p10 - k1 * p00;
    p11 = p11 - k1 * p01;
    p00 = (1.0f - k0) * p00;
    p01 = 0.5f * (np01 + np10);

    odom->P[axis][0][0] = p00;
    odom->P[axis][0][1] = p01;
    odom->P[axis][1][0] = p01;
    odom->P[axis][1][1] = p11;
}

/**
  * @brief  打滑结束/超时：用轮速重同步状态，避免滤波器被 IMU 积分误差拖死
  */
static void Odom_Resync(chassis_odom_t *odom, float vx, float vy, float vgx, float vgy, float w_wheel)
{
    uint8_t i;

    odom->v[0] = vx;
    odom->v[1] = vy;
    odom->v[2] = w_wheel;
    odom->w = w_wheel;
    odom->v_imu[0] = vgx;
    odom->v_imu[1] = vgy;
    odom->imu_align_cnt = 0;
    odom->slip_res = 0.0f;

    for (i = 0; i < 2; i++)
    {
        odom->P[i][0][0] = ODOM_P0_V;
        odom->P[i][0][1] = 0.0f;
        odom->P[i][1][0] = 0.0f;
        odom->P[i][1][1] = ODOM_P0_BIAS;
    }
    odom->w_p = ODOM_P0_W;

    odom->slip = false;
    odom->slip_cnt = 0;
    odom->slip_time_cnt = 0;
    odom->recover_cnt = 0;
    odom->slip_ratio = 0.0f;
}

/* Median of four values: an outlier always lands at an end of the sorted array, so a
 * single bad wheel cannot move it. Used as the robust centre for wheel gating. */
static float Odom_Median4(float x0, float x1, float x2, float x3)
{
    float t;

    if (x0 > x1) { t = x0; x0 = x1; x1 = t; }
    if (x2 > x3) { t = x2; x2 = x3; x3 = t; }
    if (x0 > x2) { t = x0; x0 = x2; x2 = t; }
    if (x1 > x3) { t = x1; x1 = x3; x3 = t; }
    if (x1 > x2) { t = x1; x1 = x2; x2 = t; }

    return 0.5f * (x1 + x2);
}

/**
  * @brief  滤波器初始化
  */
void Chassis_Odom_Init(chassis_odom_t *odom)
{
    uint8_t i;

    memset(odom, 0, sizeof(chassis_odom_t));

    for (i = 0; i < 2; i++)
    {
        odom->P[i][0][0] = ODOM_P0_V;
        odom->P[i][0][1] = 0.0f;
        odom->P[i][1][0] = 0.0f;
        odom->P[i][1][1] = ODOM_P0_BIAS;
    }
    odom->w_p = ODOM_P0_W;

    odom->w_sign = 1;
    odom->init = true;
    odom->started = false;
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
    float singal_wheel_v_x[ODOM_WHEEL_NUM];
    float singal_wheel_v_y[ODOM_WHEEL_NUM];

    float vx_in_chassis_ord_by_motor_speed_pre_filter;
    float vy_in_chassis_ord_by_motor_speed_pre_filter;

    float sum_x;
    float sum_y;

    float alpha;
    //融合后底盘
    float w_chassis_mix;
    //通过大yaw电机转速得到的底盘自转角速度（未扣零偏）
    float chassis_gyro_w_with_bias;
    //扣除静止时学到的零偏后的底盘角速度
    float chassis_gyro_w_no_bias;
    //纯论速计算出来的角速度
    float w_wheel;
    //
    float rot_mismatch;
    float vx_in_chassis_prev;
    float vy_in_chassis_prev;
    float nis_max;
    //大yaw系下的IMU速度
    float w_in_gimbal;
    float th;
    float ct;
    float st;
    float vg_x;
    float vg_y;
    float slip_res;
    float ac_x_in_chassis_sys;
    float ac_y_in_chassis_sys;
    bool rot_slip;
    float ratio;
    bool gate;
    bool static_now;
    uint8_t i;
    uint8_t n;

    if ((dt < 0.0001f) || (dt > 0.02f))
    {
        return;
    }

    if (!odom->init)
    {
        Chassis_Odom_Init(odom);
    }

    /* ---------------- 1. 轮速里程计：单轮速度矢量 ---------------- */
#if USE_STEER_WHEEL
    for (i = 0; i < ODOM_WHEEL_NUM; i++)
    {
        //轮子实际线速度
        float s = wheel_speed[i] * ODOM_WHEEL_SPEED_SCALE * odom_wheel_dir[i];
        //估计的单个轮子的xy轴速度
        singal_wheel_v_x[i] = s * arm_cos_f32(wheel_angle[i]);
        singal_wheel_v_y[i] = s * arm_sin_f32(wheel_angle[i]);
    }
#else
    /* 全向：没有舵机，安装角固定，直接调封装好的正解 */
    (void)wheel_angle;
    Odom_Omni_Wheel_Vector(wheel_speed, singal_wheel_v_x, singal_wheel_v_y);
#endif
    //最小二乘法拟合w
    /* 轮速角速度：omega = Σ(r × v) / Σ|r|^2，与轮速同一坐标系，无需外部符号标定 */
    sum_x = 0.0f;
    sum_y = 0.0f;
    for (i = 0; i < ODOM_WHEEL_NUM; i++)
    {
        sum_x += odom_wheel_pos[i][0] * singal_wheel_v_y[i] - odom_wheel_pos[i][1] * singal_wheel_v_x[i];
        sum_y += odom_wheel_pos[i][0] * odom_wheel_pos[i][0] +
                 odom_wheel_pos[i][1] * odom_wheel_pos[i][1];
    }
    w_wheel = (sum_y > 1.0e-6f) ? (sum_x / sum_y) : 0.0f;

    /* 纯底盘论速计观测值，不依赖 IMU，可在大yaw转动时作为自转角的观测量 */
    odom->wheel_w = w_wheel;

    /* 学习陀螺仪 z 与车体正转向的符号关系（只学一次关系，量值仍用陀螺仪） */
    if ((fabsf(gyro_z) > ODOM_GYRO_LEARN_TH) && (fabsf(w_wheel) > ODOM_GYRO_LEARN_TH))
    {
        int8_t sign_new = ((gyro_z * w_wheel) > 0.0f) ? 1 : -1;

        if (sign_new != odom->w_sign)
        {
            /* 符号关系翻转：此前的零偏估计作废，状态本身是物理量不受影响 */
            odom->w_sign = sign_new;
            odom->gyro_bias = 0.0f;
            odom->w_p = ODOM_P0_W;
        }
    }
    /*大yaw电机和大yaw陀螺仪做差得到底盘的绝对转速，原始值，之后扣除陀螺仪零漂 */
    chassis_gyro_w_with_bias = (float)odom->w_sign * gyro_z;
    chassis_gyro_w_no_bias = chassis_gyro_w_with_bias - odom->gyro_bias;

    /* ---------------- 1.5 底盘自转角速度 omega 通道 ----------------
     * 单状态卡尔曼：
     *   预测：角速度缓变；
     *   观测1：陀螺仪角速度（权重高，决定动态响应）；
     *   观测2：轮速解算角速度（权重很低，正常情况下几乎不起作用；
     *          陀螺读数卡0时自动切为备份角速度源，打滑时不采信）。
     */
    if ((!odom->slip) && (fabsf(chassis_gyro_w_no_bias) < ODOM_GYRO_FAULT_W) &&
        (fabsf(w_wheel) > ODOM_GYRO_FAULT_WHEEL_W))
    {
        if (odom->gyro_fault_cnt < 0xFFFFU)
        {
            odom->gyro_fault_cnt++;
        }
    }
    else
    {
        odom->gyro_fault_cnt = 0;
        odom->gyro_fault = false;
    }
    if (odom->gyro_fault_cnt >= ODOM_GYRO_FAULT_CNT)
    {
        odom->gyro_fault = true;
    }

    if (!odom->started)
    {
        odom->v[2] = w_wheel;
        odom->w_p = ODOM_P0_W;
        odom->innovation[2] = 0.0f;
        odom->nis[2] = 0.0f;
    }
    else
    {
        float p = odom->w_p + ODOM_W_Q * dt;
        float k;

        if (p > ODOM_W_P_MAX)
        {
            p = ODOM_W_P_MAX;
        }

        /* 观测1：陀螺仪角速度 */
        if (!odom->gyro_fault)
        {
            k = p / (p + ODOM_R_GYRO_W);
            odom->v[2] += k * (chassis_gyro_w_no_bias - odom->v[2]);
            p *= (1.0f - k);
        }

        /* 观测2：轮速角速度（慢速修正） */
        if (!odom->slip)
        {
            float y_w = w_wheel - odom->v[2];

            odom->innovation[2] = y_w;
            odom->nis[2] = y_w * y_w / (p + ODOM_R_W_MEAS);

            k = p / (p + ODOM_R_W_MEAS);
            odom->v[2] += k * y_w;
            p *= (1.0f - k);
        }
        else
        {
            odom->innovation[2] = w_wheel - odom->v[2];
            odom->nis[2] = 0.0f;
        }

        odom->w_p = p;
    }
    w_chassis_mix = odom->v[2];

    /* IMU sits on the big yaw joint: its z rate differs from the chassis rate by the
     * joint rate, and the joint angle rotates the IMU frame against the chassis frame. */
    w_in_gimbal = (float)odom->w_sign * gyro_z_imu;
    th  = ODOM_GIMBAL_ANGLE_DIR * (float)odom->w_sign * big_yaw_diff_angle;
    ct  = arm_cos_f32(th);
    st  = arm_sin_f32(th);

    /* ---------------- 2. IMU 有效性与低通 ---------------- */
    if ((fabsf(acc_x) < 100.0f) && (fabsf(acc_y) < 100.0f))
    {
        odom->imu_valid = true;
    }
    else
    {
        odom->imu_valid = false;
        acc_x = 0.0f;
        acc_y = 0.0f;
    }

    /* Remove the rigid body rotation component from every wheel vector:
     *   v_rot = w x r = (-w * p_y, w * p_x)
     * After subtraction the four vectors describe pure translation only, so a
     * spinning chassis no longer looks like four outliers and a single
     * rejected wheel cannot inject a fake translation of |w| * R / n. */
     //四个轮子平移速度
    /* w 现在是融合后的角速度（陀螺+轮速），不再依赖加速度计是否有效 */
    //单轮
    for (i = 0; i < ODOM_WHEEL_NUM; i++)
    {
        singal_wheel_v_x[i] += w_chassis_mix * odom_wheel_pos[i][1];
        singal_wheel_v_y[i] -= w_chassis_mix * odom_wheel_pos[i][0];
    }

    /* Robust centre: per-axis median of the four wheel velocities. A rejected wheel
     * no longer pulls the reference like it would with a mean, so the gate below
     * applies to the true deviation instead of 0.75 of it. */
    {
        //取中位数
        float cx = Odom_Median4(singal_wheel_v_x[0], singal_wheel_v_x[1], singal_wheel_v_x[2], singal_wheel_v_x[3]);
        float cy = Odom_Median4(singal_wheel_v_y[0], singal_wheel_v_y[1], singal_wheel_v_y[2], singal_wheel_v_y[3]);
        sum_x = 0.0f;
        sum_y = 0.0f;
        n = 0;
        for (i = 0; i < ODOM_WHEEL_NUM; i++)
        {
            float dx = singal_wheel_v_x[i] - cx;
            float dy = singal_wheel_v_y[i] - cy;

            if ((dx * dx + dy * dy) <= (ODOM_ROBUST_GATE * ODOM_ROBUST_GATE))
            {
                sum_x += singal_wheel_v_x[i];
                sum_y += singal_wheel_v_y[i];
                n++;
            }
        }
        if (n >= 2)
        {
            vx_in_chassis_ord_by_motor_speed_pre_filter = sum_x / (float)n;
            vy_in_chassis_ord_by_motor_speed_pre_filter = sum_y / (float)n;
        }
        else
        {
            /* Nobody agrees with the centre: keep the robust centre, not the mean */
            vx_in_chassis_ord_by_motor_speed_pre_filter = cx;
            vy_in_chassis_ord_by_motor_speed_pre_filter = cy;
        }
    }

    alpha = dt / (ODOM_ACC_LPF_TAU + dt);
    if (alpha > 1.0f)
    {
        alpha = 1.0f;
    }

    /* 首拍：直接用轮速装填，避免从 0 收敛 */
    if (!odom->started)
    {
        odom->v[0] = vx_in_chassis_ord_by_motor_speed_pre_filter;
        odom->v[1] = vy_in_chassis_ord_by_motor_speed_pre_filter;
        odom->wheel_v[0] = vx_in_chassis_ord_by_motor_speed_pre_filter;
        odom->wheel_v[1] = vy_in_chassis_ord_by_motor_speed_pre_filter;
        odom->acc_lpf_in_big_yaw_sys[0] = 0.0f;
        odom->acc_lpf_in_big_yaw_sys[1] = 0.0f;
        odom->v_imu[0] = ct * vx_in_chassis_ord_by_motor_speed_pre_filter + st * vy_in_chassis_ord_by_motor_speed_pre_filter;
        odom->v_imu[1] = -st * vx_in_chassis_ord_by_motor_speed_pre_filter + ct * vy_in_chassis_ord_by_motor_speed_pre_filter;
        odom->imu_align_cnt = 0;
        odom->slip_res = 0.0f;
        odom->w = odom->v[2];
        odom->started = true;
        return;
    }
    //大yaw坐标系下陀螺仪加速度一阶低通
    odom->acc_lpf_in_big_yaw_sys[0] += alpha * ((acc_x * ODOM_SIGN_IMU_X) - odom->acc_lpf_in_big_yaw_sys[0]);
    odom->acc_lpf_in_big_yaw_sys[1] += alpha * ((acc_y * ODOM_SIGN_IMU_Y) - odom->acc_lpf_in_big_yaw_sys[1]);

    /* The IMU sits on the big yaw joint: its x/y axes are rotated by th against the
     * chassis axes. The yaw rate is a scalar about the shared z axis and needs no
     * rotation, but the acceleration vector must be rotated before it can drive a
     * chassis-frame velocity state. a_chassis = Rz(th) * a_imu */
    //大yaw系转底盘系
    ac_x_in_chassis_sys = ct * odom->acc_lpf_in_big_yaw_sys[0] - st * odom->acc_lpf_in_big_yaw_sys[1];
    ac_y_in_chassis_sys = st * odom->acc_lpf_in_big_yaw_sys[0] + ct * odom->acc_lpf_in_big_yaw_sys[1];
    odom->imu_acc_chassis[0] = ac_x_in_chassis_sys;
    odom->imu_acc_chassis[1] = ac_y_in_chassis_sys;

    /* IMU velocity channel in the big yaw frame, driven by the accelerometer only:
     *   dv/dt = a - w x v
     * When a wheel slips the wheel speed is wrong but body acceleration is still real,
     * so this channel is the reference for slip detection. */
    if (odom->imu_valid)
    {
        float ax = odom->v_imu[0];
        float ay = odom->v_imu[1];
        //积分得加速度
        odom->v_imu[0] = ax + (odom->acc_lpf_in_big_yaw_sys[0] + w_in_gimbal * ay) * dt;
        odom->v_imu[1] = ay + (odom->acc_lpf_in_big_yaw_sys[1] - w_in_gimbal * ax) * dt;
    }

    /* ---------------- 3. 预测 ---------------- */
    vx_in_chassis_prev = odom->v[0];
    vy_in_chassis_prev = odom->v[1];
    //先验估计：根据上一周期预测的速度和当前加速度对当次的速度进行预测
    Odom_KF_Predict(odom, X_AXIS, ac_x_in_chassis_sys, dt);
    Odom_KF_Predict(odom, Y_AXIS, ac_y_in_chassis_sys, dt);

#if ODOM_USE_ROT_COUPLING
    /* 车体坐标系下 dv/dt = a - ω × v */
    odom->v[X_AXIS] += w_chassis_mix * vy_in_chassis_prev * dt;
    odom->v[Y_AXIS] -= w_chassis_mix * vx_in_chassis_prev * dt;
#endif

    if (odom->slip)
    {
        /* 打滑期间增加速度方差，反映模型不再准确 */
        odom->P[0][0][0] += ODOM_SLIP_Q_V;
        odom->P[1][0][0] += ODOM_SLIP_Q_V;
    }
    /* ---------------- 4. 新息 / 量测更新 ---------------- */
    Odom_Innovation(odom, X_AXIS, vx_in_chassis_ord_by_motor_speed_pre_filter);
    Odom_Innovation(odom, Y_AXIS, vy_in_chassis_ord_by_motor_speed_pre_filter);
    /* 新息超过门限先做野值剔除，避免打滑刚发生的几拍把零偏状态带偏；
     * 打滑状态确认后完全不采信轮速，只靠 IMU 递推，等牵引恢复后再重同步
     */
    if (!odom->slip)
    {
        if (odom->nis[0] <= ODOM_NIS_GATE)
        {
            Odom_KF_Update(odom, 0);
        }
        if (odom->nis[1] <= ODOM_NIS_GATE)
        {
            Odom_KF_Update(odom, 1);
        }
    }
    /* ---------------- 5. 整车打滑判定 ---------------- */
    nis_max = (odom->nis[0] > odom->nis[1]) ? odom->nis[0] : odom->nis[1];
    /* Slip detection runs in the big yaw frame, where the IMU lives.
     * Rotate the wheel velocity from chassis to yaw coordinates: vyaw = Rz(-th) * v */
    vg_x =  ct * vx_in_chassis_ord_by_motor_speed_pre_filter + st * vy_in_chassis_ord_by_motor_speed_pre_filter;
    vg_y = -st * vx_in_chassis_ord_by_motor_speed_pre_filter + ct * vy_in_chassis_ord_by_motor_speed_pre_filter;
    slip_res = sqrtf((vg_x - odom->v_imu[0]) * (vg_x - odom->v_imu[0]) +
                     (vg_y - odom->v_imu[1]) * (vg_y - odom->v_imu[1]));
    if (!odom->imu_valid)
    {
        /* No reference channel: chase the wheels so that a returning valid IMU
         * does not immediately look like slip. */
        odom->v_imu[0] = vg_x;
        odom->v_imu[1] = vg_y;
        odom->imu_align_cnt = 0;
        slip_res = 0.0f;
    }
    else if (slip_res <= ODOM_IMU_ALIGN_TH)
    {
        if (odom->imu_align_cnt < 0xFFFFU)
        {
            odom->imu_align_cnt++;
        }

        if (odom->imu_align_cnt >= ODOM_IMU_ALIGN_CNT)
        {
            /* Long agreement: re-align to the wheels to remove integration drift */
            odom->v_imu[0] = vg_x;
            odom->v_imu[1] = vg_y;
            odom->imu_align_cnt = 0;
            slip_res = 0.0f;
        }
    }
    else
    {
        odom->imu_align_cnt = 0;
    }

    odom->slip_res = slip_res;

    /* Wheel yaw rate against the gyro: steered wheel blocked or the body spun by a hit.
     * 这里故意用原始陀螺角速度而不是融合后的 w，保证打滑判据不被轮速观测“稀释” */
    rot_mismatch = fabsf(chassis_gyro_w_no_bias - w_wheel);
    rot_slip = (fabsf(chassis_gyro_w_no_bias) > ODOM_ROT_SLIP_MIN_W) &&
               (rot_mismatch > (ODOM_ROT_SLIP_REL * fabsf(chassis_gyro_w_no_bias) + ODOM_ROT_SLIP_TH));

    if (odom->imu_valid)
    {
        gate = (slip_res > ODOM_IMU_SLIP_TH) || rot_slip;
    }
    else
    {
        /* Reference channel missing: fall back to the innovation gate */
        gate = (nis_max > ODOM_NIS_GATE) || rot_slip;
    }

    if (gate)
    {
        if (odom->slip_cnt < 0xFFFFU)
        {
            odom->slip_cnt++;
        }
        odom->recover_cnt = 0;
    }
    else
    {
        odom->slip_cnt = 0;
        if (odom->recover_cnt < 0xFFFFU)
        {
            odom->recover_cnt++;
        }
    }
    if (odom->slip)
    {
        if (odom->slip_time_cnt < 0xFFFFU)
        {
            odom->slip_time_cnt++;
        }
    }
    else
    {
        odom->slip_time_cnt = 0;
    }

    if ((!odom->slip) && (odom->slip_cnt >= ODOM_SLIP_ENTER_CNT))
    {
        /* 轮速与 IMU 预测持续不一致 -> 判定打滑 */
        odom->slip = true;
        odom->slip_time_cnt = 0;
    }
    else if (odom->slip &&
             ((odom->recover_cnt >= ODOM_SLIP_EXIT_CNT) || (odom->slip_time_cnt >= ODOM_SLIP_MAX_CNT)))
    {
        /* 牵引恢复（或打滑超时保护）-> 用轮速重同步 */
        Odom_Resync(odom, vx_in_chassis_ord_by_motor_speed_pre_filter, vy_in_chassis_ord_by_motor_speed_pre_filter, vg_x, vg_y, w_wheel);
    }
    ratio = nis_max / ODOM_NIS_GATE;
    if (ratio > 1.0f)
    {
        ratio = 1.0f;
    }
    odom->slip_ratio += 0.02f * (ratio - odom->slip_ratio);
    if (odom->slip)
    {
        odom->slip_ratio = 1.0f;
    }

    /* ---------------- 6. 单轮残差 / 单轮打滑 ---------------- */
    for (i = 0; i < ODOM_WHEEL_NUM; i++)
    {
        float dx = singal_wheel_v_x[i] - vx_in_chassis_ord_by_motor_speed_pre_filter;
        float dy = singal_wheel_v_y[i] - vy_in_chassis_ord_by_motor_speed_pre_filter;
        odom->residual[i] = sqrtf(dx * dx + dy * dy);
        if ((fabsf(w_chassis_mix) < ODOM_WHEEL_RES_GYRO_GATE) && (odom->residual[i] > ODOM_WHEEL_RES_TH))
        {
            if (odom->wheel_slip_cnt[i] < 0xFFFFU)
            {
                odom->wheel_slip_cnt[i]++;
            }
        }
        else if (odom->wheel_slip_cnt[i] > 0U)
        {
            odom->wheel_slip_cnt[i]--;
        }

        odom->wheel_slip[i] = (odom->wheel_slip_cnt[i] >= ODOM_WHEEL_SLIP_CNT);
    }

    /* ---------------- 7. 静止检测 / 零速修正 ---------------- */
    /* 打滑时轮速不可信，不做零速修正；同时要求轮速解算角速度也很小，
     * 否则陀螺失效时会把“其实在自转”误判成静止并把角速度按死在 0 */
    static_now = (!odom->slip) &&
                 (fabsf(vx_in_chassis_ord_by_motor_speed_pre_filter) < ODOM_STATIC_V_TH) &&
                 (fabsf(vy_in_chassis_ord_by_motor_speed_pre_filter) < ODOM_STATIC_V_TH) &&
                 (fabsf(odom->acc_lpf_in_big_yaw_sys[0]) < ODOM_STATIC_A_TH) &&
                 (fabsf(odom->acc_lpf_in_big_yaw_sys[1]) < ODOM_STATIC_A_TH) &&
                 (fabsf(w_chassis_mix) < ODOM_STATIC_W_TH) &&
                 (fabsf(w_wheel) < ODOM_STATIC_W_TH);
    //判断是否静止
    if (static_now)
    {
        if (odom->static_cnt < 0xFFFFU)
        {
            odom->static_cnt++;
        }
    }
    else
    {
        odom->static_cnt = 0;
    }
    //静止判定超过250次计数后判定静止
    if (odom->static_cnt > ODOM_STATIC_CNT)
    {
        for (i = 0; i < 2; i++)
        {
            odom->v[i] = 0.0f;
            odom->P[i][0][0] = 1.0e-4f;
            odom->P[i][0][1] = 0.0f;
            odom->P[i][1][0] = 0.0f;
            odom->P[i][1][1] = ODOM_P0_BIAS;
        }
        /* 角速度通道同样做零速修正 */
        odom->v[2] = 0.0f;
        odom->w_p = ODOM_P0_W;
        odom->slip = false;
        odom->slip_cnt = 0;
        odom->slip_time_cnt = 0;
        /* The bias state lives in the chassis frame, so learn it from a_chassis */
        odom->bias[0] += 0.002f * (ac_x_in_chassis_sys - odom->bias[0]);
        odom->bias[1] += 0.002f * (ac_y_in_chassis_sys - odom->bias[1]);
        /* 静止时角速度真值为 0，用未扣零偏的原始值学习陀螺零偏（避免退化） */
        odom->gyro_bias += 0.002f * (chassis_gyro_w_with_bias - odom->gyro_bias);
        odom->v_imu[0] = 0.0f;
        odom->v_imu[1] = 0.0f;
        odom->imu_align_cnt = 0;
        odom->slip_res = 0.0f;
        odom->recover_cnt = ODOM_SLIP_EXIT_CNT;
        odom->slip_ratio = 0.0f;
        odom->w = 0.0f;
    }

    /* ---------------- 8. Save wheel velocity (exported as actual chassis velocity) ---------------- */
    odom->wheel_v[0] = vx_in_chassis_ord_by_motor_speed_pre_filter;
    odom->wheel_v[1] = vy_in_chassis_ord_by_motor_speed_pre_filter;
    odom->w = odom->v[2];
}
