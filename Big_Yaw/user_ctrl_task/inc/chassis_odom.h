/**
  ******************************************************************************
  * @file    chassis_odom.h
  * @brief   车体速度估计（舵轮轮速里程计 + IMU）与打滑检测
  *
  * 思路：
  *   1. 轮速里程计：用四个舵轮的实测转向角 + 轮速，得到每个轮子处的速度矢量，
  *      求均值即为车体速度（四轮对称布置时车体自转项在均值中自动抵消）；
  *      同时由 Σ(r×v)/Σ|r|^2 估计车体角速度。
  *   2. IMU：加速度计做重力补偿后作为卡尔曼滤波的输入（预测），
  *      陀螺仪 z 轴用于车体旋转坐标系下的耦合项 dv/dt = a - ω×v；
  *      陀螺仪与车体正转向的符号关系由上电后的实际转向自动学习。
  *   3. 卡尔曼滤波：逐轴解耦，状态 x = [v, a_bias]，
  *      观测量为轮速里程计速度，零偏状态用来吃掉加速度计零偏/安装角误差。
  *      第三个轴为底盘自转角速度 omega：以陀螺仪角速度为主、轮速解算角速度为备份观测，
  *      正常时角速度基本跟随陀螺；陀螺读数卡0时自动切到轮速角速度，打滑时只信陀螺。
  *   4. 打滑检测（四层）：
  *        - 新息门限(NIS)：轮速与 IMU 预测差异过大（同时用于野值剔除）；
  *        - 轮加速度一致性：轮速微分与 IMU 加速度差异过大；
  *        - 单轮残差：某个轮子速度矢量与车体速度不一致；
  *        - 转向一致性：轮速推算角速度与陀螺仪角速度不一致。
  *      确认打滑后完全忽略轮速、仅靠 IMU 递推；牵引恢复或超时后用轮速重同步。
  *
  * 使用：
  *      Chassis_Odom_Init(&odom);
  *      每次(建议1kHz)调用：
  *      Chassis_Odom_Update(&odom, wheel_speed, wheel_angle, ax, ay, gz, dt);
  *      输出：odom.v[0] / odom.v[1]（底盘坐标系 m/s）、odom.slip、odom.wheel_slip[4]
  ******************************************************************************
  */
#ifndef CHASSIS_ODOM_H
#define CHASSIS_ODOM_H

#include "stdint.h"
#include "stdbool.h"

/* ===================== 机械 / 标定参数（按实车确认） ===================== */
// 轮心相对底盘中心的位置（m），用于轮速角速度估计
#define ODOM_HALF_WHEELBASE_X       0.18f
#define ODOM_HALF_TRACK_Y           0.27f

// 轮速整体标定：若融合速度整体偏大/偏小，改这里
// （CHASSIS_LINER_SPEED 用的是 REDUTION_RATIO，注意与底盘控制里的 REDUCE_RATE 对齐）
#define ODOM_WHEEL_SPEED_SCALE      1.0f

// 轮子“沿指向正转”对应的电机转速符号：FR / FL / RR / RL
// 与 chassis_ctrl.c 中 Chassis_Cal() 里 speed_liner_vel 的 ±1 保持一致
#define ODOM_WHEEL_DIR_FR          (-1.0f)
#define ODOM_WHEEL_DIR_FL          ( 1.0f)
#define ODOM_WHEEL_DIR_RR          (-1.0f)
#define ODOM_WHEEL_DIR_RL          ( 1.0f)

// 坐标/方向标定：推车前进时 fused v_x 应为正
#define ODOM_SIGN_IMU_X             1.0f
#define ODOM_SIGN_IMU_Y             1.0f

// 旋转耦合项（小陀螺时更准）：若自转时估计明显变差，把这里改成 0
#define ODOM_USE_ROT_COUPLING       1

// 传入的角速度是否使用“已扣除大yaw关节角速度的底盘自转角速度”
// （本板 IMU 在大yaw上，为 1 时更准确；改成 0 则直接用陀螺仪原始值）
#define ODOM_USE_CHASSIS_W          1

/* ===================== 卡尔曼滤波参数 ===================== */
#define ODOM_ACC_LPF_TAU            0.006f    // IMU 加速度低通时间常数(s)，约 26Hz
#define ODOM_ACC_NOISE              0.80f     // 加速度计噪声 std (m/s^2)
#define ODOM_BIAS_RW                0.03f     // 零偏随机游走 (m/s^2)/sqrt(s)
#define ODOM_R_MEAS                 0.0025f   // 轮速测量噪声方差 (m/s)^2，约 0.05m/s
#define ODOM_P0_V                   0.01f     // 初始速度方差
#define ODOM_P0_BIAS                0.25f     // 初始零偏方差
#define ODOM_SLIP_Q_V               1.0e-5f   // 打滑期间每拍额外膨胀的速度方差（应对碰撞/滑移）
/* ---- 第三轴：底盘自转角速度 omega ---- */
#define ODOM_P0_W                   0.09f     // 初始角速度方差 (rad/s)^2
#define ODOM_W_Q                    1.0f      // 角速度过程噪声 (rad/s)^2/s（缓变模型）
#define ODOM_W_P_MAX                0.01f     // 角速度方差上限
#define ODOM_R_GYRO_W               1.0e-4f   // 陀螺角速度测量噪声方差 (rad/s)^2，约0.01rad/s
#define ODOM_R_W_MEAS               0.40f     // 轮速角速度测量噪声方差 (rad/s)^2，约0.63rad/s（慢速修正）
#define ODOM_GYRO_FAULT_W           0.05f     // 陀螺故障判据：陀螺角速度接近0 (rad/s)
#define ODOM_GYRO_FAULT_WHEEL_W     0.50f     // 陀螺故障判据：轮速角速度明显不为0 (rad/s)
#define ODOM_GYRO_FAULT_CNT         300       // 陀螺故障确认计数 (1kHz -> 300ms)

/* ===================== 打滑检测参数 ===================== */
#define ODOM_NIS_GATE               16.0f     // 新息门限（约4σ），越小越敏感
#define ODOM_SLIP_ENTER_CNT         10        // 连续超限多少次进入打滑（1kHz -> 10ms）
#define ODOM_SLIP_EXIT_CNT          200       // 连续正常多少次退出打滑（1kHz -> 200ms）
#define ODOM_SLIP_MAX_CNT           1500      // 打滑最长持续计数，超时强制重同步（1kHz -> 1.5s）
#define ODOM_IMU_SLIP_TH            0.40f     // slip threshold on |v_wheel - v_imu| in the big yaw frame (m/s)
#define ODOM_IMU_ALIGN_TH           0.15f     // re-align threshold for the IMU velocity channel (m/s)
#define ODOM_IMU_ALIGN_CNT          200       // consecutive aligned frames before re-align (1kHz -> 200ms)
#define ODOM_GIMBAL_ANGLE_DIR       1.0f      // sign of big yaw angle vs IMU +z; flip to -1.0f if mounted reversed
#define ODOM_ROT_SLIP_MIN_W         0.80f     // 转向打滑检查的最小角速度 (rad/s)
#define ODOM_ROT_SLIP_REL           0.50f     // 转向打滑相对门限（容忍轮距/半径误差）
#define ODOM_ROT_SLIP_TH            0.50f     // 转向打滑绝对门限 (rad/s)
#define ODOM_GYRO_LEARN_TH          0.30f     // 学习“陀螺仪 z 与车体转向”符号时的最小角速度 (rad/s)
#define ODOM_ROBUST_GATE            0.20f     // 求均值时剔除野值的门限 (m/s)
#define ODOM_WHEEL_RES_TH           0.50f     // 单轮残差阈值 (m/s)
#define ODOM_WHEEL_SLIP_CNT         20        // 单轮连续超限计数
#define ODOM_WHEEL_RES_GYRO_GATE    0.50f     // 自转较快时不判单轮打滑 (rad/s)
#define ODOM_STATIC_V_TH            0.05f     // 静止判定：速度阈值 (m/s)
#define ODOM_STATIC_A_TH            0.80f     // 静止判定：加速度阈值 (m/s^2)
#define ODOM_STATIC_W_TH            0.15f     // 静止判定：角速度阈值 (rad/s)
#define ODOM_STATIC_CNT             250       // 静止保持计数（1kHz -> 250ms）
typedef enum
{
  X_AXIS=0,
  Y_AXIS=1
}ACCEL_LOOP;
typedef struct
{
    /* ---- 输出 ---- */
    float v[3];                     // 融合状态：vx, vy (m/s), omega (rad/s)
    float wheel_v[2];               // 轮速里程计速度（底盘坐标系, m/s）
    float w;                        // 融合后的底盘自转角速度 (rad/s)
    float wheel_w;                  // 轮速解算的底盘自转角速度 (rad/s)
    float innovation[3];            // 新息 = 轮式里程计观测轮速 - 预测，反映实际观测转速和预测转速的差异
    float nis[3];                   // 归一化新息平方
    float residual[4];              // 单轮残差 (m/s)
    float slip_ratio;               // 0~1 打滑程度（调试用）
    float slip_res;                 // |v_wheel - v_imu| residual, for debug (m/s)
    bool  slip;                     // 整车打滑：轮速不可信
    bool  wheel_slip[4];            // 单轮打滑

    /* ---- 内部状态 ---- */
    float bias[2];                  // 加速度计零偏估计 (m/s^2)
    float gyro_bias;                // 陀螺零偏估计 (rad/s)，仅在静止时学习
    //0: x轴  1：y轴
    float P[2][2][2];               // vx/vy 的 2x2 协方差
    float w_p;                      // 角速度通道方差 (rad/s)^2
    float acc_lpf_in_big_yaw_sys[2];               // LPF of the IMU acceleration, big yaw frame (m/s^2)
    float imu_acc_chassis[2];           // same acceleration rotated into the chassis frame (m/s^2)
    //imu估计速度
    float v_imu[2];                 // IMU dead-reckoned velocity in the big yaw frame (m/s)
    uint16_t imu_align_cnt;
    uint16_t slip_cnt;
    uint16_t recover_cnt;
    uint16_t slip_time_cnt;
    uint16_t static_cnt;
    uint16_t wheel_slip_cnt[4];
    uint16_t gyro_fault_cnt;        // 陀螺故障确认计数
    int8_t   w_sign;                // 陀螺仪 z 轴与车体正转向的符号关系（自动学习）
    bool gyro_fault;                // 陀螺角速度异常（读数卡0而轮速在转）
    bool imu_valid;
    bool init;
    bool started;
} chassis_odom_t;

/**
 * @brief  滤波器初始化（结构体清零 + 协方差初值）
 */
void Chassis_Odom_Init(chassis_odom_t *odom);

/**
 * @brief  速度估计 + 打滑检测，建议 1kHz 调用
 * @param  odom        滤波器
 * @param  wheel_speed 4个轮子的线速度 (m/s)，电机转速符号，顺序 FR/FL/RR/RL
 * @param  wheel_angle 4个轮子相对底盘+x 的指向角 (rad)，顺序 FR/FL/RR/RL
 * @param  acc_x       重力补偿后的车体 x 加速度 (m/s^2)
 * @param  acc_y       重力补偿后的车体 y 加速度 (m/s^2)
 * @param  gyro_z      车体 z 轴角速度 (rad/s)
 * @param  gyro_z_imu  raw IMU z rate in the big yaw frame (rad/s)
 * @param  gimbal_angle big yaw angle relative to the chassis (rad)
 * @param  dt          周期 (s)
 */
void Chassis_Odom_Update(chassis_odom_t *odom,
                         const float wheel_speed[4],
                         const float wheel_angle[4],
                         float acc_x,
                         float acc_y,
                         float gyro_z,
                         float gyro_z_imu,
                         float gimbal_angle,
                         float dt);

#endif
