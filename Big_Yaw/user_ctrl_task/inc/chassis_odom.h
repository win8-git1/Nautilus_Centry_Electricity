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
  *   3. 卡尔曼滤波：四状态联合估计，状态 x = [vx, vy, bias_x, bias_y]，
  *      车体旋转带来的 xy 速度耦合（-ω×v）包含在状态转移矩阵 F 中，
  *      观测量为轮速里程计速度，零偏状态用来吃掉加速度计零偏/安装角误差。
  *      底盘自转角速度 omega 单独做单状态滤波：以陀螺仪角速度为主、轮速解算角速度为备份观测。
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
  *      输出：odom.kf.v_out[0/1]（融合速度，底盘坐标系 m/s）、
  *            odom.ctx.chassis_v_x/y_estimate（轮速原始估计）、odom.slip、odom.wheel_slip[4]
  ******************************************************************************
  */
#ifndef CHASSIS_ODOM_H
#define CHASSIS_ODOM_H

#include "stdint.h"
#include "stdbool.h"
#include "arm_math.h"
#define USE_NUC_VEL 1
//底盘xy轴旋转半径
#define COS_PI_4 0.707106781186f
#define ODOM_CHASSIS_RADIUS_X       (0.2f*COS_PI_4)
#define ODOM_CHASSIS_RADIUS_Y       (0.2f*COS_PI_4)

// 轮子“沿指向正转”对应的电机转速符号：FR / FL / RR / RL
// 与 chassis_ctrl.c 中 Chassis_Cal() 里 speed_liner_vel 的 ±1 保持一致
#define ODOM_WHEEL_DIR_FR          (-1.0f)
#define ODOM_WHEEL_DIR_FL          ( 1.0f)
#define ODOM_WHEEL_DIR_RR          (-1.0f)
#define ODOM_WHEEL_DIR_RL          ( 1.0f)


// 旋转耦合项（小陀螺时更准）：若自转时估计明显变差，把这里改成 0
#define ODOM_USE_ROT_COUPLING       1

/* ===================== 卡尔曼滤波参数 ===================== */
#define ODOM_ACC_LPF_TAU            0.3f    // IMU 加速度低通时间常数(s)，约 26Hz
#define ODOM_ACC_NOISE              0.30f     // 加速度计噪声 std (m/s^2)
#define ODOM_BIAS_RW                0.03f     // 零偏随机游走 (m/s^2)/sqrt(s)
//
#define ODOM_R_MEAS                 0.0025f   // 轮速测量噪声方差 (m/s)^2，约 0.05m/s
//
#define ODOM_P0_V                   0.05f     // 初始速度方差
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
#define ODOM_ROT_SLIP_MIN_W         0.80f     // 转向打滑检查的最小角速度 (rad/s)
#define ODOM_ROT_SLIP_REL           0.50f     // 转向打滑相对门限（容忍轮距/半径误差）
#define ODOM_ROT_SLIP_TH            0.50f     // 转向打滑绝对门限 (rad/s)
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
typedef struct // 单个轮子在一个控制周期内的全部贡献
{
	bool  if_alive;	// 舵与轮是否离线
	float steer_cos; // 实测舵角的余弦
	float steer_sin; // 实测舵角的正弦
	float confidence_level_weight;	   // 该轮子的置信度权重；离线或被剔除后为0
  //
	float wheel_v_x_raw;
	float wheel_v_y_raw; //原始解算出来的速度

    float wheel_v_x_expect_w; // 剥离旋转后的x方向转速，单位rpm
    float wheel_v_y_expect_w; // 剥离旋转后的y方向转速，单位rpm
} odom_wheel_t;

typedef struct // 单个控制周期的工作集。模块私有：只有Chassis_Odom_Update()一个入口，且由单个任务调用
{
    float w_est_by_imu;                    // imu估计的底盘自转速度(rad/s)
    float w_est_by_wheel;                  // 轮速解算的底盘自转角速度 (rad/s)
    float w_est_mix;                       // 融合后的底盘自转角速度
	odom_wheel_t wheel[4];
	uint8_t toe_mask;		// 离线作废的轮
	uint8_t outlier_mask;	// 被野值剔除的轮
	uint8_t valid_wheels;	// 有效驱动单元数
	uint8_t hold;			// 本周期是否冻结输出

	float weight_sum;	// 权重和
	float chassis_v_x_estimate;		// 加权平均后的x向估计
	float chassis_v_y_estimate;		// 加权平均后的y向估计
} odom_ctx_t;
typedef struct
{
    float innovation[3];            // 新息：[0]/[1] 为 xy，[2] 为 ω 通道
    float nis[3];                   // [0]/[1] 为 xy 联合 NIS（2 自由度），[2] 为 ω 通道
    float P[4][4];                  // 状态 [vx, vy, bias_x, bias_y] 的协方差
    float w_p;                      // 角速度通道方差 (rad/s)^2
    float v_out[2];                 // 状态 vx, vy (m/s)
    float bias[2];                  // 加速度计零偏估计 (m/s^2)
    float s[2][2];                  // xy 新息协方差 S = H*P*H' + R，含交叉项
    float kalman_gain[4][2];        //卡尔曼增益
    float hp[2][4];
}odom_KF_est_t;
typedef struct
{
    bool imu_valid;
    uint16_t imu_align_cnt;
    float acc_lpf_in_big_yaw_sys[2];               // LPF of the IMU acceleration, big yaw frame (m/s^2)
    float imu_acc_chassis[2];           // same acceleration rotated into the chassis frame (m/s^2)
    //imu估计速度
    float v_imu[2];                 // IMU dead-reckoned velocity in the big yaw frame (m/s)};
}imu_est_t;
typedef struct
{

    //
    float residual[4];              // 单轮残差 (m/s)
    float slip_ratio;               // 0~1 打滑程度（调试用）
    float slip_res;                 // |v_wheel - v_imu| residual, for debug (m/s)
    bool  slip;                     // 整车打滑：轮速不可信
    bool  wheel_slip[4];            // 单轮打滑};
    uint16_t slip_cnt;
    uint16_t recover_cnt;
    uint16_t slip_time_cnt;
    uint16_t wheel_slip_cnt[4];
}chassis_slip_judje_t;
typedef struct
{
    odom_ctx_t ctx;                 // 轮速工作集（模块内部）
    odom_KF_est_t kf;               // 四状态耦合速度卡尔曼滤波
    chassis_slip_judje_t   slip_judge;
    imu_est_t imu_est;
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
 * @param  gyro_z_imu   大yaw陀螺仪
 * @param  gimbal_angle_diff  大yaw差角
 * @param  dt          周期 (s)
 */
void Chassis_Odom_Update(chassis_odom_t *odom,
                         const float wheel_speed[4],
                         const float wheel_angle[4],
                         float acc_x,
                         float acc_y,
                         float gyro_z,
                         float gyro_z_imu,
                         float gimbal_angle_diff,
                         float dt);

#endif
