/**
 ******************************************************************************
 * @file    ins_task.h
 * @author  Wang Hongxi
 * @version V2.0.0
 * @date    2022/2/23
 * @brief
 ******************************************************************************
 * @attention
 *
 ******************************************************************************
 */
#ifndef __INS_TASK_H
#define __INS_TASK_H

#include "stdint.h"
#include "BMI088driver.h"
#include "QuaternionEKF.h"
#include "ins_task.h"

#define X 0
#define Y 1
#define Z 2

#define INS_TASK_PERIOD 1
#define USE_DMA_READ 0

//重力加速度
//济南
#define GRAVITE_VAL_IN_JINAN 9.7988f
//武汉
#define GRAVITE_VAL_IN_WUHAN 9.79361f
//长沙
#define GRAVITE_VAL_IN_CHANGSHA 9.7915f
//深圳
#define GRAVITE_VAL_IN_SHENZRN 9.7875f
typedef struct
{
    float q[4]; // 四元数估计??

    float Gyro[3];  // 角速度
    float Accel[3]; // 加速度
    float MotionAccel_b[3]; // 机体坐标加速度
    float MotionAccel_b_prefilter[3]; // 机体坐标加速度_滤波前

    float MotionAccel_n[3]; // 导航坐标系下加速度

    float AccelLPF; // 加速度低通滤波系??

    // 加速度在绝对系的向量表
    float xn[3];
    float yn[3];
    float zn[3];
    float gravite_in_gimbal_sys[3];
    float atanxz;
    float atanyz;
    uint32_t ins_if_enable;
    // 位姿
    float Roll;
    float Pitch;
    float Yaw;
    float YawTotalAngle;

} INS_t;


/**
 * @brief 用于???安??????的参??,demo????无??
 *
 */
typedef struct
{
    uint8_t flag;

    float scale[3];

    float Yaw;
    float Pitch;
    float Roll;
} IMU_Param_t;

extern INS_t INS;

void INS_Init(void);
void INS_Task(void);
void IMU_Temperature_Ctrl(void);

void QuaternionUpdate(float *q, float gx, float gy, float gz, float dt);
void QuaternionToEularAngle(float *q, float *Yaw, float *Pitch, float *Roll);
void EularAngleToQuaternion(float Yaw, float Pitch, float Roll, float *q);
void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q);
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q);

#endif
