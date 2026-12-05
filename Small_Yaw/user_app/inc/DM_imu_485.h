

#ifndef DM_IMU_485_H
#define DM_IMU_485_H

#include "main.h"
#include "DM_IMU_driver.h"
#define USE_DM_IMU 0
typedef struct
{
    float q[4];                       /* w, x, y, z */
    float Yaw;                        /* 度 */
    float Pitch;                      /* 度 */
    float Roll;                       /* 度 */
    float accel[3];                   /* m/s^2 */
    float gyro[3];                    /* rad/s */

    float MotionAccel_b[3];           /* 机体坐标加速度 */
    float MotionAccel_b_prefilter[3]; /* 机体坐标加速度_滤波前 */
    float MotionAccel_n[3];           /* 导航坐标系下加速度 */

    float AccelLPF;                   /* 加速度低通滤波系数 */
    float task_period;
    uint32_t last_time_tample;
    float xn[3];
    float yn[3];
    float zn[3];
    float gravite_in_gimbal_sys[3];
    float atanxz;
    float atanyz;
    uint32_t ins_if_enable;
    float YawTotalAngle;
    int32_t ins_yaw_round_cnt;
    float last_time_ins_yaw;
}DM_IMU_Data_t;
extern DM_IMU_Data_t INS_DM;
HAL_StatusTypeDef dm_imu_cmd(uint8_t rid, uint8_t op, const uint8_t *data, uint8_t *ack);
#define IMU_WAIT_ACK_TIMEOUT_MS   1000U
#define DM_IMU_FRAME_TYPE(f)     ((f)[1])
#define DM_IMU_FRAME_ADDR(f)     ((f)[2])
#define DM_IMU_FRAME_RID(f)      ((f)[3])
#define DM_IMU_FRAME_OP(f)       ((f)[4])
#define DM_IMU_FRAME_ACK(f)      ((f)[21])
bool DM_Decice_Detect(DM_Imu_Task_Detect_t *Detect_handle);
void Get_INS_Date();
void DM_imu_Init(void);
#endif
