#include "ins_task.h"
#include "DM_imu_485.h"
#include "usart.h"
#include "cmsis_os2.h"
#include "string.h"
#include "CRC8_CRC16.h"
DM_IMU_Data_t INS_DM;
const float DM_xb[3] = {1, 0, 0};
const float DM_yb[3] = {0, 1, 0};
const float DM_zb[3] = {0, 0, 1};
const float DM_gravity_abs_sys[3] = {0, 0,GRAVITE_VAL_IN_WUHAN};
//取数据
void dm_imu_copy_data(void)
{
    float temp_accel_data[4];
    float temp_gyro_data[4];
    float temp_angle_data[4];
    float temp_quat_data[4];
    INS_DM.task_period=DWT_GetDeltaT(&INS_DM.last_time_tample);
    if(  INS_DM.task_period>0.05 || INS_DM.task_period<0.00001)
    {
        INS_DM.last_time_tample=DWT->CYCCNT;
        INS_DM.task_period=0.001;
    }
    if (xQueueReceive(accel_queen, temp_accel_data, 0) == pdTRUE)
    {
       INS_DM.accel[0]=temp_accel_data[0];
       INS_DM.accel[1]=temp_accel_data[1];
       INS_DM.accel[2]=temp_accel_data[2];
    }
    if (xQueueReceive(gyro_queen, temp_gyro_data, 0) == pdTRUE)
    {
       INS_DM.gyro[0]=temp_gyro_data[0];
       INS_DM.gyro[1]=temp_gyro_data[1];
       INS_DM.gyro[2]=temp_gyro_data[2];
    }
    if (xQueueReceive(angle_queen, temp_angle_data, 0) == pdTRUE)
    {
       INS_DM.Roll=temp_angle_data[0];
       INS_DM.Pitch=temp_angle_data[1];
       INS_DM.Yaw=temp_angle_data[2];
    }
    if (xQueueReceive(quaternion_queen, temp_quat_data, 0) == pdTRUE)
    {
       INS_DM.q[0]=temp_quat_data[0];
       INS_DM.q[1]=temp_quat_data[1];
       INS_DM.q[2]=temp_quat_data[2];
       INS_DM.q[3]=temp_quat_data[3];
    }
    INS_DM.atanxz = -atan2f(INS_DM.accel[X], INS_DM.accel[Z]) * 180 / PI;
    INS_DM.atanyz = atan2f(INS_DM.accel[Y], INS_DM.accel[Z]) * 180 / PI;
    // 机体系基向量转换到导航坐标系，本例选取惯性系为导航系
    //车体坐标系在地球坐标系下的朝向
    BodyFrameToEarthFrame(DM_xb, INS_DM.xn, INS_DM.q);
    BodyFrameToEarthFrame(DM_yb, INS_DM.yn, INS_DM.q);
    BodyFrameToEarthFrame(DM_zb, INS_DM.zn, INS_DM.q);
    // 将重力从导航坐标系n转换到机体系b,随后根据加速度计数据计算运动加速度
    EarthFrameToBodyFrame(DM_gravity_abs_sys, INS_DM.gravite_in_gimbal_sys, INS_DM.q);
    for (uint8_t i = 0; i < 3; i++) // 同样过一个低通滤波
    {
        INS_DM.MotionAccel_b_prefilter[i]=INS_DM.accel[i]-INS_DM.gravite_in_gimbal_sys[i];
        INS_DM.MotionAccel_b[i] = (INS_DM.MotionAccel_b_prefilter[i]) * INS_DM.task_period / (INS_DM.AccelLPF + INS_DM.task_period) + INS_DM.MotionAccel_b[i] * INS_DM.AccelLPF / (INS_DM.AccelLPF + INS_DM.task_period);
    }
    BodyFrameToEarthFrame(INS_DM.MotionAccel_b, INS_DM.MotionAccel_n, INS_DM.q); // 转换回导航系n
    if (INS_DM.Yaw - INS_DM.last_time_ins_yaw > 180.0f)
    {
        INS_DM.ins_yaw_round_cnt--;
    }
    else if (INS_DM.Yaw - INS_DM.last_time_ins_yaw < -180.0f)
    {
        INS_DM.ins_yaw_round_cnt++;
    }
    INS_DM.YawTotalAngle = 360.0f * INS_DM.ins_yaw_round_cnt + INS_DM.Yaw;
    INS_DM.last_time_ins_yaw=INS_DM.Yaw;
}
//主动上报模式数据离线判断
bool DM_IMU_DATA_If_Offline(uint32_t now)
{
    return ((DM_IMU_Task_Handle.imu_time_handle_typedef.last_activate_info_rx_ms == 0U) ||
            ((uint32_t)(now - DM_IMU_Task_Handle.imu_time_handle_typedef.last_activate_info_rx_ms) > DM_IMU_STALE_MS)) ? true : false;
}
//读取数据异常判断
bool dm_imu_data_if_abnormal(void)
{
    uint8_t i;
    for (i = 0U; i < 3U; i++)
    {
        if ((INS_DM.accel[i] != INS_DM.accel[i]) || (INS_DM.gyro[i] != INS_DM.gyro[i]))
            return true;
    }
    if ((INS_DM.Yaw != INS_DM.Yaw) || (INS_DM.Pitch != INS_DM.Pitch) || (INS_DM.Roll != INS_DM.Roll))
        return true;
    return false;
}
//判断是否执行主动上报模式配置
bool DM_Decice_Detect(DM_Imu_Task_Detect_t *Detect_handle)
{
    Detect_handle->imu_time_handle_typedef.task_run_stample = HAL_GetTick();
    //判断是否初始化成功
    if (Detect_handle->imu_flag_handle_typedef.if_init_ok==false)
    {
        //判断是否停止主动上报
        Detect_handle->imu_flag_handle_typedef.if_stop_activate_info      = true;
        //判断是否正在接收主动上报数据
        Detect_handle->imu_flag_handle_typedef.if_activate_info_receiving = false;
        //判断当前组数据是否接收完成
        Detect_handle->imu_flag_handle_typedef.if_one_group_receive_over=true;
        return true;
    }
    if( Detect_handle->imu_time_handle_typedef.task_run_stample-Detect_handle->imu_time_handle_typedef.activate_run_time<DM_IMU_PRE_STOP_MS)
    {
        Detect_handle->imu_flag_handle_typedef.if_stop_activate_info      = true;
        Detect_handle->imu_flag_handle_typedef.if_activate_info_receiving = false;
        return false;
    }
    //离线和异常判断
    if ((DM_IMU_DATA_If_Offline(Detect_handle->imu_time_handle_typedef.task_run_stample) == true) ||
        (dm_imu_data_if_abnormal() == true))
    {
        Detect_handle->imu_flag_handle_typedef.if_stop_activate_info      = true;
        Detect_handle->imu_flag_handle_typedef.if_activate_info_receiving = false;
        Detect_handle->imu_flag_handle_typedef.if_one_group_receive_over=true;
        return true;
    }
    Detect_handle->imu_flag_handle_typedef.if_stop_activate_info      = false;
    Detect_handle->imu_flag_handle_typedef.if_activate_info_receiving = true;
    return false;
}

HAL_StatusTypeDef dm_imu_cmd(uint8_t rid, uint8_t op, const uint8_t *data, uint8_t *ack)
{
    uint32_t t0;
    for (uint8_t i = 0U; i < DM_IMU_CMD_TRIES; i++)
    {
        if (dm_imu_send_frame(&DM_IMU_Task_Handle, DM_IMU_FRAME_TYPE_CMD, rid, op, data) != HAL_OK)
        {
            osDelay(1);
            continue;
        }
        t0 = HAL_GetTick();
        while (DM_IMU_Task_Handle.imu_flag_handle_typedef.if_ack_updata == false)
        {
            if ((uint32_t)(HAL_GetTick() - t0) > IMU_WAIT_ACK_TIMEOUT_MS)
                break;
            osDelay(1);
        }
        if (DM_IMU_Task_Handle.imu_flag_handle_typedef.if_ack_updata ==true)
        {
            DM_IMU_Task_Handle.imu_flag_handle_typedef.if_ack_updata = false;
            *ack = DM_IMU_Task_Handle.imu_flag_handle_typedef.last_ack;
            return HAL_OK;
        }
    }
    return HAL_TIMEOUT;
}
bool if_stop_activate_info = false;
uint8_t ack=1;
 IMU_CFG_STATE_T dm_imu_config_once(DM_Imu_Task_Detect_t * DM_IMU_cfg)
{
    uint8_t d[16] = {0};
    if(DM_IMU_cfg->imu_flag_handle_typedef.if_one_group_receive_over==true)
    {
        if((dm_imu_cmd(DM_IMU_RID_ACTIVE, DM_IMU_OP_WRITE,NULL,&ack)!=HAL_OK) ||(ack!=DM_IMU_ACK_SUCCESS))
        {
            return CGF_FAIL;
        }
        if_stop_activate_info = true;
    }
    if( if_stop_activate_info ==true)
    {
        if ((dm_imu_cmd(DM_IMU_RID_BAUD,DM_IMU_OP_READ,NULL,&ack)!=HAL_OK)||(ack!=DM_IMU_ACK_SUCCESS))
        {
            return CGF_FAIL;
        }
        if ((dm_imu_cmd(DM_IMU_RID_INTERVAL,DM_IMU_OP_READ,NULL,&ack)!=HAL_OK)||(ack!=DM_IMU_ACK_SUCCESS))
        {
            return CGF_FAIL;
        }
        d[0] = 1U;
        if ((dm_imu_cmd(DM_IMU_RID_ACTIVE,DM_IMU_OP_WRITE,d,&ack)!=HAL_OK)||(ack!=DM_IMU_ACK_SUCCESS))
        {
            return CGF_FAIL;
        }
        DM_IMU_Task_Handle.imu_time_handle_typedef.activate_run_time=HAL_GetTick();
        DM_IMU_Task_Handle.imu_flag_handle_typedef.if_init_ok = true;
        return CGF_SUCCESS;
    }
    else
    {
        return CGF_SUCCESS;
    }
}
void DM_imu_Init(void)
{
    memset(&INS_DM, 0, sizeof(INS_DM));
    INS_DM.last_time_tample=DWT->CYCCNT;
    INS_DM.AccelLPF=0.0085;
    DM_IMU_Task_Handle.imu_time_handle_typedef.activate_run_time= HAL_GetTick();
    DM_IMU_Task_Handle.imu_flag_handle_typedef.if_activate_info_receiving = false;
    DM_IMU_Task_Handle.imu_flag_handle_typedef.if_stop_activate_info = true;
    DM_IMU_Task_Handle.imu_flag_handle_typedef.if_one_group_receive_over=true;
    DM_IMU_Task_Handle.imu_flag_handle_typedef.if_init_ok = false;
    DM_IMU_Task_Handle.imu_flag_handle_typedef.if_reset_cfg=true;
    dm_imu_rx_start(&DM_IMU_Task_Handle);
}



void Start_Imu_Task(void *argument)
{
    DM_Imu_Quenue_Create();
    #if USE_DM_IMU
    #else
    vTaskDelete(NULL);
    #endif
    while (dm_imu_config_once(&DM_IMU_Task_Handle) != CGF_SUCCESS)
    {
        osDelay(DM_IMU_RESTART_MS);
    }
    for (;;)
    {
        DM_IMU_Task_Handle.imu_flag_handle_typedef.if_reset_cfg=DM_Decice_Detect(&DM_IMU_Task_Handle);
        if ( DM_IMU_Task_Handle.imu_flag_handle_typedef.if_reset_cfg==true)
        {
            while (dm_imu_config_once(&DM_IMU_Task_Handle) != CGF_SUCCESS)
            {
                osDelay(DM_IMU_RESTART_MS);
            }
        }
        //从队列里取接收到的数据
        dm_imu_copy_data();
        #if USE_DM_IMU
        Get_INS_Date();
        #endif
        osDelay(1);
    }
}
void Get_INS_Date()
{
    for(uint8_t i=0;i<3;i++)
    {
        INS.Accel[i]=INS_DM.accel[i];
        INS.Gyro[i]=INS_DM.gyro[i];
        INS.MotionAccel_b[i]=INS_DM.MotionAccel_b[i];
        INS.MotionAccel_n[i]=INS_DM.MotionAccel_n[i];
        INS.gravite_in_gimbal_sys[i]=INS_DM.gravite_in_gimbal_sys[i];
        INS.xn[i]=INS_DM.xn[i];
        INS.yn[i]=INS_DM.yn[i];
        INS.zn[i]=INS_DM.zn[i];
    }
    for(uint8_t i=0;i<3;i++)
    {
        INS.q[i]=INS_DM.q[i];
    }
    INS.Yaw=INS_DM.Yaw;
    INS.Pitch=INS_DM.Pitch;
    INS.Roll=INS_DM.Roll;
    INS.YawTotalAngle=INS_DM.YawTotalAngle;
    INS.atanxz=INS_DM.atanxz;
    INS.atanyz=INS_DM.atanyz;
    if(INS.ins_if_enable==0)
    {
        INS.ins_if_enable=1;
        xEventGroupSetBits(system_event,IMU_TASK_READY);
    }
}
