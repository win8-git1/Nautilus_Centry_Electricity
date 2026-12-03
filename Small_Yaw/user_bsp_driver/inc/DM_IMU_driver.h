#ifndef DM_IMU_DRIVER_H
#define DM_IMU_DRIVER_H
#include "main.h"
#include "usart.h"
#include "bsp_dwt.h"
#include "stdbool.h"
#define DM_UART                 huart2
#define DM_IMU_SLAVE_ID         0x05U          /* 与模块"从机 ID"一致 */
#define DM_IMU_BAUD             4000000U    /* 模块波特率索引应为 12（4 Mbps） */
#define DM_IMU_INTERVAL_MS      1U          /* 期望上报间隔 1 ms */
#define DM_IMU_OUTPUT_BITMAP    0x0FU       /* 加速度/角速度/欧拉角/四元数全开 */
/* 主动上报 1 ms 一组 4 帧 = 96 字节，即约 96 KB/s。
 * 环形 DMA 缓冲至少覆盖 2~3 组，否则中断被延迟 1 ms 以上就会覆盖未读数据 */
#define DM_IMU_RX_BUF_LEN       512U        /* 5 组有余量，且为 32 字节 cache 行整数倍 */
//
#define ACCEL_QUENUE_LENTH 10
#define GYRO_QUENUE_LENTH 10
#define ANGLE_QUENUE_LENTH 10
#define QUATER_QUENUE_LENTH 10
/* ---- 帧格式（24 字节定长） ---- */
#define DM_IMU_FRAME_LEN         24U    /* 整帧长度 */
#define DM_IMU_CRC_SPAN          21U    /* CRC 覆盖偏移 1..21 */
//
#define DM_IMU_FRAME_HEAD        0xA5U
#define DM_IMU_FRAME_TAIL        0x5AU
//
#define DM_IMU_FRAME_TYPE_CMD          0x0CU  /* 命令帧 */
#define DM_IMU_FRAME_TYPE_DATA         0x0DU  /* 数据帧 */

#define DM_IMU_OP_READ           0x00U
#define DM_IMU_OP_WRITE          0x01U
//
#define DM_IMU_RID_ACCEL         0x00U
#define DM_IMU_RID_GYRO          0x01U
#define DM_IMU_RID_EULER         0x02U
#define DM_IMU_RID_QUAT          0x03U
//
#define DM_IMU_RID_ACTIVE        0x06U  /* 主动上报开关 */
#define DM_IMU_RID_BAUD          0x07U  /* 波特率索引 */
#define DM_IMU_RID_INTERVAL      0x08U  /* 上报间隔 ms */
//
#define DM_IMU_ACK_SUCCESS       0x00U //
#define DM_IMU_FLAG_GROUP_MID    0x80U  /* 主动上报：组内帧 */
#define DM_IMU_FLAG_GROUP_END    0x81U  /* 主动上报：组末帧 */
//////////////////////
#define DM_IMU_CMD_TIMEOUT_MS    1000U   /* 单条命令等应答的时间 */
#define DM_IMU_CMD_TRIES         3U     /* 单步最多重试次数 */
#define DM_IMU_PRE_STOP_MS       1000U   /* 尝试停下"正在上报"的设备 */
#define DM_IMU_RESTART_MS        10U  /* 配置失败后重新来过的间隔 */
#define DM_IMU_TX_TIMEOUT_MS     5U     /* 24 字节约 60 us @4 Mbps */
#define DM_IMU_STALE_MS          1000U   /* 超过该时间没有新数据即判过期 */
#define DM_IMU_TX_SETTLE_MS      30U    /* 在途请求最长保留时间 */
#define DM_IMU_POLL_GAP_MS       2U     /* 轮询模式下相邻两条请求的间隔 */
#define DM_IMU_POLL_SETTLE_MS    5U     /* 轮询应答的等待上限 */
#define DM_IMU_PRE_STOP_QUIET_MS 5U     /* 无上报时的 PRE_STOP 快速放行时间 */
#define DM_IMU_STOP_CONFIRM_MS   5U     /* 关闭帧发出后，静默这么久即认为设备已停 */
typedef enum
{
    FRAME_TAIL_HEAD_ERR=0,
    FRAME_CRC_CHECK_ERR,
    FRAME_ID_ERR,
    FRAME_NORMAL,
    FRAME_DATA_UNMATCH,
}RX_ERROR_CODE;
typedef enum
{
    HEAD_POS=0,
    DATA_TYPE_POS,
    SLAVE_ADDR_POS,
    RID_POS,
    OPER_POS=4,
    ACK_POS=21,
    CRC8_POS=22,
    TAIL_POS=23,
    FRAM_LENTH
}FRAME_POSE_T;
typedef enum
{
    CRC_ERROR=0,
    CRC_NORMAL=1
}CRC_STATE;
typedef enum
{
    CGF_FAIL=1,
    CGF_SUCCESS=0
}IMU_CFG_STATE_T;
typedef struct
{
    uint32_t last_time_addr;
    uint32_t now_time_addr;
    uint32_t buffer_lenth;
    uint8_t rx_buffer[DM_IMU_RX_BUF_LEN]; //当次接收的缓冲区
    uint8_t rx_one_frame[DM_IMU_FRAME_LEN];       //在缓冲区中找到的一帧数据
    uint16_t this_time_frame_len; //本次接收的帧长度                     
}uart_circle_buffer_t;
typedef struct 
{
    bool if_one_group_receive_over;
    bool if_reset_cfg;                  
    bool if_activate_info_receiving;       
    bool if_stop_activate_info;   
    bool if_init_ok; //BMI088是否初始化成功
    bool if_quene_created; //四个队列是否创建成功
    bool if_waiting_ack;  // 等待应答标志
    bool if_ack_updata; // 判断是否有新的应答帧
    //
    volatile uint8_t last_ack; // 匹配到的应答码快照，避免任务读 IMU_rx_frame 时被下一帧覆盖
}imu_flag_handle_typedef_t;
typedef struct 
{
    uint32_t last_activate_info_rx_ms;           /* 最近一帧的时间，判掉线用 */
    uint32_t last_group_ms;        /* 最近一次组末的时间 */
    /* 1 = 组尾到达时补发关闭帧 */
    uint32_t activate_run_time;   //进入主动上报模式的时间戳
    uint32_t task_run_stample;   //任务运行时间戳
    volatile uint32_t tx_time;        /* 请求发出的时间戳，用于超时判断 */
}imu_time_handle_typedef_t;
typedef struct
{
    uart_circle_buffer_t circle_fifo;  
    imu_time_handle_typedef_t imu_time_handle_typedef;
    imu_flag_handle_typedef_t imu_flag_handle_typedef;
    RX_ERROR_CODE frame_handle_result; //单帧处理结果
} DM_Imu_Task_Detect_t;
typedef  struct __attribute__((packed))
{
    //帧头
    uint8_t frame_head;
    //
    uint8_t data_type;
    uint8_t slave_id;
    uint8_t rid;
    uint8_t operation;
    uint8_t data_buf[16];
    uint8_t ack;
    uint8_t crc;
    //帧尾
    uint8_t frame_tail;
}IMU_frame_t;

extern DM_Imu_Task_Detect_t  DM_IMU_Task_Handle;    
extern IMU_frame_t IMU_rx_frame;

extern QueueHandle_t accel_queen;
extern QueueHandle_t gyro_queen;
extern QueueHandle_t angle_queen;
extern QueueHandle_t quaternion_queen;

void dm_imu_build_frame(IMU_frame_t *tx_frame, uint8_t type, uint8_t rid,uint8_t operation, const uint8_t *data);
HAL_StatusTypeDef dm_imu_transmit_ONE_Frame(const uint8_t *seg_buf);
HAL_StatusTypeDef Dm_Send_Cmd(uint8_t type, uint8_t rid, uint8_t op, const uint8_t *data);
HAL_StatusTypeDef dm_imu_send_frame(DM_Imu_Task_Detect_t *dev, uint8_t type, uint8_t rid,uint8_t op, const uint8_t *data);
    
CRC_STATE Rx_CRC_Check(const uint8_t *f);
void dm_imu_copy_data(void);
void DM_Imu_Quenue_Create(void);
HAL_StatusTypeDef dm_imu_push_frame(uint8_t rid, const uint8_t *data);
void dm_imu_rx_start(DM_Imu_Task_Detect_t *dev);
void dm_imu_rx_event(uart_circle_buffer_t *circle_fifo, uint16_t Size);
#endif