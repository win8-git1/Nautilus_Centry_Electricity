#include "DM_IMU_driver.h"
#include <string.h>
#include "CRC8_CRC16.h"
#include "FreeRTOS.h"
#define DATA_FILED_LENTH 16
DM_Imu_Task_Detect_t  DM_IMU_Task_Handle;    
IMU_frame_t IMU_rx_frame;
QueueHandle_t accel_queen;
QueueHandle_t gyro_queen;
QueueHandle_t angle_queen;
QueueHandle_t quaternion_queen;
__attribute__((section(".RAM_D1"), aligned(32))) static uint8_t DM_IMU_rx_buf[DM_IMU_RX_BUF_LEN];
__attribute__((section(".RAM_D1"), aligned(32))) static uint8_t DM_IMU_tx_buf[DM_IMU_FRAME_LEN];

HAL_StatusTypeDef dm_imu_transmit_ONE_Frame(const uint8_t *seg_buf)
{
    return HAL_UART_Transmit_DMA(&DM_UART, seg_buf, DM_IMU_FRAME_LEN);
}

//发送单帧结构体填充数据
void dm_imu_build_frame(IMU_frame_t *tx_frame, uint8_t type, uint8_t rid,uint8_t operation, const uint8_t *data)
{
    tx_frame->frame_head = DM_IMU_FRAME_HEAD;
    tx_frame->data_type=type;
    tx_frame->slave_id=(uint8_t)DM_IMU_SLAVE_ID;
    tx_frame->rid=rid;
    tx_frame->operation=operation;
    if (data != NULL)
    {
        memcpy(tx_frame->data_buf, data, 16);
    } 
    else
    {
        memset(tx_frame->data_buf, 0, 16);
    }
    //
    tx_frame->ack= 0U;
    //发送数据crc校验
    tx_frame->crc= dmimu_crc8_j1850(&tx_frame->data_type, DM_IMU_CRC_SPAN);
    //
    
    tx_frame->frame_tail= DM_IMU_FRAME_TAIL;
}
HAL_StatusTypeDef Dm_Send_Cmd(uint8_t type, uint8_t rid, uint8_t op, const uint8_t *data)
{
    IMU_frame_t tx_frame;
    dm_imu_build_frame(&tx_frame, type, rid, op, data);
    memcpy(DM_IMU_tx_buf,&tx_frame,sizeof(IMU_frame_t));
    SCB_CleanDCache_by_Addr((uint8_t *)DM_IMU_tx_buf,sizeof(DM_IMU_tx_buf));
    return dm_imu_transmit_ONE_Frame(DM_IMU_tx_buf);
}

HAL_StatusTypeDef dm_imu_send_frame(DM_Imu_Task_Detect_t *dev, uint8_t type, uint8_t rid,uint8_t op, const uint8_t *data)
{
    HAL_StatusTypeDef tx_status;
    if (dev == NULL)
    {
        return HAL_ERROR;
    }
    dev->imu_flag_handle_typedef.if_ack_updata = false;
    tx_status =Dm_Send_Cmd(type, rid, op, data);
    if (tx_status == HAL_OK)
    {
        dev->imu_flag_handle_typedef.if_waiting_ack = true;
        dev->imu_time_handle_typedef.tx_time = HAL_GetTick();
    }
    else
    {
        //发送失败清除标志位
        dev->imu_flag_handle_typedef.if_waiting_ack = false;         
    }
    return tx_status;
}
CRC_STATE Rx_CRC_Check(const uint8_t *f)
{
    if (f[22] == dmimu_crc8_j1850(&f[1], DM_IMU_CRC_SPAN))
    {
        return CRC_NORMAL;
    }
    return CRC_ERROR;
}
void DM_Imu_Quenue_Create(void)
{
    taskENTER_CRITICAL(); // 进入临界区
    accel_queen      = xQueueCreate(ACCEL_QUENUE_LENTH,  DATA_FILED_LENTH);
    gyro_queen       = xQueueCreate(GYRO_QUENUE_LENTH,   DATA_FILED_LENTH);
    angle_queen      = xQueueCreate(ANGLE_QUENUE_LENTH,  DATA_FILED_LENTH);
    quaternion_queen = xQueueCreate(QUATER_QUENUE_LENTH, DATA_FILED_LENTH);
    taskEXIT_CRITICAL(); //退出临界区
    if ((accel_queen != NULL) && (gyro_queen != NULL) &&
        (angle_queen != NULL) && (quaternion_queen != NULL))
    {
        DM_IMU_Task_Handle.imu_flag_handle_typedef.if_quene_created = true;
        xEventGroupSetBits(system_event, IMU_QUEUE_IF_CREATED);
    }
    else
    {
        Error_Handler();
    }
}
//推入队列
HAL_StatusTypeDef dm_imu_push_frame(uint8_t rid, const uint8_t *data)
{
    BaseType_t woken = pdFALSE;
    BaseType_t sent  = pdFALSE;
    if (( DM_IMU_Task_Handle.imu_flag_handle_typedef.if_quene_created==false) || (data == NULL))
    {
        return HAL_ERROR;
    }
    switch (rid)
    {
        case DM_IMU_RID_ACCEL:
            sent = xQueueSendFromISR(accel_queen, data, &woken);
            break;
        case DM_IMU_RID_GYRO:
            sent = xQueueSendFromISR(gyro_queen, data, &woken);
            break;
        case DM_IMU_RID_EULER:
            sent = xQueueSendFromISR(angle_queen, data, &woken);
            break;
        case DM_IMU_RID_QUAT:
            sent = xQueueSendFromISR(quaternion_queen, data, &woken);
            break;
        default:
            return HAL_ERROR;
    }
    portYIELD_FROM_ISR(woken);
    return (sent == pdTRUE) ? HAL_OK : HAL_ERROR;
}
void dm_imu_rx_start(DM_Imu_Task_Detect_t *dev)
{
    if (dev == NULL)
        return;

    dev->circle_fifo.buffer_lenth  = 0U;
    dev->circle_fifo.last_time_addr = 0U;
    dev->circle_fifo.now_time_addr  = 0U;
    dev->circle_fifo.this_time_frame_len = 0U;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&DM_UART,DM_IMU_rx_buf,DM_IMU_RX_BUF_LEN) != HAL_OK)
    {
        HAL_UART_AbortReceive(&DM_UART);
        HAL_UARTEx_ReceiveToIdle_DMA(&DM_UART,DM_IMU_rx_buf,DM_IMU_RX_BUF_LEN);
    }

}

RX_ERROR_CODE dm_imu_frame_handle(DM_Imu_Task_Detect_t *dev, const uint8_t *rx_frame_buf)
{
    // 整帧赋值 
    memcpy(&IMU_rx_frame, rx_frame_buf, sizeof(IMU_frame_t));
    //检查帧头帧尾
    if ((IMU_rx_frame.frame_head!= DM_IMU_FRAME_HEAD) || (IMU_rx_frame.frame_tail != DM_IMU_FRAME_TAIL))
        return FRAME_TAIL_HEAD_ERR;
    //从机ID
    if (IMU_rx_frame.slave_id != (uint8_t)DM_IMU_SLAVE_ID)
        return FRAME_ID_ERR;                      
    //   CRC校验
    if (Rx_CRC_Check(rx_frame_buf) != CRC_NORMAL)
        return FRAME_CRC_CHECK_ERR;
    //主动上报模式数据帧
    if ((IMU_rx_frame.data_type == DM_IMU_FRAME_TYPE_DATA) &&
        ((IMU_rx_frame.ack == DM_IMU_FLAG_GROUP_MID) || (IMU_rx_frame.ack== DM_IMU_FLAG_GROUP_END)))
    {
        dev->imu_time_handle_typedef.last_activate_info_rx_ms = HAL_GetTick();
        dm_imu_push_frame(IMU_rx_frame.rid,IMU_rx_frame.data_buf);
        if (IMU_rx_frame.ack==DM_IMU_FLAG_GROUP_END)
        {
            dev->imu_time_handle_typedef.last_group_ms = HAL_GetTick();
            dev->imu_flag_handle_typedef.if_one_group_receive_over=true;
        }
        else
        {
            dev->imu_flag_handle_typedef.if_one_group_receive_over=false;
        }
    }
    else if ((IMU_rx_frame.data_type == DM_IMU_FRAME_TYPE_CMD) && (dev->imu_flag_handle_typedef.if_waiting_ack ==true) &&
             (IMU_rx_frame.rid ==DM_IMU_tx_buf[RID_POS]) &&
             (IMU_rx_frame.operation ==DM_IMU_tx_buf[OPER_POS]))
    {
        dev->imu_flag_handle_typedef.if_ack_updata = true;
        dev->imu_flag_handle_typedef.if_waiting_ack= false;
        dev->imu_flag_handle_typedef.last_ack=IMU_rx_frame.ack;
    }
    else
    {
        return FRAME_DATA_UNMATCH;
    }
    return FRAME_NORMAL;
}

void dm_imu_feed(DM_Imu_Task_Detect_t *dev, const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++)
    {
        //单帧数据为空时找帧头
        if (dev->circle_fifo.this_time_frame_len == 0U)
        {
            if (data[i] == DM_IMU_FRAME_HEAD)
            {
                dev->circle_fifo.rx_one_frame[0] = data[i];
                dev->circle_fifo.this_time_frame_len = 1U;
            }
        }
        else
        {
            //入队
            dev->circle_fifo.rx_one_frame[dev->circle_fifo.this_time_frame_len] = data[i];
            dev->circle_fifo.this_time_frame_len++;
            //判断一帧数据是否收完
            if (dev->circle_fifo.this_time_frame_len == DM_IMU_FRAME_LEN)
            {
                dev->frame_handle_result = dm_imu_frame_handle(dev, dev->circle_fifo.rx_one_frame);
                if (dev->frame_handle_result == FRAME_NORMAL)
                {
                    //数据正常，单帧数据清零
                    dev->circle_fifo.this_time_frame_len = 0U;      
                }
                else
                {
                    //数据不对，左移一个字节为下一个字节数据腾位置，
                    memmove(&dev->circle_fifo.rx_one_frame[0], &dev->circle_fifo.rx_one_frame[1],
                            DM_IMU_FRAME_LEN - 1U);
                    dev->circle_fifo.this_time_frame_len = DM_IMU_FRAME_LEN - 1U;
                }
            }
        }
    }
}
//环形缓冲区赋值
void dm_imu_rx_event(uart_circle_buffer_t *circle_fifo, uint16_t Size)
{
    circle_fifo->now_time_addr = (uint16_t)(Size % DM_IMU_RX_BUF_LEN);
    //目前认为当次接收数据和上次接收数据的地址间隔超过缓冲区程度的部分直接丢弃，暂未想出什么好办法去处理这种情况
    if (circle_fifo->now_time_addr == circle_fifo->last_time_addr)
    {
        return;
    }   
    SCB_InvalidateDCache_by_Addr((uint32_t *)DM_IMU_rx_buf, (int32_t)DM_IMU_RX_BUF_LEN);
    if (circle_fifo->now_time_addr > circle_fifo->last_time_addr)
    {
        //缓冲区大小
        circle_fifo->buffer_lenth = (uint16_t)(circle_fifo->now_time_addr - circle_fifo->last_time_addr);
        memcpy(circle_fifo->rx_buffer,&DM_IMU_rx_buf[circle_fifo->last_time_addr], circle_fifo->buffer_lenth);
    }
    else
    {
        circle_fifo->buffer_lenth=circle_fifo->now_time_addr+(DM_IMU_RX_BUF_LEN-circle_fifo->last_time_addr);
        // 跨过缓冲区末尾：先喂尾部，再喂开头
        memcpy(circle_fifo->rx_buffer, &DM_IMU_rx_buf[circle_fifo->last_time_addr], (uint16_t)(DM_IMU_RX_BUF_LEN-circle_fifo->last_time_addr));
        memcpy(circle_fifo->rx_buffer+(DM_IMU_RX_BUF_LEN-circle_fifo->last_time_addr), &DM_IMU_rx_buf[0],  circle_fifo->now_time_addr);
    }
    //由rx_buffer喂数据给帧组装窗口
    dm_imu_feed(&DM_IMU_Task_Handle,circle_fifo->rx_buffer,circle_fifo->buffer_lenth );
    circle_fifo->last_time_addr = circle_fifo->now_time_addr;
}

void dm_imu_rx_error(UART_HandleTypeDef *huart)
{
    if ((huart == NULL) || (huart->Instance != DM_UART.Instance))
        return;
    HAL_UART_AbortReceive(huart);
    dm_imu_rx_start(&DM_IMU_Task_Handle);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == DM_UART.Instance)    
    {
        dm_imu_rx_event(&DM_IMU_Task_Handle.circle_fifo, Size);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == DM_UART.Instance)
    {
        dm_imu_rx_error(huart);
    }
}
