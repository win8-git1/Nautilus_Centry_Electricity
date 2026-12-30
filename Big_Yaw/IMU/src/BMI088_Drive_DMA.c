/*
 * @Author: 赵立祥
 * @Date: 2026-11-20 17:45:38
 * @LastEditors: Nautilus_zhaolixiang 1637938206@qq.com
 * @LastEditTime: 2026-12-20 00:52:28
 * @Telephone: 13356347292
 * @QQ: 1637938206
 * @Description: DMA读取BMI088数据，借鉴华东理工大学的哨兵C板开源
 */
#include  "BMI088_Drive_DMA.h"
#include  "BMI088Middleware.h"
#include  "BMI088reg.h"
#include  "cmsis_os2.h"
#include "string.h"
#include <math.h>
#include "detect.h"
volatile uint8_t gyro_update_flag = 0;
volatile uint8_t accel_update_flag = 0;
volatile uint8_t accel_temp_update_flag = 0;
volatile uint8_t imu_start_dma_flag = 0;

volatile uint8_t imu_read_flag = 0;
//内存分区，DTCM区DTCMdma无法搬运数据，这里分配到D1区，保证正常搬运
__attribute__ ((section(".RAM_D1"), aligned(32))) uint8_t gyro_dma_rx_buf[GYRO_BUF_LENTH];
__attribute__ ((section(".RAM_D1"), aligned(32))) uint8_t gyro_dma_tx_buf[GYRO_BUF_LENTH] = {BMI088_GYRO_X_L|READ_FLAG, Padding_Bit, Padding_Bit, Padding_Bit, Padding_Bit, Padding_Bit, Padding_Bit, Padding_Bit};

__attribute__ ((section(".RAM_D1"), aligned(32))) uint8_t accel_dma_rx_buf[ACCEL_BUF_LENTH];
__attribute__ ((section(".RAM_D1"), aligned(32))) uint8_t accel_dma_tx_buf[ACCEL_BUF_LENTH] = {BMI088_ACCEL_XOUT_L|READ_FLAG, Padding_Bit, Padding_Bit, Padding_Bit, Padding_Bit, Padding_Bit, Padding_Bit, Padding_Bit};

__attribute__ ((section(".RAM_D1"), aligned(32))) uint8_t accel_temp_dma_rx_buf[TEMPER_BUF_LENTH];
__attribute__ ((section(".RAM_D1"), aligned(32))) uint8_t accel_temp_dma_tx_buf[TEMPER_BUF_LENTH] = {BMI088_TEMP_M|READ_FLAG, Padding_Bit, Padding_Bit, Padding_Bit};
BMI088_Drive_DMA_t  BMI088_Raw_Data;
static TaskHandle_t INS_Task_local_handler;
void Bmi088_Gyro_Decode(BMI088_Drive_DMA_t * the_BMI088)
{
    if(gyro_dma_rx_buf[1]==BMI088_GYRO_CHIP_ID_VALUE)
    {
        static int16_t temp_message_x,temp_message_y,temp_message_z;
        /* 读 0x00 起 9 字节：rx[1]=CHIP_ID, rx[2]=0x01, rx[3..8]=X/Y/Z 高低字节 */
        temp_message_x=(int16_t)((gyro_dma_rx_buf[4]<<8)| gyro_dma_rx_buf[3]);
        temp_message_y=(int16_t)((gyro_dma_rx_buf[6]<<8)| gyro_dma_rx_buf[5]);
        temp_message_z=(int16_t)((gyro_dma_rx_buf[8]<<8)| gyro_dma_rx_buf[7]);
        the_BMI088->Gyro[Axis_X]=temp_message_x *BMI088_GYRO_SEN;
        the_BMI088->Gyro[Axis_Y]=temp_message_y *BMI088_GYRO_SEN;
        the_BMI088->Gyro[Axis_Z]=temp_message_z *BMI088_GYRO_SEN;
    }
}
void Bmi088_Accel_Decode(BMI088_Drive_DMA_t * the_BMI088)
{
    static int16_t temp_acc_x,temp_acc_y,temp_acc_z;
    /* 加速度计 SPI 多字节读带 1 个 dummy：rx[0]=地址回波, rx[1]=dummy, rx[2..7]=X/Y/Z */
    temp_acc_x=(int16_t)((accel_dma_rx_buf[3]<<8)| accel_dma_rx_buf[2]);
    temp_acc_y=(int16_t)((accel_dma_rx_buf[5]<<8)| accel_dma_rx_buf[4]);
    temp_acc_z=(int16_t)((accel_dma_rx_buf[7]<<8)| accel_dma_rx_buf[6]);
    the_BMI088->Accel[Axis_X]=temp_acc_x *BMI088_ACCEL_SEN;
    the_BMI088->Accel[Axis_Y]=temp_acc_y *BMI088_ACCEL_SEN;
    the_BMI088->Accel[Axis_Z]=temp_acc_z *BMI088_ACCEL_SEN;
}
void Bmi088_Temper_Decode(BMI088_Drive_DMA_t * the_BMI088)
{
    int16_t bmi088_raw_temp;
    /* 温度同样带 dummy：rx[0]=地址回波, rx[1]=dummy, rx[2]=TEMP_MSB, rx[3]=TEMP_LSB */
    bmi088_raw_temp = (int16_t)((accel_temp_dma_rx_buf[2] << 3) | (accel_temp_dma_rx_buf[3] >> 5));
    if (bmi088_raw_temp > 1023)
    {
        bmi088_raw_temp -= 2048;
    }
    the_BMI088->temper = bmi088_raw_temp * BMI088_TEMP_FACTOR + BMI088_TEMP_OFFSET;
}

void Bmi088_Data_Read(BMI088_Drive_DMA_t * the_BMI088)
{
     if (gyro_update_flag & (1 << IMU_UPDATE_SHFITS))
    {
        gyro_update_flag &= ~(1 <<  IMU_UPDATE_SHFITS);
        //不开DCACHE可忽略
        SCB_InvalidateDCache_by_Addr((uint8_t*)gyro_dma_rx_buf, SPI_DMA_GYRO_LENGHT);
        Bmi088_Gyro_Decode(the_BMI088);
    }

    if (accel_update_flag & (1 << IMU_UPDATE_SHFITS))
    {
        accel_update_flag &= ~(1 << IMU_UPDATE_SHFITS);
        SCB_InvalidateDCache_by_Addr((uint8_t*)accel_dma_rx_buf, SPI_DMA_ACCEL_LENGHT);
        Bmi088_Accel_Decode(the_BMI088);
    }

    if (accel_temp_update_flag & (1 << IMU_UPDATE_SHFITS))
    {
        accel_temp_update_flag &= ~(1 << IMU_UPDATE_SHFITS);
        SCB_InvalidateDCache_by_Addr((uint8_t*)accel_temp_dma_rx_buf, SPI_DMA_ACCEL_TEMP_LENGHT);
        Bmi088_Temper_Decode(the_BMI088);
    }
}
void  BMI088_Data_Up_Data (IMU_Data_t *bmi088)
{
    //读原始数据
    Bmi088_Data_Read(&BMI088_Raw_Data);
    //陀螺仪校准零漂
    if (caliOffset)
    {
        bmi088->Gyro[0] = BMI088_Raw_Data.Gyro[0] - bmi088->GyroOffset[0];
        bmi088->Gyro[1] = BMI088_Raw_Data.Gyro[1] - bmi088->GyroOffset[1];
        bmi088->Gyro[2] = BMI088_Raw_Data.Gyro[2] - bmi088->GyroOffset[2];
    }
    else
    {
        bmi088->Gyro[0] = BMI088_Raw_Data.Gyro[0];
        bmi088->Gyro[1] = BMI088_Raw_Data.Gyro[1];
        bmi088->Gyro[2] = BMI088_Raw_Data.Gyro[2];
    }
    bmi088->Accel[0]=BMI088_Raw_Data.Accel[0]*bmi088->AccelScale;;
    bmi088->Accel[1]=BMI088_Raw_Data.Accel[1]*bmi088->AccelScale;;
    bmi088->Accel[2]=BMI088_Raw_Data.Accel[2]*bmi088->AccelScale;;
    bmi088->Temperature=BMI088_Raw_Data.temper;
}
////
void IMU_Tx_Buf_Init()
{

}
void Bmi088_Css_Release(void)
{
    BMI088_ACCEL_NS_H();
    BMI088_GYRO_NS_H();
}

/**
 * @brief  静止检测 + 零偏慢速跟踪（ZUPT）
 *         三轴角速度很小且加速度模长接近 1g 时，认为板子静止，
 *         把当前原始读数向 GyroOffset 缓慢收敛，消除温漂/标定残差。
 */
void BMI088_Zero_Drift_Track(IMU_Data_t *bmi088)
{
    const float gx = BMI088_Raw_Data.Gyro[0];
    const float gy = BMI088_Raw_Data.Gyro[1];
    const float gz = BMI088_Raw_Data.Gyro[2];
    const float ax = BMI088_Raw_Data.Accel[0];
    const float ay = BMI088_Raw_Data.Accel[1];
    const float az = BMI088_Raw_Data.Accel[2];
    const float a_norm = sqrtf(ax * ax + ay * ay + az * az);

    /* 静止判据：三轴角速度 < 1.15 deg/s 且 加速度模长在 1g 附近 */
    if ((fabsf(gx) < 0.02f) && (fabsf(gy) < 0.02f) && (fabsf(gz) < 0.02f) &&
        (fabsf(a_norm - 9.80665f) < 0.5f))
    {
        /* 1 kHz 下时间常数约 5 s，足够慢，不会把真实慢速转动学成零偏 */
        const float k = 0.0002f;
        bmi088->GyroOffset[0] += k * (gx - bmi088->GyroOffset[0]);
        bmi088->GyroOffset[1] += k * (gy - bmi088->GyroOffset[1]);
        bmi088->GyroOffset[2] += k * (gz - bmi088->GyroOffset[2]);
    }
}
void Bmi088_Data_Init()
{
    const uint8_t acc_temp_tx_init[] = {BMI088_TEMP_M|READ_FLAG, Padding_Bit, Padding_Bit, Padding_Bit};
    const uint8_t acc_tx_init[]={BMI088_ACCEL_XOUT_L|READ_FLAG, Padding_Bit, Padding_Bit, Padding_Bit, Padding_Bit, Padding_Bit, Padding_Bit, Padding_Bit};

    const uint8_t gyro_tx_init[] = {BMI088_GYRO_CHIP_ID|READ_FLAG, Padding_Bit, Padding_Bit, Padding_Bit, Padding_Bit, Padding_Bit, Padding_Bit, Padding_Bit};

    memcpy(accel_temp_dma_tx_buf,acc_temp_tx_init,sizeof(acc_temp_tx_init));
    memcpy(accel_dma_tx_buf,acc_tx_init,sizeof(acc_tx_init));
    memcpy(gyro_dma_tx_buf,gyro_tx_init,sizeof(gyro_tx_init));
    INS_Task_local_handler = xTaskGetCurrentTaskHandle();
    Spi_Dma_Init(&hspi2,gyro_dma_tx_buf,gyro_dma_rx_buf,GYRO_BUF_LENTH);
    //初始化之后再开
    imu_start_dma_flag=1;
}
void Spi_Dma_Init(SPI_HandleTypeDef *what_spi,uint8_t  *tx_buf ,uint8_t *rx_buf,uint16_t lenth)
{
    /* 只做静态配置，不启动传输；每次传输由 SPI_DMA_enable() 完整启动 */
    SET_BIT(what_spi->Instance->CFG1,SPI_CFG1_TXDMAEN);
    SET_BIT(what_spi->Instance->CFG1,SPI_CFG1_RXDMAEN);
    do
    {
        __HAL_DMA_DISABLE(what_spi->hdmarx);
    }while(((DMA_Stream_TypeDef *)what_spi->hdmarx->Instance)->CR & DMA_SxCR_EN);
    do
    {
        __HAL_DMA_DISABLE(what_spi->hdmatx);
    }while(((DMA_Stream_TypeDef *)what_spi->hdmatx->Instance)->CR & DMA_SxCR_EN);

    ((DMA_Stream_TypeDef *)what_spi->hdmarx->Instance)->M0AR=(uint32_t) rx_buf;
    ((DMA_Stream_TypeDef *)what_spi->hdmarx->Instance)->PAR=(uint32_t)&what_spi->Instance->RXDR;
    ((DMA_Stream_TypeDef *)what_spi->hdmarx->Instance)->NDTR=lenth;
    //
    ((DMA_Stream_TypeDef *)what_spi->hdmatx->Instance)->M0AR=(uint32_t) tx_buf;
    ((DMA_Stream_TypeDef *)what_spi->hdmatx->Instance)->PAR=(uint32_t)&what_spi->Instance->TXDR;
    ((DMA_Stream_TypeDef *)what_spi->hdmatx->Instance)->NDTR=lenth;
    //对中断标志位清除寄存器进行操作，清除标志位
    __HAL_DMA_CLEAR_FLAG(what_spi->hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(what_spi->hdmarx));
    //DMA接收完成中断
    __HAL_DMA_ENABLE_IT(what_spi->hdmarx, DMA_IT_TC);
}
void SPI_DMA_enable(SPI_HandleTypeDef *what_spi,uint8_t *tx_buf, uint8_t *rx_buf, uint16_t ndtr)
{
    /* 交给 HAL 统一处理 TSIZE/CSTART/DMAEN、DMA 通道与 DMAMUX 配置 */
    what_spi->Lock = HAL_UNLOCKED;
    what_spi->State = HAL_SPI_STATE_READY;
    what_spi->ErrorCode = HAL_SPI_ERROR_NONE;
    HAL_SPI_TransmitReceive_DMA(what_spi, tx_buf, rx_buf, ndtr);
}

//全双工收发完成回调
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI2)
    {
        if (gyro_update_flag & (1 << IMU_SPI_SHFITS))
        {
            gyro_update_flag &= ~(1 << IMU_SPI_SHFITS);
            gyro_update_flag |= (1 << IMU_UPDATE_SHFITS);
            BMI088_GYRO_NS_H();
        }
        if (accel_update_flag & (1 << IMU_SPI_SHFITS))
        {
            accel_update_flag &= ~(1 << IMU_SPI_SHFITS);
            accel_update_flag |= (1 << IMU_UPDATE_SHFITS);
            BMI088_ACCEL_NS_H();
        }
        if (accel_temp_update_flag & (1 << IMU_SPI_SHFITS))
        {
            accel_temp_update_flag &= ~(1 << IMU_SPI_SHFITS);
            accel_temp_update_flag |= (1 << IMU_UPDATE_SHFITS);
            BMI088_ACCEL_NS_H();
        }
        imu_cmd_spi_dma(hspi);
        if(
            (gyro_update_flag & (1 << IMU_UPDATE_SHFITS))
            )
        {
            __HAL_GPIO_EXTI_GENERATE_SWIT(Awake_Task_Pin);
        }
    }
}
//  (accel_update_flag & (1 << IMU_UPDATE_SHFITS)) ||
//         (accel_temp_update_flag & (1 << IMU_UPDATE_SHFITS)
//外部中断回调
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	switch(GPIO_Pin )
	{
	    //按键
		case KEY_Pin :
		{
		//	User_Key_Call_Bcak();
			break;
	    }
		case INT1_ACCEL_Pin :
		{
            // detect_hook(BOARD_ACCEL_TOE);
            accel_update_flag |= 1 << IMU_DR_SHFITS;
            accel_temp_update_flag |= 1 << IMU_DR_SHFITS;
            if (imu_start_dma_flag)
            {
                imu_cmd_spi_dma(&hspi2);
            }
			break;
		}
		case INT3_GYRO_Pin :
		{
           //detect_hook(BOARD_GYRO_TOE);
            gyro_update_flag |= 1 << IMU_DR_SHFITS;
            if (imu_start_dma_flag)
            {
                imu_cmd_spi_dma(&hspi2);
            }
			break;
		}
        case Awake_Task_Pin :
        {
            imu_read_flag = 1;
            // wake up the task
            // 唤醒任务
            if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
            {
                communication_frame_rate_update(IMU_TOE);
                static BaseType_t xHigherPriorityTaskWoken;
                vTaskNotifyGiveFromISR(INS_Task_local_handler, &xHigherPriorityTaskWoken);
                portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
            }
            break;
        }

	}
}
    /**
 * @brief          根据imu_update_flag的值开启SPI DMA
 * @param[in]      temp:bmi088的温度
 * @retval         none
 */
 void imu_cmd_spi_dma(SPI_HandleTypeDef *what_spi)
{
    // 开启陀螺仪的DMA传输
    if (
        (gyro_update_flag & (1 << IMU_DR_SHFITS)) &&
        !(((DMA_Stream_TypeDef *)what_spi->hdmarx->Instance)->CR & DMA_SxCR_EN) &&
        !(((DMA_Stream_TypeDef *)what_spi->hdmarx->Instance)->CR & DMA_SxCR_EN) &&
        !(accel_update_flag & (1 << IMU_SPI_SHFITS)) &&
        !(accel_temp_update_flag & (1 << IMU_SPI_SHFITS))
       )
    {
        gyro_update_flag &= ~(1 << IMU_DR_SHFITS);
        gyro_update_flag |= (1 << IMU_SPI_SHFITS);
        BMI088_GYRO_NS_L();
		SCB_CleanDCache_by_Addr((uint8_t*)gyro_dma_tx_buf, SPI_DMA_GYRO_LENGHT);
        SPI_DMA_enable(what_spi,gyro_dma_tx_buf,gyro_dma_rx_buf, SPI_DMA_GYRO_LENGHT);
        return;
    }
    // 开启加速度计的DMA传输
    if ((accel_update_flag & (1 << IMU_DR_SHFITS)) &&
    !(((DMA_Stream_TypeDef *)what_spi->hdmarx->Instance)->CR & DMA_SxCR_EN) &&
    !(((DMA_Stream_TypeDef *)what_spi->hdmarx->Instance)->CR & DMA_SxCR_EN) &&
    !(gyro_update_flag & (1 << IMU_SPI_SHFITS)) &&
    !(accel_temp_update_flag & (1 << IMU_SPI_SHFITS)))
    {
        accel_update_flag &= ~(1 << IMU_DR_SHFITS);
        accel_update_flag |= (1 << IMU_SPI_SHFITS);
        BMI088_ACCEL_NS_L();
		SCB_CleanDCache_by_Addr((uint8_t*)accel_dma_tx_buf, SPI_DMA_ACCEL_LENGHT);
        SPI_DMA_enable(what_spi,accel_dma_tx_buf,accel_dma_rx_buf, SPI_DMA_ACCEL_LENGHT);
        return;
    }
    //温度
    if ((accel_temp_update_flag & (1 << IMU_DR_SHFITS)) && !(((DMA_Stream_TypeDef *)what_spi->hdmarx->Instance)->CR & DMA_SxCR_EN) && !(((DMA_Stream_TypeDef *)what_spi->hdmarx->Instance)->CR & DMA_SxCR_EN) && !(gyro_update_flag & (1 << IMU_SPI_SHFITS)) && !(accel_update_flag & (1 << IMU_SPI_SHFITS)))
    {
        accel_temp_update_flag &= ~(1 << IMU_DR_SHFITS);
        accel_temp_update_flag |= (1 << IMU_SPI_SHFITS);

        BMI088_ACCEL_NS_L();
		SCB_CleanDCache_by_Addr((uint8_t*)accel_temp_dma_tx_buf, SPI_DMA_ACCEL_TEMP_LENGHT);
        SPI_DMA_enable(what_spi,accel_temp_dma_tx_buf, accel_temp_dma_rx_buf, SPI_DMA_ACCEL_TEMP_LENGHT);
        return;
    }
}
void User_Spi_Dma_IRQ(SPI_HandleTypeDef *what_spi)
{
    if (__HAL_DMA_GET_FLAG(what_spi->hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(what_spi->hdmarx)) != RESET)
    {
        __HAL_DMA_CLEAR_FLAG(what_spi->hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(what_spi->hdmarx));
        // gyro read over
        // 陀螺仪读取完毕
        if (gyro_update_flag & (1 << IMU_SPI_SHFITS))
        {
            gyro_update_flag &= ~(1 << IMU_SPI_SHFITS);
            gyro_update_flag |= (1 << IMU_UPDATE_SHFITS);
            BMI088_GYRO_NS_H();
        }
        // accel read over
        // 加速度计读取完毕
        if (accel_update_flag & (1 << IMU_SPI_SHFITS))
        {
            accel_update_flag &= ~(1 << IMU_SPI_SHFITS);
            accel_update_flag |= (1 << IMU_UPDATE_SHFITS);
            BMI088_ACCEL_NS_H();
        }
        // temperature read over
        // 温度读取完毕
        if (accel_temp_update_flag & (1 << IMU_SPI_SHFITS))
        {
            accel_temp_update_flag &= ~(1 << IMU_SPI_SHFITS);
            accel_temp_update_flag |= (1 << IMU_UPDATE_SHFITS);
            BMI088_ACCEL_NS_H();
        }

        imu_cmd_spi_dma(what_spi);
        if(
            (gyro_update_flag & (1 << IMU_UPDATE_SHFITS)) ||
            (accel_update_flag & (1 << IMU_UPDATE_SHFITS)) ||
            (accel_temp_update_flag & (1 << IMU_UPDATE_SHFITS))
          )
        {
            __HAL_GPIO_EXTI_GENERATE_SWIT(Awake_Task_Pin);
        }
    }
}
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance==SPI2)
    {
        bmi088_DMA_Errr_Handle(hspi);
    }
}
//
void bmi088_DMA_Errr_Handle(SPI_HandleTypeDef *hspi)
{

}
int if_reset=0;
void IMU_Offline_Hnedle(void)
{
    if_reset++;
    BMI088_GYRO_NS_L();
    SCB_CleanDCache_by_Addr((uint8_t*)gyro_dma_tx_buf, SPI_DMA_GYRO_LENGHT);
    SPI_DMA_enable(&hspi2,gyro_dma_tx_buf,gyro_dma_rx_buf, SPI_DMA_GYRO_LENGHT);
    imu_start_dma_flag=1;
    communication_frame_rate_update(IMU_TOE);
}
