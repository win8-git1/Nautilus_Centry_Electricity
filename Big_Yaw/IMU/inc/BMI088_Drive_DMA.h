
#ifndef BMI088_DRIVER_DMA_H
#define BMI088_DRIVER_DMA_H
#include "main.h"
#include "spi.h"
#include "stdbool.h"
#include "BMI088driver.h"

#define ACCEL_BUF_LENTH 8
#define GYRO_BUF_LENTH  9
#define TEMPER_BUF_LENTH  4

#define SPI_DMA_ACCEL_LENGHT      8
#define SPI_DMA_GYRO_LENGHT       9
#define SPI_DMA_ACCEL_TEMP_LENGHT 4


#define IMU_DR_SHFITS        0
#define IMU_SPI_SHFITS       1
#define IMU_UPDATE_SHFITS        2


#define BMI088_GYRO_RX_BUF_DATA_OFFSET  1
#define BMI088_ACCEL_RX_BUF_DATA_OFFSET 2

#define Padding_Bit 0x55 //填充位，无意义
#define READ_FLAG  0x80  //高位为1，剩余位数为0，和寄存器相或 ，读寄存器
#define WRITE_FLAG 0X7F  //高位为0，剩余位数全位1，和寄存器相与 写寄存器

//
#define Axis_X 0
#define Axis_Y 1
#define Axis_Z 2

typedef struct
{
    //六轴速度
    float Accel[3];
    float Gyro[3];
    //温度
    float  temper;

    bool if_accel_ready;
    bool if_gyro_ready;
    /* data */
}BMI088_Drive_DMA_t;
void bmi088_DMA_Errr_Handle(SPI_HandleTypeDef *hspi);
void Spi_Dma_Init(SPI_HandleTypeDef *what_spi,uint8_t  *tx_buf ,uint8_t *rx_buf,uint16_t lenth);
void imu_cmd_spi_dma(SPI_HandleTypeDef *what_spi);
void Bmi088_Data_Init();
void User_Spi_Dma_IRQ(SPI_HandleTypeDef *what_spi);
void Bmi088_Temper_Decode(BMI088_Drive_DMA_t * the_BMI088);
void Bmi088_Accel_Decode(BMI088_Drive_DMA_t * the_BMI088);
void Bmi088_Gyro_Decode(BMI088_Drive_DMA_t * the_BMI088);
void Bmi088_Data_Read(BMI088_Drive_DMA_t * the_BMI088);
void BMI088_Data_Up_Data (IMU_Data_t *bmi088);
void IMU_Offline_Hnedle(void);
void bmi088_DMA_Errr_Handle(SPI_HandleTypeDef *hspi);
#endif
