# BMI088 DMA 读取链路修复说明

> 记录本次「IMU 读不到数据」的全部代码改动：改前问题 → 改动前 → 改动后 → 原因与影响。
>
> 涉及文件：`IMU/inc/BMI088_Drive_DMA.h`、`IMU/src/BMI088_Drive_DMA.c`、
> `Core/Src/stm32h7xx_it.c`、`Core/Src/gpio.c`
>
> 配套阅读：`docs/bmi088-dma-pitfalls.md`（通用踩坑与调试方法）

---

## 一、改动总览

| 文件 | 改动数 | 说明 |
|---|---|---|
| `IMU/inc/BMI088_Drive_DMA.h` | 4 | 读命令位、缓冲区/传输长度宏 |
| `IMU/src/BMI088_Drive_DMA.c` | 9 | DMA 启动方式、PAR 地址、解码偏移、符号类型、轴映射 |
| `Core/Src/stm32h7xx_it.c` | 2 | 删除重复/错误的中断处理调用 |
| `Core/Src/gpio.c` | 1 | 软件唤醒引脚的 EXTI 边沿 |
| `Core/Inc/FreeRTOSConfig.h` | 0 | 曾临时修改，已完全恢复原样 |
| `IMU/src/ins_task.c` | 0 | 曾试改 EKF 参数，已回退；姿态解算部分未动 |

---

## 二、改前代码的问题（按数据流排序）

原始代码在 **6 个环节全部断开**，任意一处都足以导致「一行数据都读不到」：

```
① 读命令错误   ──► SPI 发的是"写"指令，芯片不返回数据
② DMA 使能位写错 ─► SPI 永不产生 DMA 请求
③ TSIZE 未设置  ──► SPI 认为要传 0 字节
④ CSTART 未置位 ──► 主机传输不启动
⑤ TC 中断未使能 ──► DMA 完成后 CPU 不知道
⑥ 任务无超时阻塞 ─► 上面任一环节断，整个 INS 任务永久挂死
```

即使全部打通，还有 **3 处解码错误** 会让数据是垃圾：

```
⑦ 加速度解码少算了 dummy 字节 → 三轴全部错位
⑧ 缓冲区长度与传输长度不一致 → Z 轴高字节丢失 / DMA 写越界
⑨ uint16_t + Axis_X 三连赋值 → 符号丢失、Y/Z 恒为 0
```

---

## 三、逐项对比

### 改动 1：读命令位（`BMI088_Drive_DMA.h`）

**问题**：BMI088 的 SPI 协议规定 **地址 bit7 = 1 表示读**。
原代码把 `READ_FLAG` 定义成 `0x7F`，拼出来的命令 bit7 = 0，芯片当成**写操作**，不会返回任何数据。

```c
/* ── 改前 ────────────────────────────────────────── */
#define READ_FLAG  0X7F
#define WRITE_FLAG 0x80

/* ── 改后 ────────────────────────────────────────── */
#define READ_FLAG  0x80
#define WRITE_FLAG 0X7F
```

**验证**：`BMI088_ACCEL_XOUT_L(0x12) | 0x80 = 0x92` ✅；
改前是 `0x12 | 0x7F = 0x7F` ❌。

对照驱动里的正确写法 `BMI088driver.c:43`：

```c
BMI088_read_write_byte((reg) | 0x80);
```

---

### 改动 2：陀螺缓冲区/传输长度（`BMI088_Drive_DMA.h`）

**问题**：陀螺从 `0x00` 起读 9 字节才能覆盖到 `RATE_Z_MSB(0x07)`。
改前缓冲区 9、但 DMA 只传 8，导致 `rx[8]` 永远收不到 → Z 轴高字节恒为 0（或残留垃圾）。

```c
/* ── 改前 ────────────────────────────────────────── */
#define GYRO_BUF_LENTH        9
#define SPI_DMA_GYRO_LENGHT   8      // ← 少传 1 字节

/* ── 改后 ────────────────────────────────────────── */
#define GYRO_BUF_LENTH        9
#define SPI_DMA_GYRO_LENGHT   9
```

**实测证据**：修复前 `BMI088_Raw_Data.Gyro[2]` 恒为 0；
修复后读到真实 Z 轴角速度（静止时约 -0.015 rad/s）。

---

### 改动 3：加速度缓冲区/传输长度（`BMI088_Drive_DMA.h`）

**问题**：改前缓冲区只有 8 字节，但 DMA 要写 9 字节 → **越界写 1 字节**，会踩坏 `.RAM_D1` 里相邻的变量。

```c
/* ── 改前 ────────────────────────────────────────── */
#define ACCEL_BUF_LENTH       8      // ← 缓冲区不够
#define SPI_DMA_ACCEL_LENGHT  9      // ← DMA 写 9 字节

/* ── 改后 ────────────────────────────────────────── */
#define ACCEL_BUF_LENTH       9
#define SPI_DMA_ACCEL_LENGHT  9
```

编译器的原始警告（已被消除）：

```
warning: 'memcpy' writing 9 bytes into a region of size 8 overflows the destination
warning: excess elements in array initializer
```

---

### 改动 4：DMA 使能位写错寄存器（`Spi_Dma_Init`）

**问题**：STM32H7 的 SPI DMA 使能位在 **`CFG1`（偏移 0x08）**，原代码写到了 `CR1`（偏移 0x00）：

```c
/* stm32h723xx.h:18440-18445 */
#define SPI_CFG1_RXDMAEN_Pos   (14U)
#define SPI_CFG1_TXDMAEN_Pos   (15U)
```

写到 `CR1` 的 bit14/15（保留位）上，真正的 `CFG1.TXDMAEN/RXDMAEN` 保持 0 → **SPI 永远不会向 DMA 发请求**。

```c
/* ── 改前 ────────────────────────────────────────── */
SET_BIT(what_spi->Instance->CR1, SPI_CFG1_TXDMAEN);
SET_BIT(what_spi->Instance->CR1, SPI_CFG1_RXDMAEN);

/* ── 改后 ────────────────────────────────────────── */
SET_BIT(what_spi->Instance->CFG1, SPI_CFG1_TXDMAEN);
SET_BIT(what_spi->Instance->CFG1, SPI_CFG1_RXDMAEN);
```

---

### 改动 5：`PAR` 写成了寄存器的值（`Spi_Dma_Init`）

**问题**：`PAR` 是**外设数据寄存器地址**。原代码解引用取了寄存器内容（通常为 0），再当地址用：

```c
/* ── 改前 ────────────────────────────────────────── */
hdmarx->Instance->PAR = (uint32_t) what_spi->Instance->RXDR;   // ← 读到 0
hdmatx->Instance->PAR = (uint32_t) what_spi->Instance->TXDR;   // ← 读到 0

/* ── 改后 ────────────────────────────────────────── */
hdmarx->Instance->PAR = (uint32_t)&what_spi->Instance->RXDR;   // ← 0x40003830
hdmatx->Instance->PAR = (uint32_t)&what_spi->Instance->TXDR;   // ← 0x40003820
```

改前 DMA 会往地址 `0x00000000` 搬运数据。

---

### 改动 6：`Spi_Dma_Init` 不再启动传输

**问题**：原实现在初始化函数里直接 enable DMA 并立即启动一次传输，但：
- 没有设置 `SPI_CR2.TSIZE`
- 没有置 `SPI_CR1.CSTART`
- 此时 CS 还是高的

结果这第一次传输永远完成不了，`DMA_SxCR.EN` 保持 1，
之后 `imu_cmd_spi_dma()` 里的 `!(CR & EN)` 判断恒假 → **后续所有传输都启动不了**。

```c
/* ── 改前（节选）──────────────────────────────────── */
__HAL_SPI_ENABLE(what_spi);
...
__HAL_DMA_ENABLE(what_spi->hdmarx);      // ← 立即启动，但 SPI 不会发请求
while ((CR & DMA_SxCR_EN) == 0);
__HAL_DMA_ENABLE(what_spi->hdmatx);
while ((CR & DMA_SxCR_EN) == 0);

/* ── 改后 ────────────────────────────────────────── */
/* 只做静态配置，不启动传输；每次传输由 SPI_DMA_enable() 完整启动 */
SET_BIT(what_spi->Instance->CFG1, SPI_CFG1_TXDMAEN);
SET_BIT(what_spi->Instance->CFG1, SPI_CFG1_RXDMAEN);

__HAL_DMA_DISABLE(what_spi->hdmarx);     /* 确保关闭 */
__HAL_DMA_DISABLE(what_spi->hdmatx);
/* 配置 M0AR / PAR / NDTR */
__HAL_DMA_ENABLE_IT(what_spi->hdmarx, DMA_IT_TC);
/* 不 enable DMA，不启动传输 */
```

---

### 改动 7：TC 中断未使能（`Spi_Dma_Init`）

**问题**：`HAL_DMA_Init()` 里有一句会**清除所有传输中断使能位**：

```c
/* Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma.c:808-812 */
((DMA_Stream_TypeDef *)hdma->Instance)->CR &= ~(DMA_IT_TC | DMA_IT_TE | DMA_IT_DME | DMA_IT_HT);
```

所以 `MX_SPI2_Init()` 之后 `TCIE = 0`。原代码从未重新置位，
DMA 传完也不会有中断 → 状态机永远停在「传输中」。

```c
/* ── 改前 ────────────────────────────────────────── */
/* 无任何 TCIE 相关代码 */

/* ── 改后 ────────────────────────────────────────── */
__HAL_DMA_CLEAR_FLAG(what_spi->hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(what_spi->hdmarx));
__HAL_DMA_ENABLE_IT(what_spi->hdmarx, DMA_IT_TC);
```

---

### 改动 8：SPI 传输启动方式（`SPI_DMA_enable`）★核心

**问题**：原实现纯手写寄存器，缺了 H7 SPI v2 的两个**必需步骤**：

| 缺失项 | 后果 |
|---|---|
| `SPI_CR2.TSIZE` 未写 | SPI 认为要传 0 个数据包，**不产生任何 DMA 请求** |
| `SPI_CR1.CSTART` 未置位 | 主机模式下传输**不会启动** |

**实测寄存器证据**（修复前）：

```
DMA1.S5CR   = 0x00030411   ; EN=1（一直不清零）, TCIE=1, DIR=P2M
DMA1.S5NDTR = 0x00000009   ; 9 —— 一个字节都没搬
SPI2.CR2    = 0x00000001   ; TSIZE=1（上一次阻塞传输的残留值）
SPI2.SR     = 0x00090012   ; CTSIZE=9, TXTF=1, TXP=1, EOT=0
```

SPI 已使能、DMAEN 已置位、TX FIFO 空、有发送空间，**就是不请求 DMA**。

**改法**：放弃手写，改用 HAL 已验证的路径（`HAL_SPI_TransmitReceive_DMA` 内部会自动写 TSIZE + CSTART）：

```c
/* ── 改前（约 60 行手写寄存器）────────────────────── */
__HAL_SPI_DISABLE(what_spi);
__HAL_DMA_DISABLE(...);
__HAL_DMA_CLEAR_FLAG(...) × 10;
M0AR / PAR / NDTR 赋值
__HAL_DMA_SET_COUNTER(...) × 2
__HAL_DMA_ENABLE(...) × 2
__HAL_SPI_ENABLE(what_spi);
/* ← 没有 TSIZE，没有 CSTART */

/* ── 改后 ────────────────────────────────────────── */
void SPI_DMA_enable(SPI_HandleTypeDef *what_spi, uint8_t *tx_buf, uint8_t *rx_buf, uint16_t ndtr)
{
    /* 复位 HAL 状态机，保证可重复启动 */
    what_spi->Lock      = HAL_UNLOCKED;
    what_spi->State     = HAL_SPI_STATE_READY;
    what_spi->ErrorCode = HAL_SPI_ERROR_NONE;

    (void)HAL_SPI_TransmitReceive_DMA(what_spi, tx_buf, rx_buf, ndtr);
}
```

**附带收益**：FLASH 占用从 206 KB 降到 175 KB。

---

### 改动 9：新增 HAL SPI 完成回调（`HAL_SPI_TxRxCpltCallback`）

**问题**：原完成处理放在 `DMA1_Stream5_IRQHandler` 里、由用户函数 `User_Spi_Dma_IRQ()` 检查 TC 标志。
改用 HAL 启动 DMA 后，TC 标志由 `HAL_DMA_IRQHandler()` 消费，用户函数查不到标志 → 不会执行。

**改法**：新增 HAL 的标准完成回调，逻辑与原来一致（去掉 TC 标志检查）：

```c
/* ── 改前 ────────────────────────────────────────── */
/* 无此函数；完成处理靠 stm32h7xx_it.c 里手动调用 User_Spi_Dma_IRQ() */

/* ── 改后（新增）─────────────────────────────────── */
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance != SPI2) return;

    if (gyro_update_flag & (1 << IMU_SPI_SHFITS))
    {
        gyro_update_flag &= ~(1 << IMU_SPI_SHFITS);
        gyro_update_flag |= (1 << IMU_UPDATE_SHFITS);
        BMI088_GYRO_NS_H();              /* 拉高 CS */
    }
    if (accel_update_flag & (1 << IMU_SPI_SHFITS))      { /* 同上 */ }
    if (accel_temp_update_flag & (1 << IMU_SPI_SHFITS)) { /* 同上 */ }

    imu_cmd_spi_dma(hspi);               /* 继续处理下一路 */

    if (gyro_update_flag & (1 << IMU_UPDATE_SHFITS))
    {
        __HAL_GPIO_EXTI_GENERATE_SWIT(Awake_Task_Pin);   /* 唤醒任务 */
    }
}
```

> 原 `User_Spi_Dma_IRQ()` 函数仍保留在文件中，但已无调用者。

---

### 改动 10：删除中断里的错误/重复调用（`stm32h7xx_it.c`）

**问题**：两处手动调用，其中一处传错句柄：

```c
/* ── 改前 ────────────────────────────────────────── */
void DMA1_Stream5_IRQHandler(void)      /* SPI2_RX 的 DMA */
{
  User_Spi_Dma_IRQ(&hspi2);             /* 与 HAL 重复处理 */
  HAL_DMA_IRQHandler(&hdma_spi2_rx);
}

void SPI2_IRQHandler(void)
{
  User_Spi_Dma_IRQ(&hspi6);             /* ❌ hspi6 是 WS2812 的，hdmarx == NULL */
  HAL_SPI_IRQHandler(&hspi2);
}

/* ── 改后 ────────────────────────────────────────── */
void DMA1_Stream5_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream5_IRQn 0 */
  /* SPI2 的 DMA 完成统一由 HAL_SPI_TxRxCpltCallback 处理 */
  /* USER CODE END DMA1_Stream5_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_spi2_rx);
}

void SPI2_IRQHandler(void)
{
  HAL_SPI_IRQHandler(&hspi2);           /* 已删除 User_Spi_Dma_IRQ(&hspi6) */
}
```

`hspi6` 只配置了 TX（BDMA），`hdmarx == NULL`，
`__HAL_DMA_GET_FLAG(NULL->hdmarx, ...)` 会解引用空指针，可能触发 HardFault。

---

### 改动 11：陀螺解码偏移（`Bmi088_Gyro_Decode`）

**问题**：DMA 全双工比阻塞式读多一个「地址回波字节」，所有数据下标要整体后移 1。

```c
/* ── 改前 ────────────────────────────────────────── */
temp_message_x = (uint16_t)((gyro_dma_rx_buf[3] << 8) | gyro_dma_rx_buf[2]);
temp_message_y = (uint16_t)((gyro_dma_rx_buf[5] << 8) | gyro_dma_rx_buf[4]);
temp_message_z = (uint16_t)((gyro_dma_rx_buf[7] << 8) | gyro_dma_rx_buf[6]);

/* ── 改后 ────────────────────────────────────────── */
/* 读 0x00 起 9 字节：rx[0]=回波, rx[1]=CHIP_ID, rx[2]=0x01, rx[3..8]=X/Y/Z */
temp_message_x = (int16_t)((gyro_dma_rx_buf[4] << 8) | gyro_dma_rx_buf[3]);
temp_message_y = (int16_t)((gyro_dma_rx_buf[6] << 8) | gyro_dma_rx_buf[5]);
temp_message_z = (int16_t)((gyro_dma_rx_buf[8] << 8) | gyro_dma_rx_buf[7]);
```

**验证**：`rx[1]` 应等于 `BMI088_GYRO_CHIP_ID_VALUE(0x0F)`，实测 ✅，同时 `Gyro[0..2]` 静止时接近 0。

---

### 改动 12：加速度解码偏移（`Bmi088_Accel_Decode`）★

**问题**：BMI088 **加速度计的 SPI 多字节读带 1 个 dummy 字节**，陀螺没有。
原代码按「无 dummy」解，导致三轴整体错位 1 字节。

**实测原始字节**（修复前）：

```
accel_dma_rx_buf = [0]=255 [1]=0 [2]=134 [3]=0 [4]=146 [5]=0 [6]=46 [7]=21 [8]=64
                          ^        ^         ^        ^
                        全为 0，且隔一个出现 —— 典型 dummy 错位特征
```

用物理量反推验证：

| 假设的偏移 | 计算结果 | 是否合理 |
|---|---|---|
| `rx[2]<<8\|rx[1]`（改前） | `0x0086 = 134` → 0.24 m/s² | ✗ |
| `rx[7]<<8\|rx[6]`（改后） | `0x152E = 5422` → **9.73 m/s²** | ✅ ≈ 1g |

```c
/* ── 改前 ────────────────────────────────────────── */
temp_acc_x = (uint16_t)((accel_dma_rx_buf[2] << 8) | accel_dma_rx_buf[1]);
temp_acc_y = (uint16_t)((accel_dma_rx_buf[4] << 8) | accel_dma_rx_buf[3]);
temp_acc_z = (uint16_t)((accel_dma_rx_buf[6] << 8) | accel_dma_rx_buf[5]);

/* ── 改后 ────────────────────────────────────────── */
/* rx[0]=地址回波, rx[1]=dummy, rx[2..7]=X/Y/Z 高低字节 */
temp_acc_x = (int16_t)((accel_dma_rx_buf[3] << 8) | accel_dma_rx_buf[2]);
temp_acc_y = (int16_t)((accel_dma_rx_buf[5] << 8) | accel_dma_rx_buf[4]);
temp_acc_z = (int16_t)((accel_dma_rx_buf[7] << 8) | accel_dma_rx_buf[6]);
```

**验证**：修复后 `Accel[2] = 9.73 m/s²`、`Accel[0] = -0.06`、`Accel[1] = -0.27`（静止水平）✅

---

### 改动 13：有符号类型（`Bmi088_Gyro_Decode` / `Bmi088_Accel_Decode`）

**问题**：陀螺和加速度的原始数据是 **16 位二补码有符号数**。
用 `uint16_t` 会让所有负值变成 65000+ 的大正数，姿态解算直接失效。

```c
/* ── 改前 ────────────────────────────────────────── */
static uint16_t temp_message_x, temp_message_y, temp_message_z;
static uint16_t temp_acc_x, temp_acc_y, temp_acc_z;

/* ── 改后 ────────────────────────────────────────── */
static int16_t temp_message_x, temp_message_y, temp_message_z;
static int16_t temp_acc_x, temp_acc_y, temp_acc_z;
```

---

### 改动 14：三轴赋值笔误（`Bmi088_Gyro_Decode`）

**问题**：三行都写进了 `Axis_X`，结果 X 被 Z 覆盖，Y/Z 恒为 0。

```c
/* ── 改前 ────────────────────────────────────────── */
the_BMI088->Gyro[Axis_X] = temp_message_x * BMI088_GYRO_SEN;
the_BMI088->Gyro[Axis_X] = temp_message_y * BMI088_GYRO_SEN;   /* ❌ 应为 Axis_Y */
the_BMI088->Gyro[Axis_X] = temp_message_z * BMI088_GYRO_SEN;   /* ❌ 应为 Axis_Z */

/* ── 改后 ────────────────────────────────────────── */
the_BMI088->Gyro[Axis_X] = temp_message_x * BMI088_GYRO_SEN;
the_BMI088->Gyro[Axis_Y] = temp_message_y * BMI088_GYRO_SEN;
the_BMI088->Gyro[Axis_Z] = temp_message_z * BMI088_GYRO_SEN;
```

---

### 改动 15：`imu_start_dma_flag` 置位时机（`Bmi088_Data_Init`）

**问题**：这个 flag 决定 EXTI 回调里是否启动 DMA。原代码**从未置 1** → 外部中断只置标志，永远不启动传输。

此外，置位位置也重要：必须放在 `Spi_Dma_Init()` **之后**，
否则 EXTI 可能在 `PAR` 还没指向 SPI 时就触发，DMA 会往地址 0 搬数据。

```c
/* ── 改前 ────────────────────────────────────────── */
void Bmi088_Data_Init()
{
    imu_start_dma_flag = 1;              /* 位置过早：DMA 还没配置好 */
    ...
    Spi_Dma_Init(&hspi2, ...);
}

/* ── 改后 ────────────────────────────────────────── */
void Bmi088_Data_Init()
{
    ...
    Spi_Dma_Init(&hspi2, gyro_dma_tx_buf, gyro_dma_rx_buf, GYRO_BUF_LENTH);
    /* DMA 外设地址等参数就绪后，才允许 EXTI 回调启动传输 */
    imu_start_dma_flag = 1;
}
```

---

### 改动 16：唤醒任务的函数（`Bmi088_Data_Init`）

**问题**：`xTaskGetHandle()` 需要 `INCLUDE_xTaskGetHandle == 1`，而 `FreeRTOSConfig.h` 没开，
链接时符号悬空，GNU ld 报出晦涩的 `Unknown destination type (ARM/Thumb)`。

改 `FreeRTOSConfig.h` 会被 CubeMX 重新生成时覆盖，所以改业务代码更稳妥。

```c
/* ── 改前 ────────────────────────────────────────── */
INS_Task_local_handler = xTaskGetHandle(pcTaskGetName(NULL));

/* ── 改后 ────────────────────────────────────────── */
INS_Task_local_handler = xTaskGetCurrentTaskHandle();
```

`xTaskGetCurrentTaskHandle()` 的编译条件是
`(INCLUDE_xTaskGetCurrentTaskHandle==1) || (configUSE_MUTEXES==1)`，
CMSIS-RTOS V2 工程必开 mutex，且 `FreeRTOSConfig.h:119` 已显式启用，双保险。

> 顺带修正语义：原写法「取当前任务名 → 按名反查」在存在同名任务时会返回错误的任务；
> `INS_Task_local_handler` 后续用于 `vTaskNotifyGiveFromISR()`，句柄错了会唤醒别的任务。

---

### 改动 17：软件唤醒引脚的 EXTI 边沿（`gpio.c`）

**问题**：`User_Spi_Dma_IRQ()` 用 `__HAL_GPIO_EXTI_GENERATE_SWIT(Awake_Task_Pin)` 唤醒任务。
这个宏写 `EXTI->SWIER1`，产生的是**上升沿**信号。

原配置是**下降沿**，软件触发**完全无效** → 任务永远收不到通知。

```c
/* ── 改前 ────────────────────────────────────────── */
GPIO_InitStruct.Pin  = Awake_Task_Pin;
GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;   /* ❌ 软件触发是上升沿 */
GPIO_InitStruct.Pull = GPIO_PULLUP;

/* ── 改后 ────────────────────────────────────────── */
GPIO_InitStruct.Pin  = Awake_Task_Pin;
GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;    /* ✅ */
GPIO_InitStruct.Pull = GPIO_PULLDOWN;
```

同步修改了 `H7_Cmake.ioc` 中的 `PC13.GPIO_ModeDefaultEXTI=GPIO_MODE_IT_RISING`，
避免 CubeMX 重新生成时被改回下降沿。

> 注意：`INT1_ACCEL_Pin`、`INT3_GYRO_Pin` 是**硬件**中断，由 BMI088 主动拉低产生下降沿，
> 保持 `GPIO_MODE_IT_FALLING` 不变，不要一起改。

---

## 四、字节布局对照表

### 陀螺（命令 `0x00|0x80 = 0x80`，传输 9 字节）

| 下标 | 内容 | 原代码 | 现在 |
|---|---|---|---|
| `rx[0]` | 地址回波，无效 | — | — |
| `rx[1]` | `CHIP_ID` = `0x0F` | 用于自检 ✅ | 用于自检 ✅ |
| `rx[2]` | `0x01` reserved | 被当成 X 低字节 ❌ | 跳过 |
| `rx[3]`/`rx[4]` | X_LSB / X_MSB | 被当成 X 高/X 低 ❌ | **X** ✅ |
| `rx[5]`/`rx[6]` | Y_LSB / Y_MSB | 被当成 Y 高/Y 低 ❌ | **Y** ✅ |
| `rx[7]`/`rx[8]` | Z_LSB / Z_MSB | 越界/漏传 ❌ | **Z** ✅ |

### 加速度（命令 `0x12|0x80 = 0x92`，传输 9 字节）

| 下标 | 内容 | 原代码 | 现在 |
|---|---|---|---|
| `rx[0]` | 地址回波，无效 | — | — |
| `rx[1]` | **dummy** | 被当成 X 低字节 ❌ | 跳过 |
| `rx[2]`/`rx[3]` | X_LSB / X_MSB | 被当成 X 高/Y 低 ❌ | **X** ✅ |
| `rx[4]`/`rx[5]` | Y_LSB / Y_MSB | 被当成 Y 高/Z 低 ❌ | **Y** ✅ |
| `rx[6]`/`rx[7]` | Z_LSB / Z_MSB | 被当成 Z 高/越界 ❌ | **Z** ✅ |

### 温度（命令 `0x22|0x80 = 0xA2`，传输 4 字节）

| 下标 | 内容 |
|---|---|
| `rx[0]` | 地址回波 |
| `rx[1]` | dummy |
| `rx[2]`/`rx[3]` | TEMP_MSB / TEMP_LSB |

```c
raw = (rx[2] << 3) | (rx[3] >> 5);   /* 原代码即如此，正确，未改动 */
```

---

## 五、未启用 / 已回退的改动

### 5.1 `Bmi088_Data_Read()` 的超时保护（已回退为无超时）

曾改为 5 ms 超时，避免 IMU 掉线时拖死整个 INS 任务；
后按你的要求恢复为原始的无超时阻塞：

```c
/* 当前实际代码 */
while (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != pdPASS)
{
}
```

> 风险提示：链路上任何一环断开（SPI/DMA/EXTI），`Start_INS_Task` 会永久停在这里，
> 连带 EKF、温度控制、`IMU_TASK_READY` 事件全部停摆。

### 5.2 `BMI088_Zero_Drift_Track()`（函数已写入，调用被注释）

静止检测（三轴 |ω| < 1.15 °/s 且 |a| ≈ 1g）时以 5 s 时间常数把 `GyroOffset` 拉向当前读数，
用于抑制温漂/标定残差。

```c
void BMI088_Data_Up_Data(IMU_Data_t *bmi088)
{
    //BMI088_Zero_Drift_Track(bmi088);   /* ← 当前注释掉，不生效 */
    ...
}
```

### 5.3 `BMI088_Drive_DMA.c` 的 `#include <math.h>`

为 `sqrtf` / `fabsf` 添加。当前无调用者（ZUPT 未启用），保留无副作用。

### 5.4 `ins_task.c` 的 EKF 参数（已回退）

曾试改 `IMU_QuaternionEKF_Init(10, 0.001, 10000000, 1, 0)` 为更快的收敛参数，
**已回退**，姿态解算相关代码（含欧拉角、Pitch/Roll 映射）**完全未改动**。

---

## 六、修复后的实测验证

| 检查项 | 修复前 | 修复后 |
|---|---|---|
| `imu_init_ok` | — | `1` |
| `gyro_dma_rx_buf[1]` | `0xB1`（垃圾） | **`0x0F`**（CHIP_ID 正确） |
| `BMI088_Raw_Data.Gyro[0..2]` | 全 0 | `0.002 / -0.014 / -0.022`（静止） |
| `BMI088_Raw_Data.Accel[0..2]` | `34.9 / 54.7 / 25.7`（荒谬） | **`-0.06 / -0.27 / 9.73`**（1g） |
| `BMI088_Raw_Data.temper` | `-103` | **`32.6 ℃`** |
| `gyro_update_flag` | 恒为 bit0（DR 卡死） | 能走完 DR → SPI → UPDATE |
| `accel_update_flag` | 恒为 `3`（SPI 位卡死） | 能正常归零 |
| `DMA1.S5NDTR` | 恒为 9（不搬） | 正常递减到 0 |
| INS 任务 | 永久阻塞 | 正常循环 |

---

## 七、后续建议

1. **`Bmi088_Data_Read()` 建议加超时**：IMU 掉线不应拖死整机（见 5.1）
2. **确认姿态映射是否符合安装方向**：`ins_task.c:150-151` 的
   `INS.Pitch = QEKF_INS.Roll; INS.Roll = QEKF_INS.Pitch;` 是交叉映射，
   若非有意为之需核对
3. **建议给 `.RAM_D1` 配 MPU Non-cacheable**：目前靠手工 Clean/Invalidate 维护一致性，
   且长度参数不足一个 cache line（依赖 `aligned(32)` 才侥幸安全）
4. **温度读取需先触发转换**（写 `0x7E = 0xA8`），否则读到的是上次结果
