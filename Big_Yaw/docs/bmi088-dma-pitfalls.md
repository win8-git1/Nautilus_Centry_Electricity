# BMI088 + SPI2 + DMA 在 STM32H723 上的踩坑全记录

> 本文记录从"完全读不到 IMU 数据"到"三轴数据正确"的完整排查过程，
> 包含 20+ 个具体坑位、每个坑的**现象 / 根因 / 证据 / 修法**，以及可复用的调试方法。
>
> 适用平台：STM32H723ZGT6 + FreeRTOS(V10.6.2) + CMSIS-RTOS2 + BMI088 + SPI2 + DMA1
> 工具链：arm-none-eabi-gcc 15.3 / CMake + Ninja

---

## 0. 速查：坑位总表

| # | 层级 | 坑 | 严重度 |
|---|---|---|---|
| 1 | 链接 | `INCLUDE_xTaskGetHandle` 默认 0，`xTaskGetHandle` 无实现，ld 报 `Unknown destination type (ARM/Thumb)` | 致命 |
| 2 | 链接 | 改 `FreeRTOSConfig.h` 会被 CubeMX 覆盖 | 高 |
| 3 | SPI | H7 的 DMA 使能位在 **CFG1**，不是 CR1 | 致命 |
| 4 | SPI | **必须写 `SPI_CR2.TSIZE`**，否则 SPI 一个字节都不发 | 致命 |
| 5 | SPI | **必须置 `SPI_CR1.CSTART`**，主机模式才启动传输 | 致命 |
| 6 | SPI | 读命令必须 `reg \| 0x80`（bit7=1），写成 `\|0x7F` 变成写操作 | 致命 |
| 7 | DMA | `PAR` 要写**寄存器地址** `&Instance->RXDR`，不是寄存器**值** | 致命 |
| 8 | DMA | `HAL_DMA_Init()` 会**清除 TCIE**，手写启动必须重新使能 | 致命 |
| 9 | DMA | 中断里传错 SPI 句柄（`&hspi6` vs `&hspi2`），NULL 解引用 | 致命 |
| 10 | DMA | H7 上不建议手写 SPI-DMA 寄存器，用 `HAL_SPI_TransmitReceive_DMA()` | 建议 |
| 11 | 中断 | `__HAL_GPIO_EXTI_GENERATE_SWIT()` 产生**上升沿**，EXTI 配 FALLING 时无效 | 致命 |
| 12 | 逻辑 | `imu_start_dma_flag` 定义了但从没置 1 | 致命 |
| 13 | 逻辑 | 状态机 flag 卡在 SPI 位 → 所有分支条件都不满足 → 全系统死锁 | 致命 |
| 14 | RTOS | `ulTaskNotifyTake(pdTRUE, portMAX_DELAY)` 无超时，一断就拖死整个任务 | 高 |
| 15 | Cache | D-Cache 开着 + 无 MPU，DMA 缓冲需手工 Clean/Invalidate | 高 |
| 16 | 芯片 | 加速度计 SPI 多字节读**有 1 个 dummy 字节**，陀螺没有 | 致命 |
| 17 | 芯片 | 陀螺常规读需 **9 字节**才能取到 Z_MSB | 高 |
| 18 | 芯片 | 数据必须用 `int16_t`，`uint16_t` 会毁掉负值 | 高 |
| 19 | 解码 | 三轴都赋给 `Gyro[Axis_X]` 的复制粘贴笔误 | 中 |
| 20 | 姿态 | EKF `R=1e7` + `Q2=0.001` → 收敛需几十分钟，表现为"零漂" | 中 |

---

## 1. 数据流全景

```
BMI088 (INT1/INT3 数据就绪中断)
        │ 下降沿
        ▼
HAL_GPIO_EXTI_Callback(INT1_ACCEL_Pin / INT3_GYRO_Pin)
        │ 置 DR 标志
        ▼
imu_cmd_spi_dma(&hspi2)
        │ 拉低 CS + SPI_DMA_enable()
        ▼
HAL_SPI_TransmitReceive_DMA(&hspi2, tx, rx, len)
        │ DMA1_Stream5(RX) / Stream6(TX) 搬运
        ▼
DMA TC 中断 → HAL_DMA_IRQHandler → SPI_DMATransmitReceiveCplt
        ▼
HAL_SPI_TxRxCpltCallback()
        │ 清 SPI 位、置 UPDATE 位、拉高 CS
        ▼
__HAL_GPIO_EXTI_GENERATE_SWIT(Awake_Task_Pin)
        │ 软件 EXTI（上升沿）
        ▼
HAL_GPIO_EXTI_Callback(Awake_Task_Pin)
        │ vTaskNotifyGiveFromISR
        ▼
Bmi088_Data_Read() → Invalidate DCache → Decode → BMI088_Raw_Data
        ▼
BMI088_Data_Up_Data() → 减零偏 / 轴映射 → IMU_Data_t
        ▼
INS_Task() → QuaternionEKF → INS.Pitch / Roll / Yaw
```

标志位设计（`volatile uint8_t *_update_flag`）：

| bit | 名称 | 含义 |
|---|---|---|
| 0 | `IMU_DR_SHFITS` | 芯片有数据就绪（外部中断置位） |
| 1 | `IMU_SPI_SHFITS` | DMA 传输进行中 |
| 2 | `IMU_UPDATE_SHFITS` | 数据已就绪，待任务解码 |

> ⚠️ **只要任何一个 flag 卡在 bit1，`imu_cmd_spi_dma()` 的 `!(x_flag & SPI)` 条件就恒假，
> 全部传感器停止更新。** 这是本工程最隐蔽的死锁形态。

---

## 2. 编译与链接层

### 坑 1：`Unknown destination type (ARM/Thumb)`

**现象**

```
(xTaskGetHandle): Unknown destination type (ARM/Thumb) in IMU/CMakeFiles/IMU_LIB_SRC.dir/src/BMI088_Drive_DMA.c.obj
```

看起来像"对象文件损坏"，删 `.obj` 重建无效。

**真正原因**

- `FreeRTOSConfig.h` 未定义 `INCLUDE_xTaskGetHandle`
- `FreeRTOS.h:248-250` 默认把它设为 **0**
- `tasks.c:2366` 的 `xTaskGetHandle()` 实现被 `#if ( INCLUDE_xTaskGetHandle == 1 )` 屏蔽
- 但 `task.h:1515` 的**声明是无条件**的 → 编译通过、链接时符号悬空
- GNU ld 在为 Thumb `BL` 重定位生成 veneer 时找不到目标类型，报出这条晦涩消息

**证据（一行命令定性）**

```bash
arm-none-eabi-nm build/Debug/cmake/stm32cubemx/CMakeFiles/FreeRTOS.dir/.../tasks.c.obj | grep -i xTaskGetHandle
arm-none-eabi-nm -u build/Debug/IMU/CMakeFiles/IMU_LIB_SRC.dir/src/BMI088_Drive_DMA.c.obj | grep -i xTaskGetHandle
# 前者无输出，后者输出 U xTaskGetHandle
```

**修法**

优先改业务代码（不依赖 CubeMX 配置）：

```c
// 原：INS_Task_local_handler = xTaskGetHandle(pcTaskGetName(NULL));
INS_Task_local_handler = xTaskGetCurrentTaskHandle();
```

`xTaskGetCurrentTaskHandle()` 的编译条件是 `(INCLUDE_xTaskGetCurrentTaskHandle==1) || (configUSE_MUTEXES==1)`，
CMSIS-RTOS V2 工程必开 mutex，所以永远可用。

### 坑 2：CubeMX 会覆盖生成文件

`Core/Inc/FreeRTOSConfig.h`、`Core/Src/*.c` 都是 CubeMX 生成物。
检查方法：看 `.ioc` 的 `FREERTOS.IPParameters` 是否包含某个宏 —— 不含则该宏在重新生成时会被抹掉。

```
FREERTOS.IPParameters=Tasks01,FootprintOK,configMESSAGE_BUFFER_LENGTH_TYPE-CMSIS_V2,configTOTAL_HEAP_SIZE
```

→ 项目里没有 `INCLUDE_xTaskGetHandle`，所以写在 `FreeRTOSConfig.h` 里的宏会丢。

> **原则：能改用户自己的代码（`IMU/` `user_*`）就不要改 CubeMX 生成物。**
> 必须改时，放在 `/* USER CODE BEGIN */ ... /* USER CODE END */` 区间内。

---

## 3. SPI 层（STM32H7 SPI v2 的坑最多）

### 坑 3：DMA 使能位在 CFG1，不在 CR1

H7 的 SPI 与 F4 完全不同：

```c
/* stm32h723xx.h:18440-18445 */
#define SPI_CFG1_RXDMAEN_Pos   (14U)
#define SPI_CFG1_TXDMAEN_Pos   (15U)
```

错写：

```c
SET_BIT(what_spi->Instance->CR1, SPI_CFG1_TXDMAEN);   // ❌ 写到了 CR1（偏移0x00）
```

正确：

```c
SET_BIT(what_spi->Instance->CFG1, SPI_CFG1_TXDMAEN);  // ✅ CFG1（偏移0x08）
```

另外：**CFG1 的 DMAEN 位只能在 SPE=0 时写**（RM0468）。
`HAL_SPI_Init()` 会在 LinkDMA 之后自动置位，所以手写初始化可以省略。

### 坑 4：必须写 `SPI_CR2.TSIZE`（最隐蔽）

**现象**

- DMA 的 `NDTR = 9` 一直不变（一个字节都没搬）
- `DMA1_S5CR.EN = 1` 永远不自动清零
- `SPI2_SR`：`TXTF=1`（FIFO 空）、`TXP=1`（有空位）、`EOT=0`
- **SPI 明明已使能、DMAEN=1，就是不产生 DMA 请求**

**实测寄存器快照**

```
DMA1.S5CR   = 0x00030411   ; EN=1, TCIE=1, MINC=1, PL=3, DIR=P2M
DMA1.S5NDTR = 0x00000009   ; 9，一直没动
SPI2.CR2    = 0x00000001   ; TSIZE=1  ← 上一次阻塞传输的残留值
SPI2.SR     = 0x00090012   ; CTSIZE=9, TXTF=1, TXP=1, EOT=0
SPI2.CFG1   = 0x2007C007   ; TXDMAEN=1 RXDMAEN=1 DSIZE=7
```

**根因**

STM32H7 的 SPI **不是"使能就会传输"**。
每次传输必须显式告诉它"这次传多少个数据包"：

```c
MODIFY_REG(what_spi->Instance->CR2, SPI_CR2_TSIZE, ndtr);
```

TSIZE=0 或残留旧值时，SPI 认为没有数据要发，自然不产生任何 DMA 请求。

### 坑 5：必须置 `SPI_CR1.CSTART`

即使 TSIZE 正确，主机模式还需要：

```c
SET_BIT(what_spi->Instance->CR1, SPI_CR1_CSTART);
```

这是 H7 新增的"传输启动位"（F4 没有）。时序为：

```
SPE=0 → 写 TSIZE → 配好 DMA → DMA EN=1 → SPE=1 → CSTART=1
```

对应 HAL 源码 `HAL_SPI_TransmitReceive_DMA()`：

```c
MODIFY_REG(hspi->Instance->CR2, SPI_CR2_TSIZE, Size);
...
__HAL_SPI_ENABLE(hspi);
if (hspi->Init.Mode == SPI_MODE_MASTER)
{
    SET_BIT(hspi->Instance->CR1, SPI_CR1_CSTART);
}
```

### 坑 6：读命令位

BMI088 SPI 协议：**bit7 = 1 表示读**。

```c
#define READ_FLAG 0x7F   // ❌ 0x12 | 0x7F = 0x7F，bit7=0 → 写操作！
#define READ_FLAG 0x80   // ✅ 0x12 | 0x80 = 0x92
```

对照驱动里的正确写法（`BMI088driver.c:43`）：

```c
BMI088_read_write_byte((reg) | 0x80);
```

### 结论：H7 SPI v2 建议直接用 HAL

手写寄存器需要同时满足 TSIZE + CSTART + CFG1.DMAEN + DMAMUX + TCIE + PAR 地址……
漏一个就完全不通，且没有报错。

**推荐做法：**

```c
void SPI_DMA_enable(SPI_HandleTypeDef *what_spi, uint8_t *tx, uint8_t *rx, uint16_t ndtr)
{
    /* 复位 HAL 状态机，保证可重复启动 */
    what_spi->Lock      = HAL_UNLOCKED;
    what_spi->State     = HAL_SPI_STATE_READY;
    what_spi->ErrorCode = HAL_SPI_ERROR_NONE;

    (void)HAL_SPI_TransmitReceive_DMA(what_spi, tx, rx, ndtr);
}
```

完成事件用 HAL 回调：

```c
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance != SPI2) return;
    /* 清状态位、拉高 CS、续传下一条、唤醒任务 */
}
```

改造后 FLASH 占用从 206 KB 降到 175 KB（删掉了大量手写寄存器代码）。

---

## 4. DMA 层

### 坑 7：`PAR` 写成了寄存器的值

```c
/* ❌ 解引用读到 RXDR 的内容（通常是 0），再当地址用 */
hdmarx->Instance->PAR = (uint32_t) what_spi->Instance->RXDR;

/* ✅ & 取地址 */
hdmarx->Instance->PAR = (uint32_t)&what_spi->Instance->RXDR;
hdmatx->Instance->PAR = (uint32_t)&what_spi->Instance->TXDR;
```

`PAR` 是**外设数据寄存器地址**，写错后 DMA 会往地址 0 搬数据。

### 坑 8：`HAL_DMA_Init()` 会清除 TCIE

`stm32h7xx_hal_dma.c:808-812`：

```c
/* Disable all the transfer interrupts */
((DMA_Stream_TypeDef *)hdma->Instance)->CR &= ~(DMA_IT_TC | DMA_IT_TE | DMA_IT_DME | DMA_IT_HT);
```

所以 `MX_SPI2_Init()` → `HAL_SPI_MspInit()` → `HAL_DMA_Init()` 之后，
**TCIE = 0**。DMA 传完不会进中断。

手写启动必须补：

```c
__HAL_DMA_ENABLE_IT(hdmarx, DMA_IT_TC);
```

> 用 `HAL_SPI_TransmitReceive_DMA()` 时 HAL 内部会调 `HAL_DMA_Start_IT()`，自动处理，无需手动。

### 坑 9：中断里传错 SPI 句柄

```c
void DMA1_Stream5_IRQHandler(void)   // 这是 SPI2_RX 的 DMA
{
  User_Spi_Dma_IRQ(&hspi6);          // ❌ hspi6 是 WS2812 的，hdmarx == NULL
  HAL_DMA_IRQHandler(&hdma_spi2_rx);
}
```

`hspi6` 只配了 `hdma_spi6_tx`（BDMA），`hdmarx` 是 NULL。
`__HAL_DMA_GET_FLAG(what_spi->hdmarx, ...)` 会解引用空指针 → 读 0x0 附近垃圾，可能 HardFault。

**修法**：传 `&hspi2`；若改用 HAL 回调，直接删掉这行用户代码。

### 坑 10：DMA 通道对应关系

| 外设 | DMA | Stream | DMAMUX Request |
|---|---|---|---|
| SPI2_RX | DMA1 | Stream5 | `DMA_REQUEST_SPI2_RX` |
| SPI2_TX | DMA1 | Stream6 | `DMA_REQUEST_SPI2_TX` |
| SPI6_TX（WS2812） | BDMA | Channel0 | `BDMA_REQUEST_SPI6_TX` |

DMAMUX 的 request 由 `HAL_DMA_Init()` 写 `DMAmuxChannel->CCR` 完成，
**手动 disable/enable DMA 不会影响它**，但如果改成不经过 `HAL_DMA_Init` 就必须自己配。

---

## 5. 中断与事件层

### 坑 11：软件 EXTI 是"上升沿"

```c
__HAL_GPIO_EXTI_GENERATE_SWIT(Awake_Task_Pin);
```

这个宏写 `EXTI->SWIER1`，触发的是**上升沿**信号。

如果引脚配置为：

```c
GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;   // ❌ 软件触发无效
```

则软件触发**完全不产生中断**，任务永远收不到通知。

**修法**：改成 `GPIO_MODE_IT_RISING`（或 `RISING_FALLING`）。

> 注意 `Awake_Task_Pin` 是纯软件唤醒信号，没有外部器件驱动，
> 所以改 `RISING` + `PULLDOWN` 不影响硬件。

### 坑 12：`imu_start_dma_flag` 从未置 1

```c
volatile uint8_t imu_start_dma_flag = 0;   // 全工程只有这一处写入
...
if (imu_start_dma_flag) { imu_cmd_spi_dma(&hspi2); }   // 恒假
```

外部中断只置 `*_update_flag`，不会启动传输 → 没有 DMA 完成 → 不唤醒任务。

**修法**：在 `Bmi088_Data_Init()` 末尾（**DMA 参数配置完成后**）置 1：

```c
void Bmi088_Data_Init(void)
{
    ...
    Spi_Dma_Init(&hspi2, gyro_dma_tx_buf, gyro_dma_rx_buf, GYRO_BUF_LENTH);
    imu_start_dma_flag = 1;   // ← 必须放在这里，不能放函数开头
}
```

放开头的话，EXIT 可能在 `Spi_Dma_Init()` 之前就触发，
此时 `PAR` 还没指向 SPI，DMA 会往地址 0 搬数据。

### 坑 13：状态机死锁

`imu_cmd_spi_dma()` 的三个分支互相排斥：

```c
if (gyro 有 DR && DMA空闲 && !accel.SPI && !temp.SPI) { ... }
if (accel 有 DR && DMA空闲 && !gyro.SPI  && !temp.SPI) { ... }
if (temp  有 DR && DMA空闲 && !gyro.SPI  && !accel.SPI) { ... }
```

只要某一路的 `SPI` 位因为 DMA 未完成而**卡住**，另外两路也全部被阻塞。
本工程实测出现过：`accel_update_flag = 3`（DR+SPI），导致陀螺也停止刷新。

**排查方法**：读三个 flag 的数值，看有没有卡在 bit1。

---

## 6. FreeRTOS 层

### 坑 14：无超时阻塞会拖死整个任务

```c
while (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != pdPASS) { }   // ❌
```

链路上任何一环断掉（SPI/中断/EXTI/DMA），INS 任务就永久停在第一行，
连带 EKF、温度控制、`IMU_TASK_READY` 事件全部停摆 —— 表面上像"整个系统卡死"。

**修法**：加超时，降级而不是死锁：

```c
if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5)) != pdPASS)
{
    return;   /* 保持上一次数据，让系统继续跑 */
}
```

> 设计原则：**初始化失败 / 外设掉线可以降级，但不能把整个系统锁死。**
> 参见 `docs/hardfault-and-stack-overflow.md` 里 `main()` 无限重试的分析。

### 中断优先级与 `FromISR`

`EXTI15_10_IRQn` / `DMA1_Stream5_IRQn` 优先级都设为 5。
调用 `vTaskNotifyGiveFromISR()` 要求优先级数值 ≥ `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`。

---

## 7. Cache 一致性（Cortex-M7）

`main.c` 里：

```c
SCB_EnableICache();
SCB_EnableDCache();      // ← D-Cache 开着
```

而工程里**没有任何 MPU 配置**，`.RAM_D1`（0x24000000）默认是 **write-back cacheable**。

**规则**：

| 方向 | 操作 | 时机 |
|---|---|---|
| CPU → DMA（TX） | `SCB_CleanDCache_by_Addr()` | **启动 DMA 之前** |
| DMA → CPU（RX） | `SCB_InvalidateDCache_by_Addr()` | **DMA 完成之后、读取之前** |

```c
/* 启动前 clean TX */
SCB_CleanDCache_by_Addr((uint8_t*)gyro_dma_tx_buf, SPI_DMA_GYRO_LENGHT);

/* 完成后 invalidate RX */
SCB_InvalidateDCache_by_Addr((uint8_t*)gyro_dma_rx_buf, SPI_DMA_GYRO_LENGHT);
```

**注意**：

1. 两个函数都要求**地址 32 字节对齐**，所以 DMA 缓冲必须 `__attribute__((aligned(32)))`
2. 长度会按 cache line（32 B）向上取整，**短缓冲区会影响到相邻内存**
3. `Invalidate` 会丢弃该行未写回的脏数据 —— 所以 CPU 不能写 rx 缓冲
4. 更彻底的做法：用 MPU 把 `.RAM_D1` 配成 `Non-cacheable`，免掉全部手工维护

> DTCM（0x20000000）不经过 D-Cache，所以任务栈无此问题。
> 但 **BDMA 无法访问 DTCM**，WS2812 的缓冲区必须放在 `.RAM_D3`。

---

## 8. BMI088 芯片协议（最容易被开源代码带偏的部分）

### 坑 15：陀螺和加速度计的 SPI 读时序**不一样**

| 传感器 | 地址 | 是否有 dummy 字节 |
|---|---|---|
| 陀螺 Gyro | 0x00（读 CHIP_ID 起） | **无** |
| 加速度 Accel | 0x12（读 XOUT_L 起） | **有 1 个 dummy** |

证据一：驱动里单寄存器读的写法不同

```c
/* 加速度：地址 | 0x80 → dummy → 数据 */
#define BMI088_accel_read_single_reg(reg, data) \
    {                                           \
        BMI088_ACCEL_NS_L();                    \
        BMI088_read_write_byte((reg) | 0x80);   \
        BMI088_read_write_byte(0x55);           /* ← dummy */ \
        (data) = BMI088_read_write_byte(0x55);  \
        BMI088_ACCEL_NS_H();                    \
    }

/* 陀螺：地址 | 0x80 → 数据（无 dummy） */
```

证据二：DMA 采集到的原始字节

```
accel_dma_rx_buf = [0]=255 [1]=0 [2]=134 [3]=0 [4]=146 [5]=0 [6]=46 [7]=21 [8]=64
```

`[1] [3] [5]` 全是 0，只有 `[2] [4] [6]` 有值 —— 典型的 dummy 错位特征。

按 `rx[7]<<8 | rx[6]` 计算 Z 轴：`0x152E = 5422` → `5422 × 0.001794 = 9.73 m/s²` ≈ 1g ✅

### 坑 16：字节布局（DMA 全双工比阻塞版多 1 字节）

DMA 是"边发边收"，`rx[0]` 是发送地址期间的回读，**不是数据**。

**陀螺（读 0x00 起，共 9 字节）**

| 下标 | 内容 |
|---|---|
| `rx[0]` | 地址回波，无效 |
| `rx[1]` | `0x00` CHIP_ID = **0x0F**（可用于自检） |
| `rx[2]` | `0x01` reserved |
| `rx[3]` / `rx[4]` | X_LSB / X_MSB |
| `rx[5]` / `rx[6]` | Y_LSB / Y_MSB |
| `rx[7]` / `rx[8]` | **Z_LSB / Z_MSB（必须 9 字节才拿得到）** |

```c
#define GYRO_BUF_LENTH        9   // ❌ 改成 8 会导致 Z 轴高字节恒为 0
#define SPI_DMA_GYRO_LENGHT   9

x = (int16_t)((rx[4] << 8) | rx[3]);
y = (int16_t)((rx[6] << 8) | rx[5]);
z = (int16_t)((rx[8] << 8) | rx[7]);
```

**加速度（读 0x12 起）**

| 下标 | 内容 |
|---|---|
| `rx[0]` | 地址回波，无效 |
| `rx[1]` | **dummy** |
| `rx[2]` / `rx[3]` | X_LSB / X_MSB |
| `rx[4]` / `rx[5]` | Y_LSB / Y_MSB |
| `rx[6]` / `rx[7]` | Z_LSB / Z_MSB |

```c
x = (int16_t)((rx[3] << 8) | rx[2]);
y = (int16_t)((rx[5] << 8) | rx[4]);
z = (int16_t)((rx[7] << 8) | rx[6]);
```

**温度（读 0x22 起 4 字节）**

```c
raw = (int16_t)((rx[2] << 3) | (rx[3] >> 5));   // rx[0]=回波, rx[1]=dummy
```

> BMI088 温度需要先写 `0x7E = 0xA8` 触发转换再读，否则读到的是旧值。

### 坑 17：数据类型必须是有符号的

```c
static uint16_t temp_acc_x;   // ❌ 负的加速度变成 65000+ 的大正数
static int16_t  temp_acc_x;   // ✅
```

陀螺、加速度都是二补码有符号数。

### 坑 18：复制粘贴笔误

```c
the_BMI088->Gyro[Axis_X] = temp_message_x * BMI088_GYRO_SEN;
the_BMI088->Gyro[Axis_X] = temp_message_y * BMI088_GYRO_SEN;   // ❌ 应为 Axis_Y
the_BMI088->Gyro[Axis_X] = temp_message_z * BMI088_GYRO_SEN;   // ❌ 应为 Axis_Z
```

结果：X 被 Z 覆盖，Y/Z 恒 0。

### 坑 19：INT 引脚极性

```c
{BMI088_INT1_IO_CTRL, BMI088_ACC_INT1_IO_ENABLE | BMI088_ACC_INT1_GPIO_PP | BMI088_ACC_INT1_GPIO_LOW, ...}
```

`GPIO_LOW` = 低电平有效 → 数据就绪时拉低 → 产生**下降沿**。
所以 MCU 侧要配 `GPIO_MODE_IT_FALLING` + `GPIO_PULLUP`。

---

## 9. 姿态解算层（仅记录，改动风险高）

### 坑 20：EKF 参数导致"看起来像零漂"

```c
IMU_QuaternionEKF_Init(10, 0.001, 10000000, 1, 0);
//                    Q1   Q2      R      λ  lpf
```

- `Q2`（零偏过程噪声）= 0.001，`R`（加速度量测噪声）= 1e7
- 零偏收敛增益 $K \approx \sqrt{Q_2 \cdot dt / R} \approx 3\times10^{-7}$
- 时间常数 ≈ $\frac{1}{K f} \approx 3000$ s（**近 50 分钟**）

后果：EKF 从单位四元数出发后，要几分钟才能对齐真实姿态。
而 `QuaternionEulerAngle` 里 `Pitch` 用 `atan2f`（±180°）、`Roll` 用 `asinf`（±90°），
如果直接换算会看到"姿态在大幅缓慢漂移"，其实是**收敛过程**。

**实测**：静止状态下 29 秒内 `INS.Roll` 从 73° 匀速走到 -167°，
而原始陀螺读数只有 ±0.02 rad/s、加速度恒定 `(-0.06, -0.27, 9.73)`。

### 姿态映射需自行确认

```c
INS.Yaw   = QEKF_INS.Yaw;
INS.Pitch = QEKF_INS.Roll;    // ← 与 EKF 的 Roll 交叉
INS.Roll  = QEKF_INS.Pitch;   // ← 与 EKF 的 Pitch 交叉
```

若为适配安装方向则合理；若为笔误，会导致看到的角度与实际轴不一致。
判断方法：`INS.Pitch` 应始终在 ±90° 内（来自 `asin`），
`INS.Roll` 可以到 ±180°（来自 `atan2`）—— 实测符合交叉映射的特征。

### 零偏改善手段（按侵入性排序）

1. **上电静止标定**：`Calibration=1`，`CaliTimes=6000`，确保标定期间板子完全不动
2. **静止检测在线跟踪（ZUPT）**：三轴 |ω| < 1.15 °/s 且 |a| ≈ 1g 时慢速更新 `GyroOffset`
3. **调整 EKF 参数**：`Q2` ↑ 加快 bias 收敛，`R` ↓ 提高加速度权重（会影响动态性能）
4. **MPU 隔离 + 温度补偿**：BMI088 零偏对温度敏感，长时间工作后会变化

---

## 10. 调试方法论（可复用）

### 10.1 用 `nm` 定界链接问题

```bash
# 谁定义了？
arm-none-eabi-nm xxx.obj | grep -i 符号名 | grep " T "
# 谁引用了？
arm-none-eabi-nm -u yyy.obj | grep -i 符号名
```

### 10.2 用寄存器快照判断 DMA 卡在哪一步

```
DMA1.S5CR    EN / TCIE / DIR / MINC
DMA1.S5NDTR  剩余传输数（不变 = 完全没启动或卡死）
DMA1.S5PAR   外设地址（应为 0x40003830 = SPI2_RXDR）
SPI2.CR1     SPE / CSTART
SPI2.CR2     TSIZE（本次传输包数）
SPI2.CFG1    TXDMAEN / RXDMAEN / DSIZE
SPI2.SR      CTSIZE / EOT / TXTF / TXP / RXP / OVR
```

判据：

| 现象 | 结论 |
|---|---|
| NDTR 不变 + EN=1 | SPI 没发 DMA 请求 → 查 TSIZE / CSTART / CFG1 |
| NDTR=0 + EOT=1 | 传输完成，查中断标志是否被清 |
| OVR=1 | RX FIFO 溢出，DMA 没及时搬走 |
| CTSIZE≠0 + EOT=1 | 传输提前结束 |

### 10.3 用原始字节反推解码偏移（最实用的一招）

不要信注释，直接读 `rx_buf` 的 9 个原始字节，观察模式：

```
[0]=255 [1]=0 [2]=134 [3]=0 [4]=146 [5]=0 [6]=46 [7]=21 [8]=64
       ^        ^          ^        ^
     全 0，且隔一个出现 → 典型的 dummy 错位
```

再用物理常识验证：静止时 Z 轴加速度应 ≈ 9.8 m/s²。

```
试 rx[2]<<8|rx[1] = 0x0086 = 134  → 0.24 m/s²   ✗
试 rx[7]<<8|rx[6] = 0x152E = 5422 → 9.73 m/s²   ✅ 锁定正确偏移
```

同样方法验证陀螺：读 `rx[1]` 应等于 CHIP_ID `0x0F`。

### 10.4 分层验证，不要跳步

```
① 阻塞式 SPI 能否读到 CHIP_ID？   → 验证 SPI 模式/引脚/片选
② DMA 能否搬完 NDTR 字节？        → 验证 DMA 配置
③ TC 中断能否进？                 → 验证 TCIE / NVIC
④ 任务能否被唤醒？                → 验证软件 EXTI / 边沿配置
⑤ 解码值是否物理合理？            → 验证字节偏移/符号
```

任何一步失败都会表现成"读不到数据"，但原因完全不同。

---

## 11. 工具链与 EmberProbe 使用坑

| 坑 | 说明 |
|---|---|
| 参数前缀 | `flash_program` 的 `probe` / `target` 参数**不要**写 `interface/`、`target/` 前缀，工具会自己加 |
| 探针被占用 | liveWatch 采样期间烧录会返回 `PROBE_BUSY`，先 `sampling stop` |
| 身份验证失败 | 芯片探测失败后烧录报 `PROBE_IDENTITY_UNVERIFIED`，需显式指定 `probeSerial` |
| 采样超时 | 长时间 liveWatch 可能 `OPENOCD_RPC_TIMEOUT`，连接会自行重置 |
| SWD 挂死 | `Error connecting DP: cannot read IDR` → **完全断电重启**（不是按复位）；仍不行则 BOOT0 拉高一次 |
| Git Bash | `Get-ChildItem` / `Select-Object` 是 PowerShell cmdlet，Git Bash 用 `find` / `ls` |
| 粘贴残留 | 命令前出现 `[200~` 是括号粘贴模式标记，`Ctrl+C` 清掉即可 |

---

## 12. 最终检查清单

上电后 IMU 仍无数据时，按此顺序排查：

```
[ ] 1. 阻塞式读 CHIP_ID 是否成功（imu_init_ok == 1）
[ ] 2. SPI2.CFG1 的 TXDMAEN / RXDMAEN 是否为 1
[ ] 3. SPI2.CR2.TSIZE 是否等于本次传输长度
[ ] 4. SPI2.CR1 的 SPE / CSTART 是否为 1
[ ] 5. DMA1.S5PAR 是否指向 0x40003830（SPI2_RXDR）
[ ] 6. DMA1.S5CR 的 EN 是否在传完后自动清零
[ ] 7. DMA1.S5NDTR 是否有变化（说明真的在搬）
[ ] 8. DMA1_Stream5_IRQHandler 是否被调用（传的句柄对不对）
[ ] 9. HAL_SPI_TxRxCpltCallback 是否执行
[ ] 10. Awake_Task_Pin 的 EXTI 是否配置为上升沿
[ ] 11. 三个 *_update_flag 是否卡在 bit1（SPI 位）
[ ] 12. INS 任务是否阻塞在 ulTaskNotifyTake
[ ] 13. RX 缓冲区是否在 DMA 后做了 InvalidateDCache
[ ] 14. 解码偏移是否用物理量（1g / CHIP_ID）验证过
[ ] 15. 数据类型是否为 int16_t
```

---

## 附：关键源码位置速查

| 内容 | 位置 |
|---|---|
| `xTaskGetHandle` 声明 / 实现条件 | `task.h:1515` / `tasks.c:2366` |
| `INCLUDE_xTaskGetHandle` 默认值 | `FreeRTOS.h:248-250` |
| `HAL_DMA_Init` 清除 TCIE | `stm32h7xx_hal_dma.c:808-812` |
| `SPI_CFG1_TXDMAEN` 位定义 | `stm32h723xx.h:18440-18445` |
| `HAL_SPI_TransmitReceive_DMA` | `stm32h7xx_hal_spi.c` |
| SPI2 引脚 / DMA 绑定 | `Core/Src/spi.c`（`HAL_SPI_MspInit`） |
| DMA1_Stream5/6 中断 | `Core/Src/stm32h7xx_it.c` |
| INT1/INT3/Awake 引脚定义 | `Core/Inc/main.h` + `Core/Src/gpio.c` |
| BMI088 寄存器地址 | `IMU/inc/BMI088reg.h` |
| 阻塞式读写的正确写法 | `IMU/src/BMI088driver.c` |
| DMA 读取实现 | `IMU/src/BMI088_Drive_DMA.c` |
| 姿态解算与欧拉角 | `IMU/src/ins_task.c` / `IMU/src/QuaternionEKF.c` |
