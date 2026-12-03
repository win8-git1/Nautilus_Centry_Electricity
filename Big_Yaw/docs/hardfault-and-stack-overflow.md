# H7_Cmake 调试问题复盘：HardFault、任务栈溢出与掉电启动失败

> 工程：`H7_cmake_demo`（STM32H723VGTx / Cortex-M7）
> 工具链：`arm-none-eabi-gcc` + CMake + Ninja
> RTOS：FreeRTOS + CMSIS-RTOS2（heap_4，动态分配）
> 日期：2026-11-08

---

## 目录

1. [问题描述](#1-问题描述)
2. [问题一：Debug 构建下一次 INS 就 HardFault](#2-问题一debug-构建下一次-ins-就-hardfault)
3. [问题二：Release 断电重上电后 USB 不识别、任务卡死](#3-问题二release-断电重上电后-usb-不识别任务卡死)
4. [顺带修掉的其他隐患](#4-顺带修掉的其他隐患)
5. [Debug 与 Release 的差异](#5-debug-与-release-的差异)
6. [底层知识专题](#6-底层知识专题)
7. [排查方法论（可复用）](#7-排查方法论可复用)
8. [最终修复清单](#8-最终修复清单)

---

## 1. 问题描述

| 构建 | 现象 |
|---|---|
| **Debug**（`-O0 -g3`） | 用调试器跑，`INS_Task` 跑完一帧直接进 `HardFault_Handler`，芯片停住 |
| **Release**（`-Os -g0`） | 用调试器跑正常；但**断电再上电后电脑识别不到虚拟串口，所有任务卡死** |

两个现象看似无关，实际是**两个独立的 bug**：

- Debug 的 HardFault = **任务栈溢出**
- Release 的掉电卡死 = **`main()` 里一个无限重试循环**

---

## 2. 问题一：Debug 构建下一次 INS 就 HardFault

### 2.1 抓现场：读 Cortex-M7 的故障寄存器

用 EmberProbe 挂上目标后读到的原始数据：

```
CFSR  = 0x00020000     → bit17 INVSTATE
HFSR  = 0x40000000     → bit30 FORCED
LR    = 0xFFFFFFE1     → EXC_RETURN
SP    = 0x2001FF74     → 主栈顶附近
SHCSR = 0x00000400     → bit10 SVCALLPENDED
PC    = 0x0801AF64     → HardFault_Handler 里的 while(1)
```

逐条解读：

| 寄存器 | 值 | 含义 |
|---|---|---|
| `CFSR` | `0x00020000` | **INVSTATE**：CPU 试图执行一条指令，但 `EPSR.T == 0`（即跳到了一个**最低位为 0 的地址**，不是合法的 Thumb 地址） |
| `HFSR` | `0x40000000` | **FORCED**：由低优先级故障升级而来，根因要看 CFSR |
| `LR` | `0xFFFFFFE1` | `EXC_RETURN`，说明故障发生在**中断/异常上下文**里，用的是 MSP，且是带 FPU 的扩展帧 |
| `SHCSR` | `0x00000400` | `MEMFAULTENA / BUSFAULTENA / USGFAULTENA` **全是 0** → 所有 UsageFault/BusFault 都被升级成 HardFault，所以一开始看不出原始故障类型 |
| `SP` | `0x2001FF74` | 贴近 DTCM 顶部（`_estack = 0x20020000`），是 MSP，符合"在 ISR 里"的判断 |

> 当时 PC 落在 `HardFault_Handler` 的 `while(1)` 里（`0x0801AF64` 就是 `bf00 nop; e7fd b.n` 那个死循环），所以**当前 PC 不是出错点**，必须去读异常压栈帧里的 PC。

### 2.2 打开独立故障上报

`HAL` 生成的 `stm32h7xx_it.c` 里，`HardFault_Handler` 只有一个 `while(1)`，什么信息都没有。后来加了：

```c
/* main.c 里，HAL_Init() 之后 */
SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk
           |  SCB_SHCSR_BUSFAULTENA_Msk
           |  SCB_SHCSR_USGFAULTENA_Msk;
```

这样 MemManage / BusFault / UsageFault 会走各自的 handler，而不是统一变成 HardFault。

同时给 4 个 fault handler 都接上了现场捕获：

```c
/* stm32h7xx_it.c */
typedef struct {
  uint32_t r0, r1, r2, r3, r12, lr, pc, psr;
} fault_frame_t;

volatile fault_frame_t g_fault;
volatile uint32_t g_fault_sp, g_fault_cfsr, g_fault_hfsr,
                  g_fault_bfar, g_fault_mmfar, g_fault_count;

static void fault_capture(void)
{
  uint32_t *sp;
  /* EXC_RETURN 的 bit2 决定异常帧压在 MSP 还是 PSP 上 */
  __asm volatile ("tst   lr, #4      \n\t"
                  "ite   eq          \n\t"
                  "mrseq %0, msp     \n\t"
                  "mrsne %0, psp     \n\t"
                  : "=r" (sp));

  g_fault.r0 = sp[0];  g_fault.r1 = sp[1];
  g_fault.r2 = sp[2];  g_fault.r3 = sp[3];
  g_fault.r12 = sp[4]; g_fault.lr = sp[5];
  g_fault.pc = sp[6];   /* ← 真正出错的那条指令 */
  g_fault.psr = sp[7];

  g_fault_cfsr  = SCB->CFSR;
  g_fault_hfsr  = SCB->HFSR;
  g_fault_bfar  = SCB->BFAR;
  g_fault_mmfar = SCB->MMFAR;
  g_fault_count++;
}
```

### 2.3 打开 FreeRTOS 栈溢出检测

```c
/* FreeRTOSConfig.h */
#define configCHECK_FOR_STACK_OVERFLOW  2
#define configUSE_MALLOC_FAILED_HOOK    1
```

并实现钩子（`freertos.c` 的 `USER CODE BEGIN Application`）：

```c
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask; (void)pcTaskName;
  taskDISABLE_INTERRUPTS();
  for (;;) { }
}
void vApplicationMallocFailedHook(void)
{
  taskDISABLE_INTERRUPTS();
  for (;;) { }
}
```

重新烧录后，芯片**立刻停在 `vApplicationStackOverflowHook`**，且：

```
exception = 14 (PendSV)
lr        = vTaskSwitchContext+0x6A
pc        = vApplicationStackOverflowHook+0x1E
stall     = tightLoop
```

`lr` 指向 `vTaskSwitchContext` 说明钩子是在 **PendSV 上下文切换**里被调用的 —— 这是 FreeRTOS 检查任务栈的标准位置。**栈溢出被实锤。**

### 2.4 定量：到底需要多少栈

工程本来就开了 `-fstack-usage`（在 `cmake/gcc-arm-none-eabi.cmake` 里），所以每个 `.c` 都会生成一个 `.su` 文件，记录**每个函数的真实栈帧大小**。

`defaultTask`（负责 `MX_USB_DEVICE_Init()`）的完整调用链：

| 层级 | 函数 | 栈帧 |
|---|---|---|
| 1 | `StartDefaultTask` | 16 B |
| 2 | `MX_USB_DEVICE_Init` | 8 B |
| 3 | `USBD_Init` | 32 B |
| 4 | `USBD_LL_Init` | 16 B |
| 5 | `HAL_PCD_Init` | 32 B |
| 6 | `HAL_PCD_MspInit` | **208 B** |
| 7 | `HAL_RCCEx_PeriphCLKConfig` | **312 B** |
| | **合计** | **624 B** |

而原来的配置是：

```c
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,      /* = 512 字节 */
  ...
};
```

**624 B > 512 B，溢出 112 字节。**

来看第 6、7 层为什么这么大 —— `usbd_conf.c`：

```c
void HAL_PCD_MspInit(PCD_HandleTypeDef* pcdHandle)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};   /* ← 大的局部结构体 */
  ...
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK) { ... }
}
```

而 `HAL_RCCEx_PeriphCLKConfig` 内部**又**声明了一个 `RCC_PeriphCLKInitTypeDef`。两层同一个大结构体，`-O0` 下各自老老实实占一份栈。

### 2.5 A/B 验证

为了确认不是"猜的"，做了对照实验：

| 实验 | defaultTask 栈 | 结果 |
|---|---|---|
| A（原始） | 128 字 = 512 B | `tightLoop` 死在 `vApplicationStackOverflowHook` |
| B（放大） | 512 字 = 2048 B | `progressing`，PC 在 `prvIdleTask` / `BMI088_read_muli_reg` 之间正常跳转，`CFSR = 0` |

**结论：128 字确实不够。**

### 2.6 为什么 Keil 里看是"够用"的

这是本次最容易踩的认知陷阱。

你在 Keil（ARMCC / ARMCLANG，`-O1`/`-O2`）里看栈用量，`defaultTask` 那条链只有几十字节。原因：

- **优化器会把 `RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};` 完全消除**
  - 字段被逐个拆成寄存器/立即数
  - 根本不在栈上出现
  - `HAL_RCCEx_PeriphCLKConfig` 的帧从 **312 B 降到几十字节**
  - `HAL_PCD_MspInit` 同理，从 **208 B 降下来**

而 GCC 在 `-O0` 下：

- 每个局部变量（哪怕只用于初始化的临时结构体）**都必须在栈上有一份**
- 保留帧指针（`r7`）
- 不做寄存器分配、不内联、不复用栈槽
- 于是同一个函数可能比优化版大 **3~5 倍**

> ⚠️ **重要结论：Keil 的栈用量图和 GCC `-O0` 构建的栈用量不可比。**
> 换工具链 / 换优化等级后，必须重新测量。

这也解释了为什么 **Release（`-Os`）不出问题** —— 帧变小了，512 B 又够用了。所以最初的现象是"Debug 崩、Release 好"，极具迷惑性。

### 2.7 栈溢出为什么表现为 INVSTATE

完整因果链：

```
HAL_RCCEx_PeriphCLKConfig 建栈帧
        ↓
SP 越过任务栈底部（pxStack）
        ↓
越界写覆盖栈底以下的内容（可能是别的任务的栈/TCB/堆管理块）
        ↓
任务被切走时，PendSV 把 r4-r11 存到已被破坏的栈上；
或者上下文恢复时，从被覆盖的位置读回错误的 PC/LR
        ↓
恢复出的 PC 最低位 = 0（不是合法 Thumb 地址）
        ↓
CPU 进入 ARM 状态 → EPSR.T = 0
        ↓
取指时检查失败 → UsageFault，CFSR.INVSTATE = 1
        ↓
USGFAULTENA = 0（默认）→ 升级为 HardFault，HFSR.FORCED = 1
        ↓
HardFault_Handler 里的 while(1) 死循环
```

所以 **"INVSTATE" 本身不是 bug，它只是"跳到了非法地址"的症状**。真正的 bug 在更深一层的栈越界。

---

## 3. 问题二：Release 断电重上电后 USB 不识别、任务卡死

### 3.1 现象

- 接着调试器（`SYSRESETREQ` 软复位）跑一切正常
- **真正断电再上电**，电脑看不到虚拟串口，LED 不亮，所有任务不存在

### 3.2 根因一：`main()` 里的无限重试

`Core/Src/main.c`：

```c
/* USER CODE BEGIN 2 */
    DWT_Init(480);
    while(BMI088_init(&hspi2, Calibration) != BMI088_NO_ERROR)
    {
        ;                      /* ← 没有次数上限，失败就永远重试 */
    }
    Can_filter_init();
    dm_02_remote_control_init();
/* USER CODE END 2 */

/* Init scheduler */
osKernelInitialize();
MX_FREERTOS_Init();
osKernelStart();
```

这段跑在**调度器启动之前**。只要 `BMI088_init()` 一直返回错误：

- `osKernelInitialize()` / `osKernelStart()` **永远不会执行**
- 于是 `MX_FREERTOS_Init()` 不创建任何任务
- 于是 `StartDefaultTask` 不执行，`MX_USB_DEVICE_Init()` 不执行
- 于是 **USB 从不初始化 → 电脑看不到虚拟串口**
- 于是 **所有任务都不存在 → "任务卡死"**

而 `Calibration = 1`，意味着每次重试都会再跑一遍 `Calibrate_MPU_Offset()`，最长可能要 10 秒才超时一次 —— 表现就是"板子像死了一样"。

### 3.3 根因二：`bmi088_gyro_init()` 里的死循环

`IMU/src/BMI088driver.c`：

```c
for (write_reg_num = 0; write_reg_num < BMI088_WRITE_GYRO_REG_NUM; write_reg_num++)
{
    BMI088_gyro_write_single_reg(..., ...);
    HAL_Delay(1);
    BMI088_gyro_read_single_reg(..., res);
    HAL_Delay(1);

    if (res != write_BMI088_gyro_reg_data_error[write_reg_num][1])
    {
        write_reg_num--;      /* ← 读回不匹配就回退重试 */
        error |= ...;
    }
}
```

两个致命问题：

1. **`write_reg_num` 是 `uint8_t`，减到 0 之后再 `--` 会下溢成 255**，然后循环 `++` 又回到 0 —— 索引 0 反复失败时**永远出不来**
2. 即使不下溢，只要某个寄存器读回值一直不对（上电时序、SPI 毛刺），就是**无限重试**

### 3.4 为什么"调试时正常、冷上电就废"

| 场景 | 芯片状态 | BMI088 状态 | 结果 |
|---|---|---|---|
| 调试器启动 | `SYSRESETREQ` 软复位，**电源一直没断** | 早已上电稳定，内部软复位完成 | `BMI088_init()` 一次成功 |
| 真正断电再上电 | POR 冷启动，代码立即开始跑 | **供电还在爬升，内部 POR 未完成** | 首次 SPI 通信失败 → 进死循环 |

这是典型的**上电时序竞态**：调试试不出来，只有真正掉电才能复现。

### 3.5 修复

```c
/* main.c */
{
    uint8_t imu_retry = 0U;

    imu_init_ok = 0U;
    while (BMI088_init(&hspi2, Calibration) != BMI088_NO_ERROR)
    {
        if (++imu_retry >= 3U)
        {
            break;                 /* 放弃 IMU，但不阻塞系统启动 */
        }
        HAL_Delay(100);
    }
    if (imu_retry < 3U)
    {
        imu_init_ok = 1U;          /* 调试时可直接观察此变量 */
    }
}
```

```c
/* BMI088driver.c */
if (res != write_BMI088_gyro_reg_data_error[write_reg_num][1])
{
    error |= write_BMI088_gyro_reg_data_error[write_reg_num][2];   /* 删掉 write_reg_num-- */
}
```

**设计原则：初始化失败可以降级，但绝不能把整个系统锁死。** 一个可选的外设（IMU）挂掉，不应该让 USB、CAN、LED 全部失效。

---

## 4. 顺带修掉的其他隐患

### 4.1 WS2812 的 DMA 发送逻辑

原来的实现：

```c
void ws2812_show_number_DMA(uint8_t red, uint8_t green, uint8_t blue)
{
     uint8_t rest_number=0;                 /* ① 局部变量，遮蔽了 .RAM_D3 里的全局 */
     ...
     while(hspi6.hdmatx->State != HAL_DMA_STATE_READY)   /* ② 无超时死等 */
     {
         aaaaa++;
     }
     SCB_CleanDCache_by_Addr((uint8_t*)ws2813_tx_buf, sizeof(ws2813_tx_buf));
     HAL_SPI_Transmit_DMA(&hspi6, ws2813_tx_buf, sizeof(ws2813_tx_buf));
     SCB_CleanDCache_by_Addr((uint8_t*)&rest_number, 100);   /* ③ 对 1 字节变量清 100 字节 */
     HAL_SPI_Transmit_DMA(&hspi6, &rest_number, 100);        /* ④ 把栈地址 + 100 交给 BDMA */
}
```

四个问题：

1. **局部 `rest_number` 遮蔽全局** → 地址落在**任务栈（DTCM）**
2. **BDMA 访问不到 DTCM** → 这次 DMA 必然失败
3. `SCB_CleanDCache_by_Addr` 要求**地址 32 字节对齐**，且长度按缓存行取整
4. **连发两次 `HAL_SPI_Transmit_DMA`**：第二次调用时 `hspi6.State` 还是 `HAL_SPI_STATE_READY`?
   不是 —— 还是 `BUSY_TX`，所以**直接返回 `HAL_BUSY`**，锁存帧根本没发出去，
   而且把 SPI 句柄状态机搞成不一致

WS2812 的时序要求是「24 字节数据 + 100 字节低电平锁存」，**必须一次连续发完**，中间不能插第二次传输。

修复后：

```c
/* 一个缓冲区搞定：24 字节数据 + 100 字节锁存 */
__attribute__ ((section(".RAM_D3"), aligned(32))) uint8_t ws2813_tx_buf[24 + 100];

void ws2812_show_number_DMA(uint8_t red, uint8_t green, uint8_t blue)
{
    uint32_t tickstart;

    /* 1) 24 字节 GRB 数据 */
    for (int i = 0; i < 8; i++) { ... }

    /* 2) 锁存区必须显式清零（.RAM_D3 是 NOLOAD，上电内容随机） */
    for (int i = 24; i < (int)sizeof(ws2813_tx_buf); i++) {
        ws2813_tx_buf[i] = 0x00;
    }

    /* 3) 等上一帧发完，带超时 */
    tickstart = HAL_GetTick();
    while (hspi6.State != HAL_SPI_STATE_READY) {
        if ((HAL_GetTick() - tickstart) > 10U) return;
    }

    /* 4) 一次 DMA 发完整帧 */
    (void)HAL_SPI_Transmit_DMA(&hspi6, ws2813_tx_buf, (uint16_t)sizeof(ws2813_tx_buf));
}
```

### 4.2 DMA 缓冲区放错了存储区

修复前实测的符号地址（`arm-none-eabi-nm`）：

| 变量 | 地址 | 存储区 | 用户外设 | 后果 |
|---|---|---|---|---|
| `package_4` | `0x200000a4` | **DTCM** | UART7 TX（DMA1） | ❌ DMA1 访问不到 DTCM |
| `rx_buf_1` | `0x20004ddc` | **DTCM** | UART5 RX（DMA1） | ❌ 遥控永远收不到 |
| `rx_buf_2` | `0x20004e00` | **DTCM** | 同上 | ❌ |
| `ws2813_tx_buf` | `0x38000000` | RAM_D3 ✅ | SPI6 TX（BDMA） | ✅ |

修复后：

```
24000000  rx_buf_1
24000040  rx_buf_2          ← .RAM_D1 (AXI SRAM)，DMA1 可访问
24000080  package_8
240000c0  package_4
240000e0  package_2
38000000  ws2813_tx_buf     ← .RAM_D3 (SRAM4)，BDMA 可访问
```

### 4.3 链接脚本里不存在的 section 名

工程里曾出现过这三种写法，全部是错的：

```c
__attribute__ ((section(".AXI_SRAM")))   /* ❌ 脚本里没有 */
__attribute__ ((section(".DTCMRAM")))    /* ❌ 脚本里没有（DTCMRAM 只是 MEMORY 区名） */
__attribute__ ((section(".+RW +ZI")))    /* ❌ Keil scatter 文件语法，GCC 完全不认 */
```

`STM32H723xG_flash.ld` 里能匹配的输入段只有：

```ld
*(.RAM_D1)  *(.RAM_D2)  *(.RAM_D3)  *(.ITCMRAM)
*(.data)    *(.bss)     *(COMMON)
```

写错的后果不是报错，而是变成 **orphan section（孤儿段）**，由链接器按启发式规则随便安放。最坏情况是 LMA（加载地址）也落在 RAM：

```
LOAD  0x001000  0x20000000  0x20000000  filesz=0x23c    ← LMA 在 RAM！
```

这会导致：

- `objcopy -O binary` 从 `0x08000000` 一路填 0 到 `0x20000000` → **文件膨胀到约 400 MB**
- `objcopy -O ihex` 直接报 `address out of range`
- 烧录工具按 bin/hex 走 → **烧录失败或超时**
- 即使烧进去了，断电后这段 RAM 也是空的（见 4.4）

### 4.4 NOLOAD 段的初值陷阱

```ld
.RAM_D1 (NOLOAD) : { *(.RAM_D1) *(.RAM_D1*) } >RAM_D1
```

`(NOLOAD)` 表示这个段**运行时存在于内存，但不从文件加载**。也就是说：

```c
/* 这段初始化代码永远不会生效！ */
__attribute__((section(".RAM_D1"))) vofa_tx_package_4_t package_4 = { .tail = {0,0,0x80,0x7f} };
```

上电后 `package_4` 里是**随机值**。

而 `main()` 里的启动代码（`startup_stm32h723xx.s`）只做两件事：

```asm
/* 把 .data 从 FLASH 拷到 RAM */
ldr r0, =_sdata
ldr r1, =_edata
ldr r2, =_sidata
b   LoopCopyDataInit

/* 把 .bss 清零 */
ldr r2, =_sbss
ldr r4, =_ebss
```

**只管 `.data` 和 `.bss`**，`.RAM_D1/.RAM_D2/.RAM_D3/.ITCMRAM` 一概不管。

所以正确做法是**代码里显式赋值**：

```c
void Start_Vofa_Task(void *argument)
{
    VOFA_Set_Tail(package_2.tail);
    VOFA_Set_Tail(package_4.tail);
    VOFA_Set_Tail(package_8.tail);
    ...
}
```

---

## 5. Debug 与 Release 的差异

### 5.1 编译选项对比

全部来自 `cmake/gcc-arm-none-eabi.cmake`：

```cmake
# 两个构建共用（完全相同）
set(TARGET_FLAGS "-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard ")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${TARGET_FLAGS}")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -fdata-sections -ffunction-sections -fstack-usage")

set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -T \"${CMAKE_SOURCE_DIR}/STM32H723xG_flash.ld\"")
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} --specs=nano.specs")
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,-Map=${CMAKE_PROJECT_NAME}.map -Wl,--gc-sections")

# 只有这两行不同
set(CMAKE_C_FLAGS_DEBUG   "-O0 -g3")
set(CMAKE_C_FLAGS_RELEASE "-Os -g0")
```

| 选项 | Debug | Release | 作用 |
|---|---|---|---|
| 优化等级 | `-O0`（不优化） | `-Os`（优化体积） | 决定**生成代码的密度** |
| 调试信息 | `-g3`（含宏定义） | `-g0`（无） | **只影响 ELF 文件，不影响烧录** |
| 其余 | 完全相同 | 完全相同 | 链接脚本、`--gc-sections`、`-fstack-usage` 都一样 |

> 注意：`-fstack-usage` 两个构建都开着，所以 `build/Debug/**/*.su` 和 `build/Release/**/*.su` 都有，
> 可以用来对比同一个函数在两种优化等级下的帧大小。

### 5.2 实测体积对比

| 指标 | Debug | Release | 倍数 |
|---|---|---|---|
| **`.elf` 文件** | 2,594,688 B (2.47 MB) | 147,720 B (144 KB) | **17.6×** |
| **`.bin`（实际烧录）** | 120,940 B | 66,064 B | **1.83×** |
| `.text`（代码） | 116,864 B | 62,012 B | 1.88× |
| `.isr_vector` | 716 B | 716 B | 1.00× |
| `.rodata`（常量） | 2,788 B | 2,808 B | **0.99×（Release 反而略大）** |
| `.data` | 552 B | 508 B | — |
| `.bss` | 40,872 B | 40,756 B | — |
| `._user_heap_stack` | 24,576 B | 24,580 B | — |
| **DWARF 合计** | **2,412,246 B (2.30 MB)** | ≈ 0 | — |
| `--print-memory-usage` FLASH | 120,612 B (11.50%) | 66,064 B (6.30%) | 1.83× |
| `--print-memory-usage` DTCMRAM | 66,000 B (50.35%) | 65,848 B (50.24%) | 1.00× |

### 5.3 第一个「大小」：ELF 文件为什么大 17 倍

几乎全部来自 **DWARF 调试信息**：

```
.debug_str           1,518,948   ← 字符串池（-g3 把整份 HAL 头文件里的符号名/宏名都收进去了）
.debug_info            276,632   ← 类型、变量、函数的 DIE 树
.debug_macro           260,490   ← -g3 独有：所有 #define 的宏定义
.debug_line            241,208   ← 地址 ↔ 源码行号映射
.debug_frame            49,512
.debug_abbrev           38,505
.debug_aranges          11,792
.debug_rnglists          8,831
.debug_loc               5,897
.debug_ranges              128
.debug_line_str            303
────────────────────────────────
合计                 2,412,246   ≈ ELF 的 93%
```

**关键点：`.debug_*` 段没有 `ALLOC` 属性，不属于任何 `PT_LOAD` 段，
烧录工具（OpenOCD `flash write_image` / `objcopy -O binary`）根本不会把它们写进 Flash。**

所以：

- `2.59 MB` 的 Debug ELF，实际烧进去只有 `120 KB`
- `--print-memory-usage` 报的 FLASH 用量**不包含**调试信息

> 顺带：`-g3` 比 `-g` 多出 `.debug_macro`（260 KB）。如果只是想看变量、展开结构体，
> 用 `-g` 就够了；`-g3` 主要价值是能在调试器里展开宏。

### 5.4 第二个「大小」：代码为什么大 1.83 倍

这部分是 `-O0` 与 `-Os` 的差别，是**真正占 Flash 的部分**。

`-O0` 的代码生成特征：

| 特征 | `-O0` | `-Os` |
|---|---|---|
| 函数内联 | 完全不内联，每次调用都真的 `bl` | 小函数全部内联 |
| 寄存器分配 | 每个中间结果都写回栈，用之前再读出来 | 尽量留在寄存器 |
| 帧指针 | 强制保留 `push {r7,lr}` + `add r7,sp,#0` | 可以省略 |
| 常量折叠 | 不做 | 大量做 |
| 死代码消除 | 只靠 `--gc-sections` 按段回收 | 优化器 + 链接器双重清理 |
| 循环 | 每次条件重新计算 | 强度削弱、必要时展开 |
| 位操作 | 一条 C 语句对应一串 load/and/orr/store | 合并成单条 `bfi`/`ubfx`/`sbfx` 等 |
| 结构体初始化 | `T x = {0};` 在栈上实际 memset 一份 | 成员被拆成寄存器/立即数，**结构体整个消失** |

本工程最典型的例子：

```c
void HAL_PCD_MspInit(PCD_HandleTypeDef* pcdHandle)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};   /* ← 这一行 */
  ...
  HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct);
}
```

| 函数 | Debug（`-O0`）栈帧 | Release（`-Os`）栈帧 |
|---|---|---|
| `HAL_PCD_MspInit` | **208 B** | 几十字节 |
| `HAL_RCCEx_PeriphCLKConfig` | **312 B** | 几十字节 |

**同一个工程、同一份源码，Debug 能跑飞而 Release 正常 —— 不是「优化把 bug 治好了」，
而是优化后栈用量变小，恰好躲过了溢出。**

> ⚠️ 这是嵌入式里最危险的一类「假修复」：以为改了代码好了，其实只是换了个构建配置。
> 判断方法：把栈溢出检测（`configCHECK_FOR_STACK_OVERFLOW=2`）打开，两个构建都跑一遍。

### 5.5 一个反例：`.rodata` 反而 Release 更大

| | Debug | Release |
|---|---|---|
| `.rodata` | 2,788 B | **2,808 B** |

原因：`-Os` 会权衡「现场算」和「查表」，某些常量运算做成表反而更省指令，表就进了 `.rodata`。

**所以「优化一定让每一段都变小」是错的。** 优化的是**总体积/总指令数**，不是每一段。

### 5.6 除了体积，还有这些行为差异

| 维度 | Debug | Release | 影响 |
|---|---|---|---|
| **栈用量** | 大（3~10×） | 小 | 本次 HardFault 的**直接原因** |
| **执行速度** | 慢（可能 5~20×） | 快 | 控制环 PID、DWT 计时要注意 |
| **变量可见性** | 全部可看、可改 | 被优化掉后显示 `<optimized out>` | 断点调试体验 |
| **时序** | 慢，可能**掩盖**竞态 | 快，可能**暴露**竞态 | SPI/上电时序类 bug |
| **单步执行** | 行号准确，逐行执行 | 语句被合并，跳来跳去 | — |
| **`volatile` 缺失** | 往往还能跑 | 可能被优化成常量 | 必须正确使用 `volatile` |
| **未初始化变量** | 栈上是上一轮的残留 | 可能被优化掉或复用 | 行为不一致 |
| **非对齐 / 除零** | 行为一致 | 行为一致 | 由硬件 `CCR` 决定，与优化无关 |

> **最重要的一条：Debug 能跑不代表没问题，Release 能跑也不代表没问题。**
> 本次两个 bug 分别在不同构建下才暴露：
> - 栈溢出 → 只有 **Debug** 爆（栈大）
> - BMI088 无限重试 → 两个构建代码一样，但只有 **冷上电** 才复现（时序）

### 5.7 提交前的检查清单

```
□ Debug 构建跑一遍          —— 覆盖栈用量、时序宽松场景
□ Release 构建跑一遍        —— 覆盖时序紧张、优化后行为
□ 断电冷启动跑一遍          —— 覆盖上电时序、NOLOAD 段、初始化顺序
□ 看 --print-memory-usage   —— Flash/RAM 百分比留余量
□ uxTaskGetStackHighWaterMark —— 确认每个任务余量 > 30%
□ configCHECK_FOR_STACK_OVERFLOW = 2 —— 调试阶段常开
```

### 5.8 想让 Release 也能调试？

可以，只要把 `-g0` 改成 `-g`：

```cmake
# 优化 + 调试信息
# 体积只增加 ELF 文件（不会烧进 Flash），代码密度不变
set(CMAKE_C_FLAGS_RELEASE "-Os -g3 -gdwarf-4")
```

- `-g3` 让变量、结构体成员都能展开
- `-gdwarf-4` 是为了兼容只支持 DWARF ≤ 4 的调试器（GCC 11+ 默认输出 DWARF 5）
- 注意：**栈用量依然按 `-Os` 算**，不会因为加了 `-g` 就变大

---

## 6. 底层知识专题

### 6.1 STM32H7 的存储系统：谁能访问谁

STM32H7 的 RAM 不是一个平坦的地址空间，而是分挂在不同的总线和电源域上。

```
                ┌──────────────────────────────┐
                │        Cortex-M7 内核         │
                │  I-Bus   D-Bus   S-Bus        │
                └───┬───────┬───────┬───────────┘
                    │       │       │
             ┌──────▼──┐ ┌──▼────┐  │
             │ ITCM 64K│ │DTCM128K│ │  ← 只有 CPU 能直接访问
             │0x00000000│ │0x20000000│
             └─────────┘ └───────┘  │
                                    │
        ┌───────────────────────────▼────────────────────────┐
        │              AXI / AHB 总线矩阵                     │
        └──┬────────────┬──────────────┬──────────────┬──────┘
           │            │              │              │
     ┌─────▼─────┐ ┌────▼─────┐  ┌─────▼─────┐  ┌─────▼─────┐
     │ AXI SRAM  │ │ SRAM1/2/3│  │  SRAM4    │  │  外设/Flash│
     │ 320K      │ │ 32K (D2) │  │ 16K (D3)  │  │            │
     │ 0x24000000│ │0x30000000│  │0x38000000 │  │            │
     └───────────┘ └──────────┘  └───────────┘  └────────────┘
           ▲            ▲              ▲               ▲
        DMA1/DMA2    DMA1/DMA2      **BDMA**      DMA1/DMA2/BDMA
                                    只能到 D3
```

| 存储区 | 地址 | 大小 | DSP/CPU | DMA1/DMA2 | BDMA |
|---|---|---|---|---|---|
| ITCM | `0x00000000` | 64 KB | ✅ | ❌ | ❌ |
| **DTCM** | `0x20000000` | 128 KB | ✅（零等待） | **❌** | **❌** |
| AXI SRAM（RAM_D1） | `0x24000000` | 320 KB | ✅ | ✅ | ❌ |
| SRAM1/2/3（D2） | `0x30000000` | 32 KB | ✅ | ✅ | ❌ |
| SRAM4（D3） | `0x38000000` | 16 KB | ✅ | ❌ | **✅ 唯一** |

**关键结论：**

- **DMA1 / DMA2 访问不到 DTCM。** DTCM 只挂在 CPU 的 D-bus 上，不经过 AXI/AHB 矩阵。
- **BDMA 挂在 D3 域，只能访问 SRAM4（以及 D3 外设）。** SPI6 用 BDMA，所以它的缓冲必须在 SRAM4。
- MDMA（H7 特有）可以访问 TCM，但本工程没用。
- Debugger 可以通过调试接口访问 DTCM（所以 GDB/OpenOCD 读写 DTCM 没问题，这是另一条通路）。

**因此本工程的分配是：**

| 用途 | 段 | 存储区 | 原因 |
|---|---|---|---|
| UART5 RX（遥控）、UART7 TX（VOFA） | `.RAM_D1` | AXI SRAM | DMA1 可访问 |
| SPI6 TX（WS2812） | `.RAM_D3` | SRAM4 | BDMA 唯一可访问区 |
| 普通变量、栈、FreeRTOS 堆 | `.data/.bss` | DTCM | CPU 零等待，最快 |
| USB 缓冲 | `.bss` | DTCM | 因为 `dma_enable = DISABLE`（从机模式），USB 不用 DMA |

### 6.2 缓存与 DMA 一致性

Cortex-M7 有 L1 I-Cache 和 D-Cache，默认关闭。

本工程 `main.c` 只开了 I-Cache：

```c
SCB_EnableICache();     /* 只开了指令缓存 */
/* SCB_EnableDCache();  ← 没开 */
```

所以代码里那些 `SCB_CleanDCache_by_Addr()` 目前**全是空操作**。但一旦开启 D-Cache，就必须认真处理：

| 方向 | 需要做的事 |
|---|---|
| CPU 写 → DMA 读（发送） | DMA 启动前 `SCB_CleanDCache_by_Addr()`，把脏行写回内存 |
| DMA 写 → CPU 读（接收） | CPU 读之前 `SCB_InvalidateDCache_by_Addr()`，丢掉过期缓存行 |

**对齐要求（很容易踩）：**

- 地址必须 **32 字节对齐**（一个 cache line）
- 长度必须按 32 字节向上取整

否则清理/失效的地址范围不对，可能漏掉真正的数据行，也可能误伤相邻变量。

### 6.3 Cortex-M7 的异常模型

#### 向量表

| 偏移 | 内容 |
|---|---|
| `0x000` | 初始 MSP 值（本工程 `0x20020000`） |
| `0x004` | `Reset_Handler` |
| `0x008` | `NMI_Handler` |
| `0x00C` | `HardFault_Handler` |
| `0x010` | `MemManage_Handler` |
| `0x014` | `BusFault_Handler` |
| `0x018` | `UsageFault_Handler` |
| `0x02C` | `SVC_Handler` |
| `0x038` | `PendSV_Handler` |
| `0x03C` | `SysTick_Handler` |

所有函数指针（包括向量表项）的**最低位必须是 1**，表示 Thumb 状态。`0x0801af61` = `0x0801af60 | 1`，指向 `HardFault_Handler`。

#### `SHCSR` 与故障升级

```c
SCB->SHCSR  (0xE000ED24)
  bit16 MEMFAULTENA   ← 默认 0
  bit17 BUSFAULTENA   ← 默认 0
  bit18 USGFAULTENA   ← 默认 0
```

复位后这三个位全是 0，意味着 **MemManage / BusFault / UsageFault 全部被"静默升级"成 HardFault**。

这就是为什么最初只能看到 `HFSR.FORCED = 1`、看不到具体故障类型。**调试时第一件事就是打开它们。**

> ⚠️ 注意：打开之后，如果某个 fault handler 里忘了清标志位，会反复进入。

#### 异常压栈帧

发生异常时，硬件自动把 8 个字压栈：

```
SP+0x00  R0
SP+0x04  R1
SP+0x08  R2
SP+0x0C  R3
SP+0x10  R12
SP+0x14  LR
SP+0x18  PC      ← 出错的那条指令
SP+0x1C  xPSR
```

如果开了 FPU 且被中断的代码用了浮点，还会多压 18 个字（S0-S15 + FPSCR），共 **26 字 = 104 字节**。这就是"扩展帧"。

前 8 个字的位置不变，所以**无论哪种帧，`SP+0x18` 永远是被中断的 PC**。

#### `EXC_RETURN`

异常返回地址不放在普通内存里，而是放在 `LR` 里，格式：

| 位 | 含义 |
|---|---|
| `bit4` | **0 = 扩展帧（含 FPU），1 = 基本帧** |
| `bit3` | 0 = MSP，1 = PSP |
| `bit2` | 0 = Handler 模式，1 = Thread 模式 |

常见值：

| 值 | 含义 |
|---|---|
| `0xFFFFFFF1` | Handler / MSP / 无 FPU |
| `0xFFFFFFF9` | Thread / MSP / 无 FPU |
| `0xFFFFFFFD` | Thread / PSP / 无 FPU |
| `0xFFFFFFE1` | **Handler / MSP / 有 FPU** ← 本次故障就是这个 |
| `0xFFFFFFE9` | Thread / MSP / 有 FPU |
| `0xFFFFFFED` | Thread / PSP / 有 FPU |

本次 `LR = 0xFFFFFFE1` 说明：**故障发生在中断/异常上下文里，用的是主栈 MSP，且带 FPU 扩展帧**。

#### `CFSR` 位定义速查

`SCB->CFSR (0xE000ED28)`

| 位 | 名称 | 含义 |
|---|---|---|
| 0 | `IACCVIOL` | 取指访问违规 |
| 1 | `DACCVIOL` | 数据访问违规 |
| 3 | `MUNSTKERR` | 出栈失败（MemManage） |
| 4 | `MSTKERR` | 入栈失败（MemManage） |
| 7 | `MMARVALID` | MMFAR 有效 |
| 8 | `IBUSERR` | 取指总线错误 |
| 9 | `PRECISERR` | 精确总线错误（BFAR 有效） |
| 10 | `IMPRECISERR` | 非精确总线错误（写缓冲导致，难定位） |
| 11/12 | `UNSTKERR/STKERR` | 异常出入栈总线错误 |
| 15 | `BFARVALID` | BFAR 有效 |
| 16 | `UNDEFINSTR` | 未定义指令 |
| **17** | **`INVSTATE`** | **非法 EPSR 状态（`EPSR.T == 0`）** ← 本次 |
| 18 | `INVPC` | 非法 PC（如异常返回时 EXC_RETURN 不合法） |
| 19 | `NOCP` | 协处理器未使能（常见：FPU 没开就用浮点） |
| 24 | `UNALIGNED` | 非对齐访问（需 `CCR.UNALIGN_TRP = 1` 才报） |
| 25 | `DIVBYZERO` | 除零（需 `CCR.DIV_0_TRP = 1` 才报） |

#### `INVSTATE` 的典型成因

1. **函数指针为 `NULL`** → `BLX` 到 `0x00000000`，bit0 = 0
2. **函数指针丢了 Thumb 位**（例如从 Flash 里读回来的裸地址没 `| 1`）
3. **返回地址 / 栈帧被破坏**（栈溢出、野指针写穿）← 本次
4. **C++ 虚表指针被踩坏**
5. **中断向量表项错误**

本工程的 `HAL_SPI_IRQHandler` 里有一处**没有 NULL 检查**的函数指针调用：

```c
hspi->TxISR(hspi);      /* HAL_SPI_Transmit_DMA 里被置为 NULL */
hspi->RxISR(hspi);
```

如果哪天 SPI 的 `TXP/DXP/RXP` 中断被意外使能，而 `TxISR` 还是 NULL，就会直接跳到 `0x00000000` → INVSTATE。

### 6.4 FreeRTOS 在多任务下的栈

#### 双栈架构

Cortex-M 有**两个栈指针**：

| 栈指针 | 谁在用 | 本工程 |
|---|---|---|
| **MSP**（主栈） | 复位后默认、所有中断/异常 | `_estack = 0x20020000`，16 KB |
| **PSP**（进程栈） | FreeRTOS 任务 | 每个任务从堆里 `pvPortMalloc` 分配 |

#### 调度器的启动

```
main()
 └ osKernelStart()
    └ vTaskStartScheduler()
       └ 创建 idle task / timer task
       └ prvPortStartFirstTask()
          ├ 设 MSP（从向量表第 0 项读）
          ├ 设 PSP = 第一个任务栈顶
          └ svc 0                    ← 触发 SVC 异常
             └ SVC_Handler (vPortSVCHandler)
                └ 从中断返回 → Thread 模式 + PSP → 第一个任务开始跑
```

所以本次抓到的 `SHCSR.SVCALLPENDED = 1` 说明：**SVC 已经 pending，但还没来得及执行**，就被更高优先级的异常打断了。

#### 上下文切换（PendSV）

`SysTick` 每 1 ms 触发一次 `xTaskIncrementTick()`，需要切换时置位 PendSV。`PendSV_Handler` 做：

1. `mrs r0, psp` —— 拿到当前任务的栈顶
2. 检查 `EXC_RETURN` 的 `bit4`：如果用了 FPU，额外保存 `s16-s31`
3. 保存 `r4-r11` 到任务栈
4. 把新的栈顶写回 `pxCurrentTCB`
5. 选下一个任务
6. 从新任务的栈恢复 `r4-r11`，更新 PSP
7. 异常返回

`r0-r3/r12/lr/pc/xpsr` 是硬件自动压的，`r4-r11` 是软件压的。

#### 栈溢出检测原理

`configCHECK_FOR_STACK_OVERFLOW`

| 值 | 原理 |
|---|---|
| `0` | 不检查 |
| `1` | 检查切换时 SP 是否越出 `[pxStack, pxEndOfStack]` |
| `2` | 上面 + **创建任务时把整个栈填成 `0xA5`，切换时检查栈底最后 20 字节还是不是 `0xA5`** |

方法 2 最灵敏，能检测到"越界但 SP 又回来了"的情况。**建议调试阶段常开。**

`uxTaskGetStackHighWaterMark(NULL)` 返回当前任务**历史最小剩余量（单位：字）**，可以用来评估余量：

```c
volatile UBaseType_t hw = uxTaskGetStackHighWaterMark(NULL);
/* hw 接近 0 就是快溢出了 */
```

### 6.5 AAPCS 与栈帧：为什么 `-O0` 这么吃栈

ARM 的 AAPCS 调用约定：

- `r0-r3` 传参，多余的参数压栈
- `r4-r11` 由**被调用者保存**（callee-saved）
- 栈必须 **8 字节对齐**（`-mfloat-abi=hard` 下更严格）

`-O0` 的代码生成特点：

1. **每个局部变量都在栈上有独立槽位**
   即使是个只用来初始化的临时结构体，也照样分配
2. **保留帧指针**（`push {r7,lr}; add r7, sp, #0`）
3. **不做寄存器分配**：每条语句的中间结果都先写回栈，再读出来
4. **不内联**：每层调用都真建一个帧
5. **不复用栈槽**：不同作用域的变量各占一份

对比 `-O2/-Os`：

1. 小的结构体成员被拆成寄存器
2. 只为"真正活着的变量"分配寄存器
3. 小函数全部内联
4. 栈帧可以缩到几乎为 0

**所以同一个函数，`-O0` 的帧可能是 `-Os` 的 5~10 倍。**

> 这也解释了为什么 Keil 里看是够的 —— ARMCC 默认 `-O1` 以上，`RCC_PeriphCLKInitTypeDef` 早就被优化没了。

### 6.6 链接脚本：MEMORY / SECTIONS / VMA / LMA

```ld
MEMORY
{
  DTCMRAM (xrw) : ORIGIN = 0x20000000, LENGTH = 128K
  RAM_D1  (xrw) : ORIGIN = 0x24000000, LENGTH = 320K
  FLASH   (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K
}

SECTIONS
{
  .data :
  {
    _sdata = .;
    *(.data) *(.data*)
    _edata = .;
  } >DTCMRAM AT> FLASH
}
```

- **VMA（Virtual Memory Address）**：运行时地址 → `>DTCMRAM`
- **LMA（Load Memory Address）**：烧录时存放地址 → `AT> FLASH`

`.data` 的初值存在 Flash（LMA），启动时由 `Reset_Handler` 拷到 RAM（VMA）。

**启动流程：**

```
Reset_Handler
 ├ ldr sp, =_estack          设栈指针
 ├ bl ExitRun0Mode           电源配置
 ├ bl SystemInit             时钟 + 使能 FPU (CPACR)
 ├ 拷贝 _sidata → _sdata.._edata    （.data 初值）
 ├ 清零 _sbss.._ebss                （.bss）
 ├ bl __libc_init_array       C++ 静态构造
 └ bl main
```

**只有 `.data` 和 `.bss` 会被处理。** `.RAM_D1/.RAM_D2/.RAM_D3/.ITCMRAM` 是 `(NOLOAD)`，启动代码完全不碰。

**Orphan section（孤儿段）**

如果代码里写了 `__attribute__((section(".xxx")))`，而链接脚本里没有 `*(.xxx)`：

- 不报错
- 链接器按启发式规则**自动找地方塞**
- 可能塞进 FLASH，也可能塞进 RAM，LMA 也可能不对
- 极端情况下 `objcopy -O binary` 会生成 400 MB 的文件

**规则：自定义 section 名必须先加进链接脚本。**

---

## 7. 排查方法论（可复用）

### 7.1 出问题时的第一反应

| 优先级 | 动作 | 目的 |
|---|---|---|
| 1 | 停在一个死循环里（`HardFault_Handler` / 栈溢出钩子） | 确认是"真的挂了"还是"只是没输出" |
| 2 | 读 `CFSR` / `HFSR` / `IPSR` | 判断故障类型 |
| 3 | 读异常压栈帧的 PC（`SP+0x18`） | 定位出错指令 |
| 4 | 打开 `MEMFAULTENA/BUSFAULTENA/USGFAULTENA` | 下次能直接看出类型 |

### 7.2 常用命令

```bash
# 读故障状态（OpenOCD 阻塞式）
openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg \
  -c "adapter speed 1000" \
  -c "init" -c "halt" \
  -c "reg pc" -c "reg ipsr" \
  -c "mdw 0xE000ED28 1"      # CFSR
  -c "mdw 0xE000ED2C 1"      # HFSR
  -c "mdw 0xE000ED24 1"      # SHCSR
  -c "exit"

# 看某个变量落在哪个存储区
arm-none-eabi-nm -S build/Debug/H7_Cmake.elf | grep -iE "package_|rx_buf_"

# 看所有段的 VMA / LMA / 属性（找 orphan section）
arm-none-eabi-objdump -h build/Debug/H7_Cmake.elf

# 看 LOAD 段（找 LMA 在 RAM 的异常段）
arm-none-eabi-readelf -l build/Debug/H7_Cmake.elf

# 看栈用量（每个函数一行）
cat build/Debug/**/*.su

# 反汇编某个地址，确认是不是死在死循环里
arm-none-eabi-objdump -d build/Debug/H7_Cmake.elf \
  --start-address=0x0801AF50 --stop-address=0x0801AF80
```

### 7.3 栈用量测量的三种方法

| 方法 | 精度 | 适用 |
|---|---|---|
| **`.su` 文件**（`-fstack-usage`） | 每个函数的静态帧，需手工累加调用链 | 编译期就能看，不用上板 |
| **`uxTaskGetStackHighWaterMark()`** | 运行期实测历史最小余量 | 最真实，推荐 |
| **栈填充字**（`0xAAAAAAAA` 预填，事后数没被覆盖的） | 运行期实测最大用量 | 需要额外代码 |

**注意**：`.su` 给的是**单个函数**的帧，必须沿着真实调用链累加。本次就是靠这个发现 `HAL_PCD_MspInit(208) → HAL_RCCEx_PeriphCLKConfig(312)` 这条深链。

### 7.4 不要做的事

- ❌ 用 Keil 的栈用量数字去配 GCC 的工程
- ❌ 只信 `-O0` 或只信 `-Os`，两个配置都要测
- ❌ 把 DMA 缓冲放 DTCM
- ❌ 把栈地址交给 DMA
- ❌ 在 `main()` 里写没有次数上限的 `while` 重试
- ❌ 用链接脚本里不存在的 section 名
- ❌ 在 `(NOLOAD)` 段里指望静态初值

---

## 8. 最终修复清单

### 8.1 代码改动

| 文件 | 改动 |
|---|---|
| `Core/Src/main.c` | BMI088 初始化改为**限次重试（3 次 × 100 ms）**，失败也继续启动；新增 `imu_init_ok` 标志；打开 `MEMFAULTENA/BUSFAULTENA/USGFAULTENA` |
| `Core/Src/stm32h7xx_it.c` | 新增 `fault_capture()`，4 个 fault handler 都把现场存进 `g_fault*` |
| `Core/Src/freertos.c` | 任务栈按实测值重新分配；实现 `vApplicationStackOverflowHook` / `vApplicationMallocFailedHook` |
| `Core/Inc/FreeRTOSConfig.h` | `configCHECK_FOR_STACK_OVERFLOW=2`、`configUSE_MALLOC_FAILED_HOOK=1`、`configTOTAL_HEAP_SIZE` 15360 → 24576 |
| `IMU/src/BMI088driver.c` | 删掉 `write_reg_num--` 的无限重试；修正错误表索引 |
| `user_application/src/ws2812.c` | 124 字节单缓冲一次 DMA（数据 + 锁存）；去掉遮蔽的局部 `rest_number`；死等加超时；改用 `hspi6.State` |
| `user_application/src/VOFA_VMC.c` | `package_*` 移到 `.RAM_D1` + `aligned(32)`；启动时显式写帧尾 |
| `user_application/src/dm_02_rc_control.c` | `rx_buf_1/2` 移到 `.RAM_D1` |

### 8.2 任务栈最终配置

| 任务 | 原值 | 现值 | 实测峰值 | 余量 |
|---|---|---|---|---|
| `defaultTask` | 512 B | **2048 B** | 624 B | 3.3× |
| `INS_Task` | 2048 B | 2048 B | ~250 B | 8× |
| `Led_Task` | 512 B | **1024 B** | ~104 B | 10× |
| `Send_Curr_Task` | 512 B | **1024 B** | — | — |
| `Vofa_Task` | 512 B | **1024 B** | ~184 B | 5.5× |
| FreeRTOS 堆 | 15360 B | 24576 B | 实际 ~8.7 KB | 2.8× |

### 8.3 内存占用

| 区域 | Debug | Release | 容量 |
|---|---|---|---|
| DTCMRAM | 66 000 B (50.35%) | 65 848 B (50.24%) | 128 KB |
| RAM_D1 | 236 B | 228 B | 320 KB |
| RAM_D3 | 124 B | 124 B | 16 KB |
| FLASH | 120 612 B (11.50%) | 66 064 B (6.30%) | 1 MB |

### 8.4 验证结果

**Debug 构建烧录后实测：**

```
CFSR  = 0x00000000
HFSR  = 0x00000000
SHCSR = 0x00070000        （三个 fault 已独立使能，无挂起）
exception = 0 (Thread)
stall verdict = "progressing"
采样 PC: prvIdleTask → prvCheckTasksWaitingTermination → ...
```

对比修复前：`tightLoop`（死在 `vApplicationStackOverflowHook`）→ 现在 `progressing`（正常调度）。

**断电重上电：USB 虚拟串口正常识别，任务正常运行。**

---

## 附录：故障寄存器地址速查

| 寄存器 | 地址 | 说明 |
|---|---|---|
| `ICSR` | `0xE000ED04` | 中断控制与状态，`VECTACTIVE[8:0]` = 当前异常号 |
| `SHCSR` | `0xE000ED24` | 系统 handler 控制与状态 |
| `CFSR` | `0xE000ED28` | 可配置故障状态（MemManage/BusFault/UsageFault） |
| `HFSR` | `0xE000ED2C` | HardFault 状态 |
| `MMFAR` | `0xE000ED34` | MemManage 故障地址 |
| `BFAR` | `0xE000ED38` | BusFault 故障地址 |
| `VTOR` | `0xE000ED08` | 向量表偏移 |
| `CCR` | `0xE000ED14` | 配置控制（`UNALIGN_TRP` bit3、`DIV_0_TRP` bit4） |
| `CPACR` | `0xE000ED88` | 协处理器访问控制（FPU 使能） |

**ICSR 里的常见 VECTACTIVE：**

| 值 | 异常 |
|---|---|
| 0 | Thread 模式（正常跑任务） |
| 2 | NMI |
| 3 | HardFault |
| 4 | MemManage |
| 5 | BusFault |
| 6 | UsageFault |
| 11 | SVCall |
| 14 | PendSV |
| 15 | SysTick |
| ≥16 | 外部中断（IRQn = 值 - 16） |
