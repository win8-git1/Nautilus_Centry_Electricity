# DM-IMU-L1 · 485 驱动说明（状态机 + 变量）

> 工程：`Small_Yaw`（STM32H723 / FreeRTOS）
> 驱动：`user_bsp_driver/src/DM_IMU_driver.c`（帧编解码 / 收发 / 队列）
> 应用：`user_app/src/DM_imu_485.c`（接收重组 / 状态机 / 数据搬运）
>
> 目标固件：**2.1.0.0 及以上**（RS485 带标准 CRC8）。老固件的"应答沿用请求 CRC"兼容分支已移除。

---

## 1. 一张图看完数据通路

```
                        ┌──────────── 中断上下文 ────────────┐
模块 ──4Mbps──> USART2+DMA(循环) ──IDLE──> HAL_UARTEx_RxEventCallback
                                              │  取增量字节 + D-Cache 失效
                                              ▼
                                        dm_imu_feed()        逐字节找 0xA5、攒够 24 字节
                                              ▼
                                     DM_Rx_Frame_Check()     帧头/帧尾/地址/CRC + 分发
                                       ├─ 主动上报(0x80/0x81) → dm_imu_push_frame() → 队列
                                       └─ 命令应答(0x0C)      → cmd_frame + txn.s_cmd_done
                        └────────────────────────────────────┘

                        ┌──────────── 任务上下文（1 ms）────────────┐
DM_IMU_Task()
  ├─ dm_imu_copy_data()   队列 → INS_DM（accel / gyro / Roll,Pitch,Yaw / q）
  └─ 状态机：等应答 / 超时重试 / 阶段转移
                        └──────────────────────────────────────────┘
```

**中断只做"拆帧 + 入队 + 记时间"，任务只做"取队列 + 状态机"。** 中断侧状态全在 `s_rx`，任务侧状态全在 `s_task`，两者只通过 `volatile` 字段和 FreeRTOS 队列交互。

---

## 2. 状态机

### 2.1 阶段表

| 阶段 | 性质 | 干什么 | 离开条件 |
|---|---|---|---|
| `DM_IMU_PHASE_OFF` | 停止 | 什么都不做 | 只有人为切换 |
| `DM_IMU_PHASE_PRE_STOP` | 过渡 | 把可能正在上报的设备停掉（发 RID6 写 0） | 见 §2.3 |
| `DM_IMU_PHASE_READ_BAUD` | 配置 | 发 **RID 7 读**（读波特率索引） | 收到 ACK=0 |
| `DM_IMU_PHASE_READ_INTERVAL` | 配置 | 发 **RID 8 读**（读上报间隔） | 收到应答 |
| `DM_IMU_PHASE_WRITE_INTERVAL` | 配置 | 发 **RID 8 写 1**（间隔改成 1 ms） | 收到应答（成功失败都往下走） |
| `DM_IMU_PHASE_ENABLE_ACTIVE` | 配置 | 发 **RID 6 写 1**（打开主动上报） | 见 §2.4 |
| `DM_IMU_PHASE_RUN_ACTIVE` | **稳态** | 只收不发，数据从队列出 | 掉线（>500 ms 没数据）→ PRE_STOP |
| `DM_IMU_PHASE_FAIL` | 故障 | 等待 1 s 后从 READ_BAUD 重来 | `now - step_ms > 1000 ms` |

> `READ_*` / `WRITE_INTERVAL` / `ENABLE_ACTIVE` 这四个阶段走的是 `default:` 分支：每次进入先 `dm_imu_send_step()` 发命令，然后等应答。

### 2.2 状态转移图

```
                    ┌─────────────────────────────────────────┐
                    │                                         │
                    ▼                                         │
  上电 ──────> PRE_STOP ──(停住了/本来没发)──> READ_BAUD       │
                    │                            │            │
                    │                            ▼            │
                    │                     READ_INTERVAL       │
                    │                       │        │        │
                    │              间隔已 1ms│        │要改    │
                    │                       │        ▼        │
                    │                       │  WRITE_INTERVAL │
                    │                       ▼        │        │
                    │                  ENABLE_ACTIVE ◄─┘       │
                    │                       │                 │
                    │            写 1 成功   │  写 1 失败       │
                    │                       ▼                 │
                    │                  RUN_ACTIVE ──掉线───────┤
                    │                       │                 │
                    │                       └────(稳态)        │
                    │                                         │
                    └──(重试 3 次仍失败)──> FAIL ──1s──────────┘
```

### 2.3 PRE_STOP 的三条出口

进入时（`prestop_armed == 0`）先做快照 + 武装：

```c
s_task.frames0 = s_rx.frames;      // 帧计数快照
s_task.stop0   = s_rx.stop_sent;   // 关停帧计数快照
s_rx.active_rx = 1;                // 打开上报解析，才看得见设备
s_rx.stop_armed = 1;               // 下一个组末(0x81)立刻发 RID6 写 0
s_task.step_ms = now;
```

之后每 1 ms 检查（按顺序）：

| # | 条件 | 含义 | 去向 |
|---|---|---|---|
| 1 | `s_rx.stop_sent != s_task.stop0` 且 `now - s_rx.last_group_ms ≥ 5 ms` | 关停帧已发出，且之后 5 ms 没有再出组 | **设备已停** → READ_BAUD |
| 2 | `s_rx.frames == s_task.frames0` 且 `now - s_task.step_ms ≥ 5 ms` | 5 ms 内一帧都没收到 | **本来就没在上报**（新固件默认关闭）→ READ_BAUD |
| 3 | `now - step_ms > 100 ms` | 一直在发但关不掉，放弃 | → READ_BAUD（配置命令会因总线被占而超时，最终进 FAIL 重来） |

**为什么必须在组末发关停帧**：RS485 半双工，模块发帧时总线被占。一组 4 帧、间隔 1 ms，只有组末（0x81）之后有几十~几百 µs 的空隙。这个时机只有中断能抓住，所以 `dm_imu_send_stop_from_isr()` 在中断里直接阻塞发送。

### 2.4 ENABLE_ACTIVE 的两条出口

```c
case DM_IMU_PHASE_ENABLE_ACTIVE:
    if (ack == DM_IMU_ACK_SUCCESS)          // 0
    {
        active_rx = 1;                      // 开始解析上报帧
        DM_IMU_Status.mode = DM_IMU_MODE_ACTIVE;
        dm_imu_goto(DM_IMU_PHASE_RUN_ACTIVE);   // ← 稳态
    }
    else
    {
        active_rx = 0;
        dm_imu_step_fail();                 // ← 重试，3 次后进 FAIL
    }
```

注意这个阶段**不看**通用的 `DM_IMU_FRAME_ACK() != SUCCESS` 失败判断（`DM_IMU_Task` 里对它特判），因为它要自己决定走 `RUN_ACTIVE` 还是重试。

### 2.5 RUN_ACTIVE 的两个判据

```c
if (now - run_ms <= 500)  return;     // 宽限期：刚切进来还没数据，不算掉线
if (dm_imu_is_stale(now))             // last_rx_ms 超过 500 ms 没更新
{
    active_rx = 0;  stop_armed = 0;  txn.pending = 0;
    DM_IMU_Status.mode = DM_IMU_MODE_CONFIG;
    dm_imu_goto(DM_IMU_PHASE_PRE_STOP);   // 从头再来
}
```

**宽限期不能省**：上电后 `INS_DM` 还是 0，模块要过几十 ms 才开始发。没有宽限期就会在第一个 tick 判"掉线"，1 ms 后回配置，形成死循环。

### 2.6 失败与重试

```c
dm_imu_step_fail()          // 单步失败
{
    if (retry < DM_IMU_CMD_TRIES)   // 3 次
    {
        retry++;
        wait_ack = 0;  step_ms = now;   // 下一个 tick 重发同一条
    }
    else
        dm_imu_fail();          // retry 用尽 → FAIL
}

dm_imu_fail()
{
    active_rx = 0;  stop_armed = 0;
    DM_IMU_Status.mode = DM_IMU_MODE_CONFIG;
    dm_imu_goto(DM_IMU_PHASE_FAIL);     // 停 1 s
}
```

失败来源有两个：
- **应答超时**：`wait_ack == 1` 且 200 ms 内没收到 `s_cmd_done`
- **应答码非 0**：`s_cmd_done` 到了但 `ack != 0`（`ENABLE_ACTIVE` 除外）

### 2.7 命令收发的事务模型

一条命令的完整流程（三个标志配合）：

```
任务                                   中断
────────────────────────────────────────────────────────────
dm_imu_send_frame(&txn, ...)
  ├─ 组帧 → txn.frame[]
  ├─ txn.s_cmd_done = 0
  ├─ HAL_UART_Transmit()
  └─ 成功: txn.pending = 1
           txn.tx_time = now
wait_ack = 1                      ──>  收到 0x0C 帧
step_ms  = now                          RID/OP 与 txn.frame[] 匹配?
                                        ├─ 是: cmd_frame = 整帧
                                        │      txn.s_cmd_done = 1
                                        │      txn.pending = 0
                                        └─ 否: 丢弃
                                  <──  下一个 tick
看到 s_cmd_done == 1
  ├─ 清 s_cmd_done、wait_ack
  ├─ ack = cmd_frame[21]
  └─ dm_imu_on_ack() → 阶段转移
```

三个标志分工：

| 标志 | 层面 | 谁写 / 谁清 | 作用 |
|---|---|---|---|
| `s_task.wait_ack` | 状态机 | 任务置 / 任务清 | "这一步在等应答"，200 ms 超时 + 3 次重试 |
| `txn.pending` | 链路 | 任务置 / 中断清 / 任务 30 ms 超时清 | "总线上有我发的请求"，中断用它匹配 RID/OP |
| `txn.s_cmd_done` | 中断 → 任务 | 中断置 / 任务清 | "应答已存进 cmd_frame"，任务可以取了 |

`txn.tx_time` 的 30 ms 超时是防"迟到的老应答"——超时后 `pending` 清零，即使来了 RID 相同的旧应答也不会被当成本次事务。

---

## 3. 变量逐个说明

### 3.1 `s_rx`（`dm_imu_rx_t`，中断侧，定义在 `DM_IMU_driver.h`）与 `s_task`（`dm_imu_task_ctx_t`，任务侧）

`dm_imu_rx_t` 里每个串口一个实例，驱动内部按 `huart` 自动匹配；`dm_imu_task_ctx_t` 只在应用层。**`volatile` 只加在跨上下文访问的字段上。**

#### 上电流程（仅任务里用）

| 字段 | 类型 | 作用 |
|---|---|---|
| `step_ms` | `uint32_t` | **当前步骤的起始时间**。判 200 ms 应答超时、5 ms 静默、100 ms PRE_STOP 上限、1 s FAIL 恢复，全部基于它 |
| `run_ms` | `uint32_t` | **进入 RUN_ACTIVE 的时刻**。用于 500 ms 判掉线宽限期 |
| `frames0` | `uint32_t` | PRE_STOP 开始时的 `s_rx.frames` 快照。和当前值相等 = 这期间一帧没收到 |
| `stop0` | `uint32_t` | PRE_STOP 开始时的 `s_rx.stop_sent` 快照。和当前值不等 = 关停帧已成功发出 |
| `prestop_armed` | `uint8_t` | PRE_STOP 是否已做完快照初始化（防每次重入都重置计时） |
| `wait_ack` | `uint8_t` | **1 = 状态机正在等命令应答**。为 1 时任务不会发下一条命令，只等 `s_cmd_done` 或超时 |

#### 主动接收（任务写，中断读写）

| 字段 | 类型 | 作用 |
|---|---|---|
| `active_rx` | `volatile uint8_t` | **接收中断要不要解析上报帧**。0 = 只丢弃；1 = 解析 + 入队。上电默认置 1（模块可能比 MCU 先上电） |
| `frames` | `volatile uint32_t` | 已解析的**上报帧**计数。只在 `active_rx==1` 时自增；PRE_STOP 的"静默判断"靠它 |
| `last_group_ms` | `volatile uint32_t` | **最近一次组末帧（0x81）的时间**。PRE_STOP 用它确认"关停后确实不再出组" |
| `last_rx_ms` | `volatile uint32_t` | **最近一次收到上报数据的时间**。`dm_imu_is_stale()` 用它判掉线（>500 ms） |

> `active_rx` 和 `DM_IMU_Status.mode` **不是一回事**：PRE_STOP 期间 `mode` 还是 CONFIG，但 `active_rx = 1`——一边要看见上报帧判断设备状态，一边准备发关停帧。

#### 事务（命令收发）

| 字段 | 类型 | 作用 |
|---|---|---|
| `txn` | `dm_txn_t` | 见 §3.2 |
| `cmd_frame` | `uint8_t[24]` | **命令应答的整帧暂存**。中断写、任务读，只有一帧深（命令是串行的，够用） |

#### 组尾关停

| 字段 | 类型 | 作用 |
|---|---|---|
| `stop_armed` | `volatile uint8_t` | **1 = 下一个组末帧到达时立刻发 RID6 写 0**。只在 PRE_STOP 期间置 1，发完自动清 0 |
| `stop_sent` | `volatile uint32_t` | 关停帧**成功发出**的次数（HAL 返回 OK 才 +1）。PRE_STOP 用它的变化判断"发出去了没" |

#### 接收重组（仅中断里用）

| 字段 | 类型 | 作用 |
|---|---|---|
| `acc[24]` | `uint8_t[]` | 24 字节重组缓冲。逐字节找 0xA5，攒满 24 字节才校验 |
| `acc_len` | `uint16_t` | `acc[]` 里已攒的字节数 |
| `rx_pos` | `uint16_t` | **DMA 循环缓冲的上次消费位置**。增量取字节靠它做差 |
| `rx_frame` | `IMU_frame_t` | 已改为 `dm_imu_feed()` 内的局部变量，不再占用上下文 |

### 3.2 `dm_txn_t`（定义在 `DM_IMU_driver.h`）

| 字段 | 类型 | 作用 |
|---|---|---|
| `frame[24]` | `uint8_t[]` | **最近一次请求的完整帧**。中断收到应答时拿 `frame[3]`(RID)、`frame[4]`(OP) 比对，确认"这条应答是回我的" |
| `pending` | `volatile uint8_t` | 1 = 已发出、等待应答。发送成功置 1；中断匹配到应答清 0；任务 30 ms 超时清 0 |
| `tx_time` | `volatile uint32_t` | 请求发出的时刻，用于 30 ms 在途超时 |
| `s_cmd_done` | `volatile uint8_t` | 1 = 应答已存进 `cmd_frame`。中断置 1，任务取走后清 0 |

### 3.3 `DM_IMU_Status`（对外可见的状态快照）

只保留 3 个**功能必需**的字段（原来的调试计数已删除）：

| 字段 | 作用 |
|---|---|
| `phase` | 当前状态机阶段（`DM_IMU_Phase_t`）。**状态机的唯一权威**，所有转移判断都读它 |
| `mode` | 对外投影：`0 = CONFIG`（配置/探测中）、`1 = ACTIVE`（主动上报中）。`DM_IMU_IsActive()` 读它 |
| `retry` | 当前步骤已重试次数，到 `DM_IMU_CMD_TRIES`(3) 就进 FAIL |

### 3.4 驱动层队列（`DM_IMU_driver.c`）

| 变量 | 作用 |
|---|---|
| `accel_queen` | RID 0 加速度，队列项 = 16 字节（4 个 float） |
| `gyro_queen` | RID 1 角速度 |
| `angle_queen` | RID 2 欧拉角（Roll, Pitch, Yaw） |
| `quaternion_queen` | RID 3 四元数（w, x, y, z） |
| `s_queue_ready` | 四个队列都创建成功后才置 1。push/pop 入口靠它挡住"未初始化就访问" |

- **建队列**：`DM_Imu_Quenue_Create()` 返回 1 成功 / 0 失败（失败进 `Error_Handler`）。必须在调度器启动后调用（内部用了 `taskENTER_CRITICAL`）。
- **入队**：`dm_imu_push_frame(rid, data)`，中断里调用，内部 `xQueueSendFromISR`。
- **出队**：`dm_imu_pop_frame(rid, data)`，任务里调用，0 超时不阻塞。

### 3.5 `INS_DM`（数据出口）

应用层最终的姿态数据，由 `dm_imu_copy_data()` 每 1 ms 从队列搬一次：

| 字段 | 来源 RID | 单位 |
|---|---|---|
| `accel[3]` | 0 加速度 | m/s² |
| `gyro[3]` | 1 角速度 | rad/s |
| `Roll` / `Pitch` / `Yaw` | 2 欧拉角 | 度 |
| `q[4]` | 3 四元数 | w, x, y, z |

数据格式：IEEE-754 小端，与 Cortex-M7 一致，可以直接 `memcpy` 成 `float`。

---

## 4. 时间常量（`DM_IMU_driver.h`）

| 宏 | 值 | 用在哪 |
|---|---|---|
| `DM_IMU_TX_TIMEOUT_MS` | 5 ms | `HAL_UART_Transmit` 超时（24 B @4 Mbps ≈ 60 µs，余量大） |
| `DM_IMU_CMD_TIMEOUT_MS` | 200 ms | 命令等应答的上限，超时算这一步失败 |
| `DM_IMU_CMD_TRIES` | 3 | 单步最多重试次数，用尽进 FAIL |
| `DM_IMU_TX_SETTLE_MS` | 30 ms | 在途请求最长保留时间，防迟到应答被误认 |
| `DM_IMU_PRE_STOP_MS` | 100 ms | PRE_STOP 的总上限（一直在发又关不掉时放弃） |
| `DM_IMU_PRE_STOP_QUIET_MS` | 5 ms | 5 ms 没收到帧 = 设备本来没在上报，快速放行 |
| `DM_IMU_STOP_CONFIRM_MS` | 5 ms | 关停帧发出后静默这么久 = 设备已停 |
| `DM_IMU_STALE_GRACE_MS` | 500 ms | 刚进 RUN_ACTIVE 的宽限期，期间不判掉线 |
| `DM_IMU_STALE_MS` | 500 ms | 超过这么久没有新数据 = 掉线，回 PRE_STOP |
| `DM_IMU_RESTART_MS` | 1000 ms | FAIL 阶段等待多久后重来 |

> `DM_IMU_POLL_GAP_MS` / `DM_IMU_POLL_SETTLE_MS` 是老固件轮询兜底用的，已不再使用。

---

## 5. 帧格式速查（24 字节定长）

```
偏移   0     1        2      3     4     5..20        21        22      23
      A5   类型     从机ID  RID   操作   DATA(16B)   应答码     CRC8    5A
          0x0D 数据      0 读                          ┌ 0x80 组内帧（上报）
          0x0C 命令      1 写                          └ 0x81 组末帧（上报）
```

| 项 | 值 |
|---|---|
| 帧头 / 帧尾 | `0xA5` / `0x5A` |
| 从机 ID | `0x05` |
| 数据类型 | `0x0D` 数据帧、`0x0C` 命令帧 |
| RID | `0` 加速度、`1` 角速度、`2` 欧拉角、`3` 四元数、`6` 主动上报开关、`7` 波特率索引、`8` 上报间隔 |
| ACK（偏移 21） | 请求帧填 `0`；应答 `0` = 成功、非 0 = 错误；上报帧为 `0x80`/`0x81` |
| CRC8 | SAE-J1850（poly `0x1D`, init `0xFF`, xorout `0xFF`），覆盖偏移 **1~21** |

> **发送时 ACK 必须在算 CRC 之前清 0**，因为 ACK 在 CRC 覆盖范围内。

---

## 6. 上电时序（正常路径）

```
t≈0      MX_USART2_UART_Init() → DM_imu_Init()
             · 状态清零、active_rx=1（先按上报解析）
             · Dm_Imu_Rx_Start() 启动循环 DMA
             · goto(PRE_STOP)

t≈0+     调度器启动 → Start_Imu_Task()
             · DM_Imu_Quenue_Create() 建 4 个队列
             · 进入 1 ms 循环

t=0~5ms  PRE_STOP：武装关停帧
             · 新固件默认不开上报 → 5 ms 无帧 → 快速放行（不发关停帧）
             · 若模块已在发 → 组末发 RID6 写 0 → 静默 5 ms → 放行

t≈5ms   READ_BAUD       → 读 RID 7，ACK=0 继续
t≈10ms  READ_INTERVAL   → 读 RID 8，间隔已是 1 ms 就跳过 WRITE 直接开上报
t≈15ms  ENABLE_ACTIVE   → RID 6 写 1，ACK=0 → RUN_ACTIVE
t≈20ms  RUN_ACTIVE      → 模块开始 1 ms 一组推数据
             · 500 ms 宽限期内不判掉线
             · 之后 last_rx_ms 每帧刷新，永不 stale

稳态：`s_rx.frames` 每秒 +4000，INS_DM 每 1 ms 更新
```

---

## 7. 排查表

| 现象 | 先看什么 |
|---|---|
| `DM_IMU_Status.mode` 一直 0、`retry` 到 3 | 模块波特率/从机地址/通信类型是否与 `DM_IMU_BAUD`、`DM_IMU_SLAVE_ID` 一致；RID 6 写 1 是否返回 6（不可写） |
| `mode = 1` 但 `INS_DM` 全是 0 | 队列没建好（`DM_Imu_Quenue_Create()` 是否执行）、`active_rx` 是否被清零 |
| 数据每隔一会清零/停止 | 是否判了 stale → 回 PRE_STOP；看 `last_rx_ms` 是否在更新 |
| 配置命令全部超时 | 总线上是否有上报流占线：`active_rx` 应为 1、PRE_STOP 是否真的停住了设备 |
| 帧错位、CRC 一直失败 | 检查 RX DMA 是否真的 Circular、`DM_IMU_rx_buf` 是否 32 字节对齐、有无 `SCB_InvalidateDCache_by_Addr` |
| 数据偶发丢失 | 队列长度只有 2（`ACCEL_QUENUE_LENTH` 等）。任务被高优先级抢占超过 1 ms 就会满，建议调到 4~8 |

---

## 8. 已知取舍

1. **组尾关停在中断里阻塞发送**（约 60 µs）。RS485 半双工 + 20~100 µs 窗口，任务调度赶不上，只能这样。
2. **队列长度 2 偏紧**。模块 1 ms 一帧、任务 1 ms 一取，只有 1 ms 余量。
3. **命令应答只存一帧**（`cmd_frame`）。状态机串行发命令，够用；将来若要并发命令需换成队列。
4. **`INS_DM` 是"最新值"语义**。任务 1 ms 取一次，两次之间来的帧会被覆盖（队列深度 2 时最多留住 2 帧）。
