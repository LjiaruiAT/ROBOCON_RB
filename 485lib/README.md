# 上部机构 RS485 协议速查表

BR 主站通过一条 RS485 总线轮询两块从板，下发动作字、回收状态字。

```text
BR 主站 (BR.MDK-ARM)      0x00
   │  RS485  1 Mbps
   ├── Block_Manipulator   0x01   多动作机械臂
   └── GripFirstBlock      0x02   只有一个转向动作
```

---

## 1. 硬件

| 项目 | 值 |
| --- | --- |
| 串口 | USART1 |
| 引脚 | PA9 = TX，PA10 = RX（AF7） |
| 方向控制 | PB14，高 = 发送，低 = 接收 |
| 接收 DMA | DMA2_Stream2 / Channel 4 |
| 波特率 | **1 Mbps**（在 `MX_USART1_UART_Init()` 里改） |
| 帧格式 | 8N1，无硬件流控 |

三个工程的波特率必须一致。

---

## 2. 帧格式

```text
 0      1      2     3      4 ... 3+LEN    4+LEN   5+LEN   6+LEN
+------+------+-----+-----+--------------+-------+-------+-------+
| 0x5A | ADDR | CMD | LEN |     DATA     | CRC_H | CRC_L | 0xA5  |
+------+------+-----+-----+--------------+-------+-------+-------+
  HEAD   目的   命令  长度     载荷        CRC16-CCITT-FALSE   TAIL
```

- `ADDR` 是**目的地址**，不是源地址
- CRC16-CCITT-FALSE：多项式 `0x1021`，初值 `0xFFFF`，覆盖 `ADDR ~ DATA` 最后一个字节
- 单帧最大载荷 32 字节，帧长 = 7 + LEN

### 地址

| 值 | 含义 |
| --- | --- |
| `0x00` | 主站（从板回帧时填这个） |
| `0x01` | Block_Manipulator |
| `0x02` | GripFirstBlock |
| `0xFF` | 广播，从板只处理不回复 |

---

## 3. 命令与动作

**命令字统一是 `0x01`（UPPER_CMD_ACTION），载荷 1 字节动作字。**

### 0x01 Block_Manipulator

| 值 | 动作 | 效果 |
| --- | --- | --- |
| 0 | IDLE | 归位（`climb_down_67` + `climb_down_45` + `Pull_apart_3`） |
| 1 | UP_67 | `climb_up_67()` |
| 2 | DOWN_67 | `climb_down_67()` |
| 3 | UP_45 | `climb_up_45()` |
| 4 | DOWN_45 | `climb_down_45()` |
| 5 | PULL_APART_3 | `Pull_apart_3()` |
| 6 | RETRACT_3 | `Retract_3()` |
| 7 | TURN_12 | `turn_12()` |
| 8 | TURN_BACK_12 | `turn_back_12()` |

回帧：`[当前状态字]`，1 字节。

### 0x02 GripFirstBlock

| 值 | 动作 | 效果 |
| --- | --- | --- |
| 1 | TURN | `turn_12()`，即 `send_rad[0] = turn_rad[0] + 180.0f` |

回帧：`[0x01]`，1 字节（ack）。

---

## 4. 一次完整往返（实际字节）

**主站 → 0x01，动作 TURN_12（=7）**

```text
5A 01 01 01 07 86 92 A5
```

**0x01 → 主站，状态 7**

```text
5A 00 01 01 07 F0 26 A5
```

**主站 → 0x02，动作 TURN（=1）**

```text
5A 02 01 01 01 7D 88 A5
```

**0x02 → 主站，ack**

```text
5A 00 01 01 01 90 E0 A5
```

---

## 5. 时序

| 参数 | 值 | 位置 |
| --- | --- | --- |
| 轮询周期 | 20 ms | `UPPER_POLL_MS` |
| 单板等待反馈 | 8 ms | `UPPER_RX_TIMEOUT_MS` |
| 从板收帧超时 | 20 ms | `Rs485_Task` 里 `RS485_Recv(..., 20)` |
| 判掉线 | 500 ms | `RS485_ONLINE_TIMEOUT_MS` |
| 一帧传输时间 | 80 µs | 8 字节 @ 1 Mbps |

一轮 2 块板实际约 0.4 ms，占 20 ms 周期的 2%。

---

## 6. 主站 API（BR）

```c
#include "upper_mech.h"

Upper_Init();                                        // 内部调 RS485_Init
xTaskCreate(Upper_Task, "Upper_Task", 256, NULL, 3, &Upper_Task_Handle);

Upper_SetAction(UPPER_ADDR_BLOCK_ARM,  UPPER_BLOCK_DOWN_67);   // 下发动作为下一次轮询
Upper_SetAction(UPPER_ADDR_GRIP_FIRST, UPPER_GRIP_ACT_TURN);

uint8_t st = Upper_GetState(UPPER_ADDR_BLOCK_ARM);   // 从板最近上报的状态字
uint8_t on = Upper_IsOnline(UPPER_ADDR_BLOCK_ARM);   // 1 = 在线
```

`Upper_Task` 每轮把**当前目标动作**重新发一遍（不是只在变化时发），这样从板能通过“多久没收到帧”判断主站是否还活着。

---

## 7. 从机侧实现要点

```c
#define RS485_SELF_ADDR   0x01u     // Block_Manipulator
//#define RS485_SELF_ADDR 0x02u     // GripFirstBlock

RS485_Init(RS485_ROLE_SLAVE, RS485_SELF_ADDR);

for (;;) {
    if (RS485_Recv(&from, &cmd, req, &len, 20) != 0) continue;
    if ((from != RS485_SELF_ADDR) && (from != RS485_ADDR_BROADCAST)) continue;
    // 处理 cmd / req[0]
    RS485_Send(RS485_ADDR_MASTER, cmd, resp, 1);
}
```

两个 HAL 回调必须各定义一次：

```c
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart->Instance == USART1) RS485_RxEventCallback(huart, size);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) RS485_ErrorCallback(huart);
}
```

`Rs485_Task` 优先级必须**低于**电机环任务（BR 里电机环是 4，RS485 用 3），否则阻塞收发会打乱 2 ms 控制周期。

---

## 8. 故障排查

| 现象 | 先查 |
| --- | --- |
| `RxCount` 不涨 | 回调没接上；PB14 上电是否低电平；DE 发完是否拉低 |
| `ErrCount` 猛涨 | 两边波特率不一致；A/B 接反；没共地 |
| `IsOnline` 恒为 0 但 `RxCount` 在涨 | 回帧的 `ADDR` 不是 `0x00` |
| 收到帧但从板不动作 | `req[0]` 超出范围被过滤；或地址不匹配走了 `continue` |
| 偶尔丢帧 | 星型分配板分支太长，降波特率到 230400 |
| 一上电整条总线死 | PB14 悬空，加 10 kΩ 下拉到 GND |

### 采样点

```c
RS485_GetRxCount();    // 每轮应 +2
RS485_GetErrCount();   // 正常保持 0
Upper_GetState(addr);
Upper_IsOnline(addr);
```

---

## 9. 相关文件

| 文件 | 作用 |
| --- | --- |
| `485lib/rs485.c` / `.h` | 物理层 + 帧协议（三个工程各一份，内容相同） |
| `MyTask/upper_mech.c` / `.h` | BR 主站轮询和状态缓存 |
| `MyTask/Task_Init.c` | 从板的接收任务（两工程各一份，只有地址不同） |
| `Core/Src/usart.c` | USART1 初始化（CubeMX 规范） |
| `Core/Src/gpio.c` | PB14 方向控制 |
