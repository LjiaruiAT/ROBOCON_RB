# BR — RoboCon 四舵轮底盘

基于 STM32F407VE + FreeRTOS 的四舵轮（swerve）底盘控制工程，包含转向/行走闭环、光电门找零、遥控/上位机双输入、USB CDC 实时数据和 J-Link 调试脚本。

当前开发分支：`feat/swerve-br`

## 1. 硬件与软件

| 项目 | 说明 |
| --- | --- |
| MCU | STM32F407VE，512 KB Flash，128 KB RAM |
| 转向 | 4 × M2006 + C610，CAN1 / CAN2 |
| 行走 | 4 × VESC，CAN1 / CAN2 |
| 遥控 | 自定义接收机，USART |
| 上位机 | USB CDC（`MyTask/usb_upper.c`） |
| RTOS | FreeRTOS + CMSIS-RTOS v2 |
| 工具链 | Keil MDK ARMCC V5.06（RVDS 端口）或 CMake + arm-none-eabi-gcc（GCC 端口） |

## 2. 目录结构

```text
Core/                 STM32CubeMX 生成的 HAL、时钟、FreeRTOS 入口
MyLib/                舵轮、电机、VESC、PID、USB 传输等底层库
MyTask/               底盘任务、舵轮配置、遥控解析、上位机协议、yaw 保持
Remote_control/       遥控接收与协议解析
USB_DEVICE/           USB CDC 设备
Middlewares/          FreeRTOS 与 STM32 HAL
MDK-ARM/              Keil 工程
cmake/                CMake 工具链
tools/                J-Link 调试脚本
BR.ioc                STM32CubeMX 配置
```

## 3. 编译

### Keil MDK

1. 打开 `MDK-ARM/BR.uvprojx`
2. 选择 Target `BR`
3. Build / Download

Keil 使用 `Middlewares/Third_Party/FreeRTOS/Source/portable/RVDS/ARM_CM4F` 下的 FreeRTOS 端口；不要删除该目录。

### CMake + GCC

```bash
cmake --preset Debug
cmake --build --preset Debug
```

`Release` 同理。生成器为 Ninja，工具链为 `cmake/gcc-arm-none-eabi.cmake`，使用 GCC 版 FreeRTOS 端口。Keil 与 CMake 两套端口可以共存。

## 4. 时钟

当前 `SystemClock_Config()` 使用 **HSI 16 MHz + PLL**：

- SYSCLK：168 MHz
- HCLK：168 MHz，APB1：42 MHz，APB2：84 MHz
- USB：48 MHz

注意：

- `BR.ioc` 仍保留 HSE 25 MHz 的 CubeMX 配置。用 CubeMX 重新生成代码会覆盖成 HSE，需要重新确认。
- HSI 精度约 ±1%，USB FS 可能枚举不稳定；需要可靠 USB 时改用外部时钟或 HSE bypass。
- 如果板子是 8 MHz 晶振，恢复 HSE 时把 `PLLM` 改为 8、`HSE_VALUE` 改为 8000000；25 MHz 晶振则 `PLLM = 25`。

## 5. 底盘控制

### 输入源

- `chassis_src_host = 0`：遥控
- `chassis_src_host = 1`：上位机
- `rc_cmd` 单位：`vx/vy` 为 m/s，`wz` 为 rad/s
- 轴映射：`rc_cmd.vy → 底盘 vx（前进）`，`rc_cmd.vx → 底盘 vy（横移）`

### 速度与电流限制

| 参数 | 当前值 | 说明 |
| --- | --- | --- |
| `CHASSIS_VEL_MAX` | 5.0 m/s | 遥控每轴上限 |
| `CHASSIS_OMEGA_MAX` | 4.5 rad/s | 遥控自转上限 |
| `HOST_VX_LIMIT` / `HOST_VY_LIMIT` | 3.0 m/s | 上位机每轴上限 |
| `HOST_OMEGA_LIMIT` | 5.0 rad/s | 上位机自转上限 |
| `SWERVE_VESC_CUR_LIMIT` | 35 A | 每个行走 VESC 电流上限 |
| `DRIVE_WHEEL_DIA` | 0.104 m | 轮径 |
| `VESC_POLE_PAIRS` | 21 | 电机极对数 |

注意：代码没有“总矢量速度”限幅。前后 + 横移同时满杆时，车身合成速度可超过 5 m/s；四轮自转时轮速还会更高。如果需要限制总速度，可在 `Chassis_GetCmd` 里增加矢量限幅，或在 `Swerve_ModuleControl` 里限制单轮线速度。

### 转向逻辑

- 软限位：±110°（`SWERVE_STEER_MIN_DEG` / `SWERVE_STEER_MAX_DEG`）
- 直接角度误差，不做 ±180° 回绕
- 候选解：原方向 / +180° 翻转 / 限位钳位
- 边界软区：8°（`SWERVE_STEER_EDGE_BAND_DEG`）
- 迟滞：3°（`SWERVE_STEER_HYST_DEG`）
- 目标角斜率：240°/s（`SWERVE_STEER_SLEW_DEG_PER_S`）
- 行走速度按 `cos³(转向误差)` 衰减：偏 0° 全速，偏 45° 约 35%，偏 90° 归零

### 找零

- 上电前人工把轮子摆在偏左 45°
- 90° 单向扫描（`SWERVE_RESET_LIMIT_DEG`）
- 光电门两个边沿取中点，减去 `zero_bias_deg` 得到 `zero_deg`
- 扫描速度：`reset_step_deg = 0.03°/周期`，底盘周期 2 ms → 15°/s，扫 90° 约 6 s
- `app.c` 复位超时 8 s；超时后仍会进入控制，但 `zero_deg` 不可信，转向会不正确
- `reset_done_mask` 会通过 USB 状态包上报

## 6. CAN 映射

| 模块 | 转向 M2006（C610 ID） | 转向总线 | 行走 VESC ID | 行走总线 |
| --- | --- | --- | --- | --- |
| 0 | 0x201 | CAN2 | 0x01 | CAN1 |
| 1 | 0x202 | CAN2 | 0x02 | CAN2 |
| 2 | 0x203 | CAN1 | 0x03 | CAN1 |
| 3 | 0x204 | CAN1 | 0x04 | CAN2 |

## 7. 上位机 USB

- `MyTask/usb_upper.c` 负责实时数据与状态包
- 状态包包含 `reset_done_mask`、里程计、输入/实际速度、窗口统计
- 速度指令按 `HOST_VX_LIMIT` / `HOST_VY_LIMIT` / `HOST_OMEGA_LIMIT` 限幅

## 8. 调试工具

`tools/` 下为 J-Link 脚本：

| 脚本 | 用途 |
| --- | --- |
| `jlink_check.jlink` | STM32F407VE，4 MHz 连接检查 |
| `jlink_check_generic.jlink` | 100 kHz + 通用 Cortex-M4 |
| `jlink_check_jtag.jlink` | JTAG 链路检查 |
| `jlink_erase.jlink` | 连接后执行擦除 |
| `jlink_hwcheck.jlink` | 时钟、Flash、外设寄存器检查 |

## 9. 注意事项

- 正常四轮运行前确认 `CHASSIS_DEBUG_DRIVE1_ONLY` 为 0（当前为 0）。
- 只连接部分电机时，CAN 可能因为未 ACK 进入 bus-off；单电机调试时再使用调试开关。
- 找零失败时不要全速跑车，先检查光电门、起始位置、`reset_flag` 和 `zero_deg`。
- Keil 与 CMake 分别依赖 RVDS / GCC 的 FreeRTOS 端口，不要互相删除。
