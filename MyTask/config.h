#define PI                 3.14159265359f
#define REMOTE_FIGER       1647.0f
#define LENGTH             0.2995f            /* 轮心到中心的距离 (m)：423.5mm 正方形轮距的半对角线 */
#define KEY_RISING_EDGE(cur, last, field)  ((cur.field == 1) && (last.field == 0))
#define VESC_POLE_PAIRS    21                  /* 电机极对数（磁铁片数 / 2） */

/* ---------------- 行走电机换算（VESC 直驱 + 104mm 轮，无减速） ---------------- */
#define DRIVE_GEAR_RATIO   1.0f               /* 无行星减速：电机与轮子 1:1 */
#define DRIVE_WHEEL_DIA    0.104f             /* 轮子直径 (m) */

/* ERPM/(m/s) = 极对数 × 减速比 × 60 / (π × 轮径) ≈ 3856.4 (无减速) */
#define DRIVE_ERPM_PER_MPS ((VESC_POLE_PAIRS * DRIVE_GEAR_RATIO * 60.0f / (PI * DRIVE_WHEEL_DIA)))

/* ---------------- 遥控器（TODO：按实车标定后填值） ---------------- */
#define RC_FULL_SCALE       1647.0f    /* 摇杆满量程（推满看 recv_pack.rocker[] 实测） */
#define RC_DEADZONE         50.0f      /* 摇杆死区（原始值，回中偏置之内） */
#define CHASSIS_VEL_MAX     7.0f       /* 遥控最大线速度 (m/s) */
#define CHASSIS_OMEGA_MAX   4.5f       /* 遥控最大自转速度 (rad/s) */

/* ---------------- 舵轮底盘（TODO：按实车标定后填值） ---------------- */
#define CHASSIS_TASK_PERIOD_MS    2         /* 舵轮控制周期 (ms) */
#define SWERVE_VESC_CUR_LIMIT     35.0f     /* VESC 行走电流限幅 (A) */
#define CHASSIS_USE_TURN_GATE     0         /* 1 = 转向未到位就清四轮驱动（硬门控）
                                               0 = 关闭，改用 swerve.c 里的三阶余弦补偿 */

/* ---------------- 控制周期与 PID dt ---------------- */
#define CHASSIS_PID_DT_S     (CHASSIS_TASK_PERIOD_MS * 0.001f)  /* 底盘所有 PID 的真实周期 */
#define DRIVE_PID_DT_S       CHASSIS_PID_DT_S

/* ---------------- 上位机 USB 链路（chassis_bridge 定长二进制协议） ---------------- */
#define HOST_VX_LIMIT       3.0f    /* 协议硬闸：vx 前向 (m/s) */
#define HOST_VY_LIMIT       3.0f    /* 协议硬闸：vy 左向 (m/s) */
#define HOST_OMEGA_LIMIT    5.0f    /* 协议硬闸：omega 逆时针 (rad/s) */
#define HOST_WD_TIMEOUT_MS  200u    /* 200 ms 未收到有效 19 字节控制包即停车 */
#define HOST_STATUS_TX_MS   20u     /* 24 字节状态包上报周期 = 50 Hz */
#define HOST_TASK_PERIOD_MS 2u      /* usb_upper 任务周期 (ms) */
#define HOST_ODOM_TX_MS     10u
#define ODOM_INTEG_MS       2u
#define MOTOR_FEEDBACK_TIMEOUT_MS 100u
   