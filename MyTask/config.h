#define PI                 3.14159265359f
#define REMOTE_FIGER       1647.0f
#define MAX_ROBOT_VEL      4.0f               /* 最大线速度 (m/s) */
#define MAX_ROBOT_OMEGA    (PI * 1.8f)        /* 最大角速度 (rad/s) */
#define LENGTH             0.2995f            /* 轮心到中心的距离 (m)：423.5mm 正方形轮距的半对角线 */
#define WHEEL_RADIUS       0.052f             /* 轮子半径 (m)：直径 104mm */
#define ANGLE2RAD(x)       ((x) * PI / 180.0f)
#define KEY_RISING_EDGE(cur, last, field)  ((cur.field == 1) && (last.field == 0))
#define VESC_POLE_PAIRS    21                  /* 电机极对数（磁铁片数 / 2） */
#define VESC_POLE_MAGNETS  42                 /* 磁铁片数：VESC Tool 里 Motor Poles 填这个 */

/* ---------------- 行走电机换算（VESC 直驱 + 104mm 轮，无减速） ---------------- */
#define DRIVE_GEAR_RATIO   1.0f               /* 无行星减速：电机与轮子 1:1 */
#define DRIVE_WHEEL_DIA    0.104f             /* 轮子直径 (m) */

/* ERPM/(m/s) = 极对数 × 减速比 × 60 / (π × 轮径) ≈ 3856.4 (无减速) */
#define DRIVE_ERPM_PER_MPS ((VESC_POLE_PAIRS * DRIVE_GEAR_RATIO * 60.0f / (PI * DRIVE_WHEEL_DIA)))
#define UP_VOLLEY_MOTOR_MS      1000.0f

/* ---------------- 遥控器（TODO：按实车标定后填值） ---------------- */
#define RC_FULL_SCALE       1647.0f    /* 摇杆满量程（推满看 recv_pack.rocker[] 实测） */
#define RC_DEADZONE         50.0f      /* 摇杆死区（原始值，回中偏置之内） */
#define RC_TIMEOUT_MS       200        /* 遥控失联判定 (ms) */
#define CHASSIS_VEL_MAX     2.0f       /* 遥控最大线速度 (m/s) */
#define CHASSIS_OMEGA_MAX   4.5f       /* 遥控最大自转速度 (rad/s) */

/* ---------------- 舵轮底盘（TODO：按实车标定后填值） ---------------- */
#define CHASSIS_TASK_PERIOD_MS    2         /* 舵轮控制周期 (ms) */
#define CLIMBBER_TASK_PERIOD_MS    2         /* 爬升控制周期 (ms) */
#define SWERVE_STEER_CUR_LIMIT    10000.0f  /* M2006 转向电流限幅 */
#define SWERVE_VESC_CUR_LIMIT     20.0f     /* VESC 行走电流限幅 (A) */
#define SWERVE_RESET_CUR_LIMIT    2000.0f   /* 上电复位扫描时的转向电流限幅（慢速找零位） */
#define CHASSIS_USE_TURN_GATE     0         /* 1 = 转向未到位就清四轮驱动（硬门控）
                                               0 = 关闭，改用 swerve.c 里的三阶余弦补偿 */

/* ---------------- 行走速度环调参（单位：rpm / A，dt 见 DRIVE_PID_DT_S） ----------------

 */
#define CHASSIS_PID_DT_S     (CHASSIS_TASK_PERIOD_MS * 0.001f)  /* 底盘所有 PID 的真实周期 */
#define DRIVE_PID_DT_S       CHASSIS_PID_DT_S
#define DRIVE_PID_KP         0.05f    /* A/rpm   误差 200 rpm → 10 A */
#define DRIVE_PID_KI         0.15f    /* A/(rpm·s) */
#define DRIVE_PID_KD         0.0f     /* rpm 反馈有量化噪声，一般不启用 */
#define DRIVE_FF_A_PER_RPM   0.0f     /* 前馈 A/rpm：填 1/(实测 rpm每A) 可基本抹掉稳态误差 */
#define DRIVE_PID_DB_RPM     2.0f     /* 误差死区 (rpm)：抑制静止抖动，0 = 关闭 */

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
