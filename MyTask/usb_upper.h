/**
 * @file    usb_upper.h
 * @brief   上位机（ROS 2 chassis_bridge）USB CDC 定长二进制协议
 * @note    CDC ACM，VID 0x0483 / PID 0x5740，EP 0x01 OUT / 0x81 IN。
 *
 *          下行 19 字节：AB | vx vy omega (f32) | mode action climb pump retry | BA
 *          上行 24 字节：AB | climber | dist_head dist_tail (u16) | sign
 *                          | meilin[12] | dist_grasp (u16) | red blue | BA
 *
 *          无 CRC / 无 ACK / 无命令字，只有头尾校验；
 *          上位机不做粘包拆包，必须整包收发。
 *          安全完全依赖 HOST_WD_TIMEOUT_MS(200 ms) 通信超时。
 */
#ifndef __USB_UPPER_H__
#define __USB_UPPER_H__

#include <stdint.h>

#define HOST_PKT_HEAD        0xABu
#define HOST_PKT_TAIL        0xBAu
#define HOST_VEL_PKT_SIZE    19u
#define HOST_STAT_PKT_SIZE   24u

#define HOST_FRAME_HEAD0     0xAAu
#define HOST_FRAME_DIR_UP    0x56u
#define HOST_CMD_ODOM_STATUS 0x14u
#define HOST_LEN_ODOM_STATUS 54u
#define HOST_FRAME_OVERHEAD  6u
#define HOST_ODOM_PKT_SIZE   (HOST_FRAME_OVERHEAD + HOST_LEN_ODOM_STATUS)

#pragma pack(push, 1)

/** @brief 上位机 -> 下位机：速度与动作控制包（19 字节） */
typedef struct
{
    uint8_t header;
    float   vx;
    float   vy;
    float   omega;
    uint8_t mode;
    uint8_t action;
    uint8_t climb_height;
    uint8_t pump;
    uint8_t retry_cmd;
    uint8_t tail;
} VelocityPacket_t;

/** @brief 下位机 -> 上位机：状态与测距反馈包（24 字节） */
typedef struct
{
    uint8_t  header;
    uint8_t  climber_status;
    uint16_t distance_head;
    uint16_t distance_tail;
    uint8_t  sign;
    uint8_t  meilin[12];
    uint16_t distance_grasp;
    uint8_t  red_start_cmd;
    uint8_t  blue_start_cmd;
    uint8_t  tail;
} StatusPacket_t;

#pragma pack(pop)

/* 编译期尺寸校验 */
typedef char host_vel_pkt_size_check[(sizeof(VelocityPacket_t) == HOST_VEL_PKT_SIZE) ? 1 : -1];
typedef char host_stat_pkt_size_check[(sizeof(StatusPacket_t) == HOST_STAT_PKT_SIZE) ? 1 : -1];

typedef struct
{
    uint32_t mcu_stamp_ms;
    float    vx;
    float    vy;
    float    wz;
    float    imu_wz;
    float    odom_x;
    float    odom_y;
    float    odom_yaw;
    uint16_t status_flags;
    uint8_t  reset_done_mask;
    uint8_t  chassis_stage;
    int16_t  wheel_mms[4];
    int16_t  wheel_cdeg[4];
} HostOdomStatus_t;

/* ------------------------------------------------------------------ */
/* 对外状态                                                            */
/* ------------------------------------------------------------------ */
typedef struct
{
    float    vx;
    float    vy;
    float    omega;
    uint32_t sequence;
    uint32_t last_rx_tick;
    uint8_t  valid;
} HostVelocity_t;

typedef struct
{
    HostVelocity_t velocity;
    uint8_t estop;
    uint8_t timeout;
} HostVelocitySnapshot_t;

/** @brief 19 字节包里除速度外的 5 个控制字节（当前上位机固定发 0） */
typedef struct
{
    uint8_t mode;
    uint8_t action;
    uint8_t climb_height;
    uint8_t pump;
    uint8_t retry_cmd;
} HostCtrl_t;

extern volatile HostVelocity_t g_host_vel;
extern volatile HostCtrl_t     g_host_ctrl;

extern volatile uint8_t  g_host_estop;      /*!< 新协议无急停帧，恒 0 */
extern volatile uint8_t  g_host_timeout;    /*!< 1 = 200 ms 未收到有效包 */

extern volatile uint8_t  g_host_climber_status;  /*!< 上行 climber_status */
extern volatile uint8_t  g_host_sign;            /*!< 上行 sign          */
extern volatile uint8_t  g_host_start_override;  /*!< Watch 调试发车开关  */

/* 调试计数 */
extern volatile uint32_t g_host_rx_ok;        /*!< 有效控制包数           */
extern volatile uint32_t g_host_rx_bad;       /*!< 头尾失配 / NaN 丢弃数  */
extern volatile uint32_t g_host_timeout_cnt;  /*!< 超时触发次数           */
extern volatile uint32_t g_host_odom_tx_cnt;
extern volatile uint32_t g_host_odom_tx_bad;

/* ------------------------------------------------------------------ */
/* 接口                                                                */
/* ------------------------------------------------------------------ */
void UsbUpper_Init(void);

/** @brief USB CDC 接收回调（任务上下文），内部按 19 字节整包对齐 */
void UsbUpper_OnUsbRx(uint8_t *src, uint16_t size);

/** @brief USB TX 完成 ISR 通知（定周期发送，无需额外动作） */
void UsbUpper_OnUsbTxComplete(void);

void    UsbUpper_SetStartState(uint8_t start);
uint8_t UsbUpper_GetStartState(void);

/** @param blue 0 = red_start_cmd，非 0 = blue_start_cmd */
void UsbUpper_SetStartColor(uint8_t blue);

/** @brief 中断原子地复制速度、安全标志和时间戳 */
uint8_t UsbUpper_GetVelocitySnapshot(HostVelocitySnapshot_t *out);

void UsbUpper_UpdateOdomStatus(void);

/** @brief TIM1 1 ms ISR 调用，返回主机是否不安全 */
uint8_t UsbUpper_WatchdogTick1ms(void);

uint8_t Chassis_HostUnsafe(const HostVelocitySnapshot_t *host, uint32_t now);
void    Chassis_HostStopFromISR(uint8_t unsafe);
void    Chassis_SendDriveCurrent(uint8_t index);

#endif /* __USB_UPPER_H__ */
