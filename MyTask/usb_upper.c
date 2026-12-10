/**
 * @file    usb_upper.c
 * @brief   上位机 USB CDC 定长协议：19 字节下行 / 24 字节上行
 *
 *   USB ISR -> usb_trans -> UsbUpper_OnUsbRx -> 19 字节对齐 -> g_host_vel
 *   任务 10 ms 轮询，每 20 ms 发一包 24 字节状态
 *   200 ms 无有效包 -> TIM1 ISR 补零电流
 */
#include "usb_upper.h"
#include "config.h"
#include "usb_trans.h"
#include "usbd_cdc_if.h"
#include "laser.h"
#include "app.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* ------------------------------------------------------------------ */
/* 对外变量                                                            */
/* ------------------------------------------------------------------ */
volatile HostVelocity_t g_host_vel;
volatile HostCtrl_t     g_host_ctrl;

volatile uint8_t  g_host_estop   = 0u;
volatile uint8_t  g_host_timeout = 0u;

volatile uint8_t  g_host_climber_status = 0u;
volatile uint8_t  g_host_sign           = 0u;
volatile uint8_t  g_host_start_override = 0u;

volatile uint32_t g_host_rx_ok;
volatile uint32_t g_host_rx_bad;
volatile uint32_t g_host_timeout_cnt;

/* ------------------------------------------------------------------ */
/* 内部状态                                                            */
/* ------------------------------------------------------------------ */
static uint8_t    s_pkt[HOST_VEL_PKT_SIZE];   /* 19 字节对齐缓冲 */
static uint8_t    s_fill;
static uint32_t   s_rx_gen;

static uint8_t    s_tx_buf[HOST_STAT_PKT_SIZE];
static TickType_t s_tx_tick;

static volatile uint8_t s_start_state;
static volatile uint8_t s_start_color;        /* 0 = 红，1 = 蓝 */

/* 初始化完成前不触发底盘安全输出 */
static volatile uint8_t s_wd_inited;

/* ------------------------------------------------------------------ */
/* 数值保护                                                            */
/* ------------------------------------------------------------------ */
static uint8_t host_ok(float v)
{
    return ((v == v) && (v < 3.0e38f) && (v > -3.0e38f)) ? 1u : 0u;
}

static float host_clamp(float v, float lim)
{
    if (v >  lim) { return  lim; }
    if (v < -lim) { return -lim; }
    return v;
}

/* ------------------------------------------------------------------ */
/* 下行                                                                */
/* ------------------------------------------------------------------ */
static void host_apply(const uint8_t *raw)
{
    VelocityPacket_t k;
    uint32_t primask;

    memcpy(&k, raw, sizeof(k));

    if ((host_ok(k.vx) == 0u) || (host_ok(k.vy) == 0u) || (host_ok(k.omega) == 0u))
    {
        g_host_rx_bad++;
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();

    g_host_vel.vx    = host_clamp(k.vx,    HOST_VX_LIMIT);
    g_host_vel.vy    = host_clamp(k.vy,    HOST_VY_LIMIT);
    g_host_vel.omega = host_clamp(k.omega, HOST_OMEGA_LIMIT);
    g_host_vel.last_rx_tick = HAL_GetTick();
    g_host_vel.sequence++;
    g_host_vel.valid = 1u;

    g_host_ctrl.mode         = k.mode;
    g_host_ctrl.action       = k.action;
    g_host_ctrl.climb_height = k.climb_height;
    g_host_ctrl.pump         = k.pump;
    g_host_ctrl.retry_cmd    = k.retry_cmd;

    g_host_timeout = 0u;

    __set_PRIMASK(primask);

    g_host_rx_ok++;
}

void UsbUpper_OnUsbRx(uint8_t *src, uint16_t size)
{
    uint32_t gen;

    if ((src == NULL) || (size == 0u)) { return; }

    gen = USB_CDC_GetDeliveryGeneration();
    if (gen != s_rx_gen)
    {
        s_rx_gen = gen;
        s_fill   = 0u;              /* 新会话：丢弃上一会话的半包 */
    }

    while (size > 0u)
    {
        s_pkt[s_fill++] = *src++;
        size--;

        if (s_fill < HOST_VEL_PKT_SIZE) { continue; }

        if ((s_pkt[0] == HOST_PKT_HEAD) && (s_pkt[HOST_VEL_PKT_SIZE - 1u] == HOST_PKT_TAIL))
        {
            host_apply(s_pkt);
            s_fill = 0u;
        }
        else
        {
            /* 错位：丢 1 字节重新对齐 */
            g_host_rx_bad++;
            memmove(s_pkt, &s_pkt[1], HOST_VEL_PKT_SIZE - 1u);
            s_fill = HOST_VEL_PKT_SIZE - 1u;
        }
    }
}

/* ------------------------------------------------------------------ */
/* 上行                                                                */
/* ------------------------------------------------------------------ */
static void host_build_status(uint8_t *out)
{
    StatusPacket_t s;

    memset(&s, 0, sizeof(s));
    s.header         = HOST_PKT_HEAD;
    s.tail           = HOST_PKT_TAIL;
    s.climber_status = g_host_climber_status;
    s.sign           = g_host_sign;
    s.distance_head  = Laser_GetHead_mm();
    s.distance_tail  = Laser_GetTail_mm();
    s.distance_grasp = Laser_GetGrasp_mm();

    if (s_start_state != 0u)
    {
        if (s_start_color != 0u) { s.blue_start_cmd = 1u; }
        else                     { s.red_start_cmd  = 1u; }
    }

    memcpy(out, &s, sizeof(s));
}

static void host_tx_poll(void)
{
    TickType_t now = xTaskGetTickCount();

    if ((USB_CDC_IsConfigured() == 0u) || (CDC_TransmitBusy_FS() != 0u)) { return; }
    if ((uint32_t)(now - s_tx_tick) < (uint32_t)pdMS_TO_TICKS(HOST_STATUS_TX_MS)) { return; }

    host_build_status(s_tx_buf);
    if (CDC_Transmit_FS(s_tx_buf, (uint16_t)HOST_STAT_PKT_SIZE) == USBD_OK)
    {
        s_tx_tick = now;
    }
}

/* ------------------------------------------------------------------ */
/* 安全                                                                */
/* ------------------------------------------------------------------ */
static uint8_t host_wd_update(uint32_t now)
{
    if (s_wd_inited == 0u) { return 0u; }

    if ((g_host_vel.valid != 0u) &&
        ((uint32_t)(now - g_host_vel.last_rx_tick) >= HOST_WD_TIMEOUT_MS) &&
        (g_host_timeout == 0u))
    {
        g_host_timeout = 1u;
        g_host_timeout_cnt++;
    }

    return ((g_host_estop != 0u) ||
            ((g_host_vel.valid != 0u) && (g_host_timeout != 0u))) ? 1u : 0u;
}

uint8_t UsbUpper_WatchdogTick1ms(void)
{
    return host_wd_update(HAL_GetTick());
}

uint8_t UsbUpper_GetVelocitySnapshot(HostVelocitySnapshot_t *out)
{
    uint32_t primask;

    if (out == NULL) { return 0u; }

    primask = __get_PRIMASK();
    __disable_irq();
    out->velocity.vx           = g_host_vel.vx;
    out->velocity.vy           = g_host_vel.vy;
    out->velocity.omega        = g_host_vel.omega;
    out->velocity.sequence     = g_host_vel.sequence;
    out->velocity.last_rx_tick = g_host_vel.last_rx_tick;
    out->velocity.valid        = g_host_vel.valid;
    out->estop                 = g_host_estop;
    out->timeout               = g_host_timeout;
    __set_PRIMASK(primask);
    return 1u;
}

uint8_t Chassis_HostUnsafe(const HostVelocitySnapshot_t *host, uint32_t now)
{
    return ((host->estop != 0u) ||
            ((host->velocity.valid != 0u) &&
             ((host->timeout != 0u) ||
              ((uint32_t)(now - host->velocity.last_rx_tick) >= HOST_WD_TIMEOUT_MS)))) ? 1u : 0u;
}

/* TIM1 调用：一次 unsafe 转换只调度一轮，邮箱满则逐 tick 重试。
   HAL_OK 只代表提交到 CAN 邮箱，零电流不是制动、也不代表物理即时停车。 */
void Chassis_HostStopFromISR(uint8_t unsafe)
{
    uint8_t i;

    if (chassis_src_host == 0u) { unsafe = 0u; }

    if (unsafe == 0u)
    {
        s_host_unsafe = 0u;
        s_host_stop_pending = 0u;
        return;
    }
    if (s_host_unsafe == 0u)
    {
        s_host_unsafe = 1u;
        s_host_stop_pending = (uint8_t)((1u << SWERVE_COUNT) - 1u);
    }

    for (i = 0u; i < SWERVE_COUNT; i++)
    {
        uint8_t bit = (uint8_t)(1u << i);
        VESC_t *drive = &swerve[i].drive;

        if ((s_host_stop_pending & bit) == 0u) { continue; }
        if ((s_drive_configured == 0u) || (drive->hcan == NULL) ||
            (drive->motor_id == 0u) ||
            (drive->hcan->State != HAL_CAN_STATE_LISTENING))
        {
            continue;
        }
        if (VESC_SetCurrent(drive, 0.0f) == HAL_OK)
        {
            s_host_stop_pending &= (uint8_t)~bit;
        }
    }
}

/* 包住一次快照检查和一次非阻塞提交，避免 TIM1 与任务抢同一 CAN 邮箱。 */
void Chassis_SendDriveCurrent(uint8_t index)
{
    HostVelocitySnapshot_t host;
    uint32_t primask;
    VESC_t *drive = &swerve[index].drive;

    primask = __get_PRIMASK();
    __disable_irq();
    (void)UsbUpper_GetVelocitySnapshot(&host);
    if (((chassis_src_host == 0u) || (Chassis_HostUnsafe(&host, HAL_GetTick()) == 0u)) &&
        (s_drive_configured != 0u) && (drive->hcan != NULL) &&
        (drive->motor_id != 0u) &&
        (drive->hcan->State == HAL_CAN_STATE_LISTENING))
    {
        (void)VESC_SetCurrent(drive, swerve[index].drive_current);
    }
    __set_PRIMASK(primask);
}

/* ------------------------------------------------------------------ */
/* 发车 / 任务 / 初始化                                                */
/* ------------------------------------------------------------------ */
void UsbUpper_SetStartState(uint8_t start)
{
    s_start_state = (start != 0u) ? 1u : 0u;
}

uint8_t UsbUpper_GetStartState(void)
{
    return (uint8_t)s_start_state;
}

void UsbUpper_SetStartColor(uint8_t blue)
{
    s_start_color = (blue != 0u) ? 1u : 0u;
}

void UsbUpper_OnUsbTxComplete(void)
{
    /* 24 字节状态包定周期发送，完成中断无需额外动作 */
}

static void UsbUpper_Task(void *argument)
{
    uint8_t inited = 0u;

    (void)argument;

    for (;;)
    {
        if ((inited == 0u) && (USB_CDC_IsConfigured() != 0u))
        {
            if (USB_CDC_Init(UsbUpper_OnUsbRx, NULL, NULL) == pdPASS)
            {
                inited = 1u;
            }
        }

        UsbUpper_SetStartState((g_host_start_override != 0u) ? 1u : 0u);

        if (inited != 0u)
        {
            host_tx_poll();
        }

        vTaskDelay(pdMS_TO_TICKS(HOST_TASK_PERIOD_MS));
    }
}

void UsbUpper_Init(void)
{
    g_host_vel.vx           = 0.0f;
    g_host_vel.vy           = 0.0f;
    g_host_vel.omega        = 0.0f;
    g_host_vel.sequence     = 0u;
    g_host_vel.last_rx_tick = 0u;
    g_host_vel.valid        = 0u;

    g_host_ctrl.mode         = 0u;
    g_host_ctrl.action       = 0u;
    g_host_ctrl.climb_height = 0u;
    g_host_ctrl.pump         = 0u;
    g_host_ctrl.retry_cmd    = 0u;

    g_host_estop        = 0u;
    g_host_timeout      = 0u;
    g_host_rx_ok        = 0u;
    g_host_rx_bad       = 0u;
    g_host_timeout_cnt  = 0u;

    s_fill        = 0u;
    s_start_state = 0u;
    s_start_color = 0u;
    s_tx_tick     = 0u;
    s_wd_inited   = 1u;

    Laser_Init();

    configASSERT(xTaskCreate(UsbUpper_Task, "usb_upper", 256, NULL, 3, NULL) == pdPASS);
}
