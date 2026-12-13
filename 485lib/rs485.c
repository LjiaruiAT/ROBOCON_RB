/**
  ******************************************************************************
  * @file    rs485.c
  * @brief   RS485 板间通信协议层实现
  *
  * 收发模型：
  *     发送：阻塞发送 + 等 TC 标志 + 拉低 DE，一次发完再切回接收
  *     接收：DMA 搬数据 + IDLE 中断判帧尾 + 二值信号量唤醒任务
  *
  * 硬件初始化、中断入口全部由工程自己的 CubeMX 生成代码负责，
  * 本文件只做协议和时序，不定义任何 xxx_IRQHandler。
  ******************************************************************************
  */

#include "rs485.h"
#include "usart.h"
#include <string.h>

/* ---------------- 硬件引用 ---------------- */

/* huart1 由工程 usart.c 定义、usart.h 声明。
   这里统一用 huart1.hdmarx 访问 DMA 句柄，不直接引用 hdma_xxx 变量名，
   这样从板工程即使 DMA 句柄命名不同也不用改库。 */

/* ---------------- 内部状态 ---------------- */

static uint8_t           s_rx_dma_buf[RS485_RX_BUF_SIZE];
static volatile uint16_t s_rx_isr_len;
static SemaphoreHandle_t s_rx_sem;

static uint8_t           s_acc[RS485_RX_BUF_SIZE];   /* 解析累积缓冲 */
static uint16_t          s_acc_len;

typedef struct
{
    uint8_t  addr;
    uint8_t  used;
    uint32_t last_tick;
} RS485Slot_t;

static RS485Slot_t s_slots[RS485_MAX_SLAVES];
static RS485Role_t s_role;
static uint8_t     s_self_addr;
static uint32_t    s_rx_cnt;
static uint32_t    s_err_cnt;

/* ---------------- 组帧 / 解帧 ---------------- */

/**
 * @brief CRC16-CCITT-FALSE，多项式 0x1021，初值 0xFFFF
 */
static uint16_t RS485_Crc16(const uint8_t *p, uint16_t n)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i;
    uint8_t  b;

    for (i = 0u; i < n; i++)
    {
        crc ^= (uint16_t)((uint16_t)p[i] << 8);
        for (b = 0u; b < 8u; b++)
        {
            if ((crc & 0x8000u) != 0u)
            {
                crc = (uint16_t)((uint16_t)(crc << 1) ^ 0x1021u);
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

/**
 * @brief 组帧，返回帧长度，参数错返回 -1
 */
static int RS485_Pack(uint8_t *out, uint8_t addr, uint8_t cmd,
                      const uint8_t *data, uint8_t len)
{
    uint16_t crc;

    if ((out == NULL) || (len > RS485_MAX_PAYLOAD))
    {
        return -1;
    }

    out[0] = RS485_HEAD;
    out[1] = addr;
    out[2] = cmd;
    out[3] = len;

    if ((len != 0u) && (data != NULL))
    {
        memcpy(&out[4], data, len);
    }

    crc = RS485_Crc16(&out[1], (uint16_t)(3u + len));
    out[4u + len] = (uint8_t)(crc >> 8);
    out[5u + len] = (uint8_t)(crc & 0xFFu);
    out[6u + len] = RS485_TAIL;

    return (int)(RS485_OVERHEAD + len);
}

/**
 * @brief 从累积缓冲里切一帧出来
 * @return 0=切到一帧，1=数据不够，继续等
 * @note   CRC 错、尾字节错、长度非法都只丢掉当前帧头往后找，不丢整个缓冲
 */
static int RS485_Parse(uint8_t *addr, uint8_t *cmd, uint8_t *data, uint8_t *len)
{
    uint16_t i = 0u;

    while (i < s_acc_len)
    {
        uint8_t  plen;
        uint16_t need;
        uint16_t crc_rx;
        uint16_t crc_calc;

        if (s_acc[i] != RS485_HEAD)
        {
            i++;
            continue;
        }

        /* 连 LEN 都还没收到 */
        if ((uint16_t)(s_acc_len - i) < 4u)
        {
            break;
        }

        plen = s_acc[i + 3u];
        if (plen > RS485_MAX_PAYLOAD)
        {
            i++;
            continue;
        }

        need = (uint16_t)(RS485_OVERHEAD + plen);
        if ((uint16_t)(s_acc_len - i) < need)
        {
            break;                      /* 帧还没收全，等下一批 */
        }

        crc_rx   = (uint16_t)(((uint16_t)s_acc[i + 4u + plen] << 8) |
                               (uint16_t)s_acc[i + 5u + plen]);
        crc_calc = RS485_Crc16(&s_acc[i + 1u], (uint16_t)(3u + plen));

        if ((crc_rx != crc_calc) || (s_acc[i + 6u + plen] != RS485_TAIL))
        {
            i++;
            continue;                   /* 帧头是假的，跳到下一个字节重新找 */
        }

        *addr = s_acc[i + 1u];
        *cmd  = s_acc[i + 2u];
        *len  = plen;
        if ((plen != 0u) && (data != NULL))
        {
            memcpy(data, &s_acc[i + 4u], plen);
        }

        /* 消费掉这一帧，剩下的往前挪 */
        i = (uint16_t)(i + need);
        if (i < s_acc_len)
        {
            memmove(s_acc, &s_acc[i], (size_t)(s_acc_len - i));
        }
        s_acc_len = (uint16_t)(s_acc_len - i);

        s_rx_cnt++;
        return 0;
    }

    /* 没切出完整帧，把扫过的垃圾字节清掉，保留可能不完整的尾帧 */
    if (i > 0u)
    {
        if (i < s_acc_len)
        {
            memmove(s_acc, &s_acc[i], (size_t)(s_acc_len - i));
        }
        s_acc_len = (uint16_t)(s_acc_len - i);
    }

    return 1;
}

/* ---------------- 接收 ---------------- */

/**
 * @brief 重新挂一次 DMA 接收
 * @note  调用前必须先 HAL_UART_DMAStop()
 */
static void RS485_StartRx(void)
{
    s_rx_isr_len = 0u;

    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_rx_dma_buf, RS485_RX_BUF_SIZE) != HAL_OK)
    {
        s_err_cnt++;
    }
}

/* ---------------- 主站从站表 ---------------- */

static void RS485_SlotUpdate(uint8_t addr)
{
    uint8_t i;
    uint8_t free_idx = RS485_MAX_SLAVES;

    for (i = 0u; i < RS485_MAX_SLAVES; i++)
    {
        if ((s_slots[i].used != 0u) && (s_slots[i].addr == addr))
        {
            s_slots[i].last_tick = HAL_GetTick();
            return;
        }
        if ((s_slots[i].used == 0u) && (free_idx == RS485_MAX_SLAVES))
        {
            free_idx = i;
        }
    }

    if (free_idx < RS485_MAX_SLAVES)
    {
        s_slots[free_idx].used      = 1u;
        s_slots[free_idx].addr      = addr;
        s_slots[free_idx].last_tick = HAL_GetTick();
    }
}

/* ---------------- 对外接口 ---------------- */

void RS485_Init(RS485Role_t role, uint8_t self_addr)
{
    s_role      = role;
    s_self_addr = self_addr;

    RS485_Reset();

    /* DE 引脚由工程 MX_GPIO_Init() 配成推挽输出，这里只保证初始为接收态 */
    HAL_GPIO_WritePin(RS485_DE_PORT, RS485_DE_PIN, GPIO_PIN_RESET);

    /* 接收信号量必须在挂 DMA 之前建好 */
    if (s_rx_sem == NULL)
    {
        s_rx_sem = xSemaphoreCreateBinary();
    }

    RS485_StartRx();
}

void RS485_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    BaseType_t woken = pdFALSE;

    if ((huart == NULL) || (huart->Instance != RS485_UART))
    {
        return;
    }
    if (size == 0u)
    {
        return;
    }
    if (size > RS485_RX_BUF_SIZE)
    {
        size = RS485_RX_BUF_SIZE;
    }

    /* 先关 IDLE，等任务重挂接收时再打开，避免重复进中断 */
    __HAL_UART_DISABLE_IT(huart, UART_IT_IDLE);

    s_rx_isr_len = size;

    if (s_rx_sem != NULL)
    {
        xSemaphoreGiveFromISR(s_rx_sem, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

void RS485_ErrorCallback(UART_HandleTypeDef *huart)
{
    if ((huart == NULL) || (huart->Instance != RS485_UART))
    {
        return;
    }

    (void)HAL_UART_DMAStop(huart);

    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);

    s_err_cnt++;

    RS485_StartRx();
}

void RS485_Reset(void)
{
    s_acc_len    = 0u;
    s_rx_isr_len = 0u;
    s_rx_cnt     = 0u;
    s_err_cnt    = 0u;

    memset(s_slots, 0, sizeof(s_slots));
    memset(s_acc, 0, sizeof(s_acc));
}

int RS485_Send(uint8_t addr, uint8_t cmd, const uint8_t *data, uint8_t len)
{
    uint8_t  frame[RS485_FRAME_MAX];
    uint32_t guard = 100000u;
    int      n;

    n = RS485_Pack(frame, addr, cmd, data, len);
    if (n <= 0)
    {
        return -1;
    }

    /* 发送期间不接收，避免把自己的帧当成回包 */
    (void)HAL_UART_DMAStop(&huart1);
    __HAL_UART_DISABLE_IT(&huart1, UART_IT_IDLE);

    HAL_GPIO_WritePin(RS485_DE_PORT, RS485_DE_PIN, GPIO_PIN_SET);

    if (HAL_UART_Transmit(&huart1, frame, (uint16_t)n, RS485_TX_TIMEOUT_MS) != HAL_OK)
    {
        HAL_GPIO_WritePin(RS485_DE_PORT, RS485_DE_PIN, GPIO_PIN_RESET);
        RS485_StartRx();
        s_err_cnt++;
        return -2;
    }

    /* 等最后一个字节移出移位寄存器再释放总线，否则尾字节会被切掉 */
    while ((__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) == RESET) && (guard-- > 0u))
    {
    }

    HAL_GPIO_WritePin(RS485_DE_PORT, RS485_DE_PIN, GPIO_PIN_RESET);

    RS485_StartRx();
    return 0;
}

int RS485_Recv(uint8_t *addr, uint8_t *cmd, uint8_t *data, uint8_t *len,
               uint32_t timeout_ms)
{
    TickType_t start;
    TickType_t limit;

    if ((s_rx_sem == NULL) || (addr == NULL) || (cmd == NULL) || (len == NULL))
    {
        return -1;
    }

    start = xTaskGetTickCount();
    limit = pdMS_TO_TICKS(timeout_ms);

    for (;;)
    {
        TickType_t elapsed = xTaskGetTickCount() - start;
        uint16_t   n;

        if (elapsed >= limit)
        {
            return -2;
        }

        if (xSemaphoreTake(s_rx_sem, limit - elapsed) != pdTRUE)
        {
            return -2;
        }

        (void)HAL_UART_DMAStop(&huart1);

        n            = s_rx_isr_len;
        s_rx_isr_len = 0u;
        if (n > RS485_RX_BUF_SIZE)
        {
            n = RS485_RX_BUF_SIZE;
        }

        if (n > 0u)
        {
            if (((uint32_t)s_acc_len + (uint32_t)n) > (uint32_t)sizeof(s_acc))
            {
                s_acc_len = 0u;
                s_err_cnt++;
            }
            memcpy(&s_acc[s_acc_len], s_rx_dma_buf, n);
            s_acc_len = (uint16_t)(s_acc_len + n);
        }

        RS485_StartRx();

        if (RS485_Parse(addr, cmd, data, len) == 0)
        {
            return 0;
        }
        /* 还没凑够一帧，继续等剩下的字节 */
    }
}

int RS485_Xfer(uint8_t addr, uint8_t cmd,
               const uint8_t *tx, uint8_t tx_len,
               uint8_t *rx, uint8_t *rx_len, uint32_t timeout_ms)
{
    uint8_t r_addr;
    uint8_t r_cmd;
    uint8_t r_len;
    uint8_t buf[RS485_MAX_PAYLOAD];
    int     r;

    if (RS485_Send(addr, cmd, tx, tx_len) != 0)
    {
        return -1;
    }

    r = RS485_Recv(&r_addr, &r_cmd, buf, &r_len, timeout_ms);
    if (r != 0)
    {
        s_err_cnt++;
        return -2;
    }

    /* 从板回帧时 ADDR 填的是目的地址，也就是主站地址 */
    if (r_addr != RS485_ADDR_MASTER)
    {
        s_err_cnt++;
        return -3;
    }

    RS485_SlotUpdate(addr);

    if ((rx != NULL) && (rx_len != NULL))
    {
        uint8_t n = (r_len < *rx_len) ? r_len : *rx_len;
        memcpy(rx, buf, n);
        *rx_len = n;
    }

    return 0;
}

int RS485_SlaveStep(RS485SlaveHandler_t handler, uint32_t timeout_ms)
{
    uint8_t addr;
    uint8_t cmd;
    uint8_t len;
    uint8_t req[RS485_MAX_PAYLOAD];
    uint8_t resp[RS485_MAX_PAYLOAD];
    uint8_t resp_len = 0u;
    int     r;

    if (s_role != RS485_ROLE_SLAVE)
    {
        return -5;
    }

    r = RS485_Recv(&addr, &cmd, req, &len, timeout_ms);
    if (r != 0)
    {
        return -2;
    }

    /* 广播帧只处理不回复，别的地址直接丢掉 */
    if ((addr != s_self_addr) && (addr != RS485_ADDR_BROADCAST))
    {
        return -3;
    }

    if (handler == NULL)
    {
        return -4;
    }

    if (handler(cmd, req, len, resp, &resp_len) != 0u)
    {
        if (RS485_Send(RS485_ADDR_MASTER, cmd, resp, resp_len) != 0)
        {
            return -6;
        }
    }

    return 0;
}

uint8_t RS485_IsOnline(uint8_t addr)
{
    uint8_t i;

    for (i = 0u; i < RS485_MAX_SLAVES; i++)
    {
        if ((s_slots[i].used != 0u) && (s_slots[i].addr == addr))
        {
            if ((HAL_GetTick() - s_slots[i].last_tick) < RS485_ONLINE_TIMEOUT_MS)
            {
                return 1u;
            }
            return 0u;
        }
    }

    return 0u;
}

uint32_t RS485_GetRxCount(void)
{
    return s_rx_cnt;
}

uint32_t RS485_GetErrCount(void)
{
    return s_err_cnt;
}
