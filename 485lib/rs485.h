/**
  ******************************************************************************
  * @file    rs485.h
  * @brief   RS485 板间通信协议层（主站下发指令 + 从板回反馈）
  *
  * 分工原则（与 HAL / CubeMX 保持一致）：
  *     - USART1、DMA、NVIC、中断入口全部由各工程自己的 CubeMX 生成代码负责
  *     - 本库只做帧打包、CRC、地址过滤、一问一答时序
  *     - 因此本库不定义任何 xxx_IRQHandler，也不初始化 UART
  *
  * 工程侧需要准备的东西：
  *     1. CubeMX 里开 USART1：PA9=TX / PA10=RX，异步，8N1
  *     2. CubeMX 里给 USART1 加 DMA 接收：DMA2_Stream2 / Channel4，Normal
  *     3. CubeMX 里开 USART1 全局中断和 DMA2_Stream2 全局中断
  *     4. CubeMX 里把 PB14 配成 GPIO_Output，初始电平 Low（485 方向控制）
  *     5. 在工程已有的 HAL_UARTEx_RxEventCallback 里加一行分发：
  *            if (huart->Instance == USART1) { RS485_RxEventCallback(huart, size); return; }
  *     6. 在工程已有的 HAL_UART_ErrorCallback 里加一行分发：
  *            if (huart->Instance == USART1) { RS485_ErrorCallback(huart); return; }
  *
  * 帧格式：
  *    0     1      2     3      4 ... 3+LEN    4+LEN   5+LEN   6+LEN
  *  +-----+------+-----+-----+--------------+-------+-------+-------+
  *  | 5A  | ADDR | CMD | LEN |     DATA     | CRC_H | CRC_L |   A5  |
  *  +-----+------+-----+-----+--------------+-------+-------+-------+
  *   CRC16-CCITT-FALSE，覆盖 ADDR ~ DATA 最后一个字节
  *   ADDR: 0x00 主站  0x01~0xFE 从板  0xFF 广播
  *
  * 主站用法：
  *     RS485_Init(RS485_ROLE_MASTER, RS485_ADDR_MASTER);
  *
  *     uint8_t tx[4] = {1, 2, 3, 4};
  *     uint8_t rx[8];
  *     uint8_t rx_len = sizeof(rx);
  *
  *     if (RS485_Xfer(0x01, 0x10, tx, 4, rx, &rx_len, 20) == 0) {
  *         // 收到 0x01 号从板的反馈，rx_len 字节在 rx[] 里
  *     }
  *     if (RS485_IsOnline(0x01) == 0) {
  *         // 超过 500 ms 没反馈，掉线
  *     }
  *
  * 从板用法：
  *     RS485_Init(RS485_ROLE_SLAVE, 0x01);
  *
  *     static uint8_t MyHandler(uint8_t cmd, const uint8_t *req, uint8_t req_len,
  *                              uint8_t *resp, uint8_t *resp_len)
  *     {
  *         resp[0] = 0x11;
  *         resp[1] = 0x22;
  *         *resp_len = 2;
  *         return 1;              // 返回 1 自动回帧，返回 0 不回
  *     }
  *
  *     for (;;) {
  *         RS485_SlaveStep(MyHandler, 20);
  *     }
  ******************************************************************************
  */

#ifndef __RS485_H__
#define __RS485_H__

#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "semphr.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- 硬件参数 ---------------- */

#define RS485_UART              USART1          /* 由工程 CubeMX 初始化 */
#define RS485_DE_PORT           GPIOB           /* 由工程 MX_GPIO_Init 配成输出 */
#define RS485_DE_PIN            GPIO_PIN_14

/* 波特率在工程的 MX_USART1_UART_Init() 里设置（当前 1 Mbps）。
   示例工程跑过 4 Mbps；MAX1487E 手册上限 2.5 Mbps，先用 1 Mbps 验证。
   两端工程必须一致。 */

#define RS485_RX_BUF_SIZE       64U             /* DMA 接收缓冲，要大于最长帧 */

/* ---------------- 帧参数 ---------------- */

#define RS485_HEAD              0x5Au
#define RS485_TAIL              0xA5u

#define RS485_ADDR_MASTER       0x00u           /* 主站地址 */
#define RS485_ADDR_BROADCAST    0xFFu           /* 广播，从板只处理不回复 */

#define RS485_MAX_PAYLOAD       32u             /* 单帧最大载荷 */
#define RS485_OVERHEAD          7u              /* HEAD+ADDR+CMD+LEN+CRC_H+CRC_L+TAIL */
#define RS485_FRAME_MAX         (RS485_OVERHEAD + RS485_MAX_PAYLOAD)

#define RS485_MAX_SLAVES        8u              /* 主站最多跟踪的从板数量 */
#define RS485_TX_TIMEOUT_MS     20u
#define RS485_ONLINE_TIMEOUT_MS 500u            /* 超过这个时间没反馈判掉线 */

/* ---------------- 类型 ---------------- */

typedef enum
{
    RS485_ROLE_MASTER = 0,      /* 主站：主动下发，等反馈 */
    RS485_ROLE_SLAVE  = 1       /* 从板：等命令，收到后回反馈 */
} RS485Role_t;

/**
 * @brief 从板收到命令后的处理函数
 * @param[in]  cmd      命令字
 * @param[in]  req      命令载荷
 * @param[in]  req_len  命令载荷长度
 * @param[out] resp     反馈缓冲区，容量 RS485_MAX_PAYLOAD
 * @param[out] resp_len 反馈长度
 * @return 1=回帧，0=不回复
 */
typedef uint8_t (*RS485SlaveHandler_t)(uint8_t cmd,
                                       const uint8_t *req, uint8_t req_len,
                                       uint8_t *resp, uint8_t *resp_len);

/* ---------------- 接口 ---------------- */

/**
 * @brief 协议层初始化
 * @param[in] role      主站 / 从板
 * @param[in] self_addr 本机地址：主站填 RS485_ADDR_MASTER，从板填 0x01~0xFE
 * @note  调用前工程必须已完成 MX_USART1_UART_Init()、MX_GPIO_Init()
 */
void RS485_Init(RS485Role_t role, uint8_t self_addr);

/**
 * @brief 在工程的 HAL_UARTEx_RxEventCallback 里调用
 * @param[in] huart 触发回调的串口句柄
 * @param[in] size  本次收到的字节数（HAL 已经算好）
 * @note  内部按 Instance 过滤，不是 USART1 直接返回
 */
void RS485_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size);

/**
 * @brief 在工程的 HAL_UART_ErrorCallback 里调用
 * @param[in] huart 触发回调的串口句柄
 * @note  清错误标志并重新挂接收，避免一次噪声把链路打断
 */
void RS485_ErrorCallback(UART_HandleTypeDef *huart);

/**
 * @brief 发一帧
 * @param[in] addr 目标地址
 * @param[in] cmd  命令字
 * @param[in] data 载荷，可为 NULL
 * @param[in] len  载荷长度，最大 RS485_MAX_PAYLOAD
 * @return 0=成功，-1=参数错，-2=发送失败
 * @note  阻塞发送，发完自动把总线切回接收状态
 */
int RS485_Send(uint8_t addr, uint8_t cmd, const uint8_t *data, uint8_t len);

/**
 * @brief 收一帧（阻塞到收齐或超时）
 * @param[out] addr 来源地址
 * @param[out] cmd  命令字
 * @param[out] data 载荷缓冲区，容量 RS485_MAX_PAYLOAD
 * @param[out] len  载荷长度
 * @param[in]  timeout_ms 超时时间
 * @return 0=收到，-1=未初始化或参数错，-2=超时
 */
int RS485_Recv(uint8_t *addr, uint8_t *cmd, uint8_t *data, uint8_t *len,
               uint32_t timeout_ms);

/**
 * @brief 主站一问一答：发命令给 addr，等它回一帧
 * @param[in]     addr       从板地址
 * @param[in]     cmd        命令字
 * @param[in]     tx         下行载荷，可为 NULL
 * @param[in]     tx_len     下行长度
 * @param[out]    rx         反馈缓冲区，可为 NULL
 * @param[in,out] rx_len     入参为 rx 容量，出参为实际反馈长度
 * @param[in]     timeout_ms 等待反馈超时
 * @return 0=成功，-1=发送失败，-2=等待超时，-3=回帧地址不是主站
 */
int RS485_Xfer(uint8_t addr, uint8_t cmd,
               const uint8_t *tx, uint8_t tx_len,
               uint8_t *rx, uint8_t *rx_len, uint32_t timeout_ms);

/**
 * @brief 从板处理一步：收命令 -> 调 handler -> 需要就回帧
 * @param[in] handler    命令处理函数
 * @param[in] timeout_ms 等待命令超时
 * @return 0=正常，-2=超时，-3=不是给本机的帧，-4=handler 为空，
 *        -5=角色不是从板，-6=回帧失败
 */
int RS485_SlaveStep(RS485SlaveHandler_t handler, uint32_t timeout_ms);

/**
 * @brief 查询从板是否在线（主站用，RS485_Xfer 成功会自动维护）
 * @param[in] addr 从板地址
 * @return 1=在线，0=掉线或从没连上
 */
uint8_t RS485_IsOnline(uint8_t addr);

/** @brief 累计收到的正确帧数 */
uint32_t RS485_GetRxCount(void);

/** @brief 累计错误数（CRC 错、地址不符、超时、串口错误） */
uint32_t RS485_GetErrCount(void);

/** @brief 清空缓冲和统计，重新开始 */
void RS485_Reset(void);

#ifdef __cplusplus
}
#endif

#endif /* __RS485_H__ */
