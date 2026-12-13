/**
  ******************************************************************************
  * @file    upper_mech.c
  * @brief   BR 机器人上部机构（主站侧）实现
  ******************************************************************************
  */

#include "upper_mech.h"
#include "rs485.h"

#define UPPER_SLAVE_NUM        2u
#define UPPER_POLL_MS          20u     /* 轮询周期 */
#define UPPER_RX_TIMEOUT_MS    8u      /* 单块从板等待反馈超时 */

TaskHandle_t Upper_Task_Handle;

static const uint8_t s_slave_addr[UPPER_SLAVE_NUM] = {
    UPPER_ADDR_GRIP_FIRST,
    UPPER_ADDR_BLOCK_ARM,
};

static volatile uint8_t s_target[UPPER_SLAVE_NUM];   /* 待下发的动作字 */
static volatile uint8_t s_state[UPPER_SLAVE_NUM];    /* 从板回的状态字 */
static volatile uint8_t s_online[UPPER_SLAVE_NUM];   /* 在线标志 */

static uint8_t Upper_Index(uint8_t addr)
{
    for (uint8_t i = 0; i < UPPER_SLAVE_NUM; i++)
    {
        if (s_slave_addr[i] == addr) return i;
    }
    return UPPER_SLAVE_NUM;
}

void Upper_Init(void)
{
    RS485_Init(RS485_ROLE_MASTER, RS485_ADDR_MASTER);
}

void Upper_Task(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();

    (void)pvParameters;

    for (;;)
    {
        for (uint8_t i = 0; i < UPPER_SLAVE_NUM; i++)
        {
            uint8_t tx = s_target[i];
            uint8_t rx = 0u;
            uint8_t n  = 1u;

            if (RS485_Xfer(s_slave_addr[i], UPPER_CMD_ACTION,
                           &tx, 1u, &rx, &n, UPPER_RX_TIMEOUT_MS) == 0)
            {
                s_state[i]  = rx;
                s_online[i] = 1u;
            }
            else
            {
                s_online[i] = 0u;
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(UPPER_POLL_MS));
    }
}

void Upper_SetAction(uint8_t addr, UpperAction_t act)
{
    uint8_t i = Upper_Index(addr);

    if (i < UPPER_SLAVE_NUM)
    {
        s_target[i] = (uint8_t)act;
    }
}

UpperAction_t Upper_GetState(uint8_t addr)
{
    uint8_t i = Upper_Index(addr);

    return (i < UPPER_SLAVE_NUM) ? (UpperAction_t)s_state[i] : UPPER_ACT_IDLE;
}

uint8_t Upper_IsOnline(uint8_t addr)
{
    uint8_t i = Upper_Index(addr);

    return (i < UPPER_SLAVE_NUM) ? s_online[i] : 0u;
}
