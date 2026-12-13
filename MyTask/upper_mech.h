/**
  ******************************************************************************
  * @file    upper_mech.h
  * @brief   BR 机器人上部机构（主站侧）
  *
  * 通过 RS485 轮询两块从板：
  *     Block_Manipulator 0x01   多动作机械臂
  *     GripFirstBlock    0x02   只有一个转向动作
  *
  * 主站下发一个动作字，从板执行后回一个状态字。
  * 底层协议在 485lib/rs485.c，本模块只做轮询和状态缓存。
  ******************************************************************************
  */

#ifndef __UPPER_MECH_H__
#define __UPPER_MECH_H__

#include "Task_Init.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- 从板地址 ---------------- */

#define UPPER_ADDR_BLOCK_ARM     0x01u   /* Block_Manipulator */
#define UPPER_ADDR_GRIP_FIRST    0x02u   /* GripFirstBlock   */

/* ---------------- 命令字 ---------------- */

#define UPPER_CMD_ACTION         0x01u

/* Block_Manipulator（0x01）的动作字，和从板 BR_get_score_state_t 一一对应 */
typedef enum
{
    UPPER_BLOCK_IDLE = 0,
    UPPER_BLOCK_UP_67,           /* 1 */
    UPPER_BLOCK_DOWN_67,         /* 2 */
    UPPER_BLOCK_UP_45,           /* 3 */
    UPPER_BLOCK_DOWN_45,         /* 4 */
    UPPER_BLOCK_PULL_APART_3,    /* 5 */
    UPPER_BLOCK_RETRACT_3,       /* 6 */
    UPPER_BLOCK_TURN_12,         /* 7 */
    UPPER_BLOCK_TURN_BACK_12,    /* 8 */
} UpperBlockAct_t;

/* GripFirstBlock（0x02）只有这一个动作：
   send_rad[0] = turn_rad[0] + 180.0f; */
#define UPPER_GRIP_ACT_TURN      0x01u

extern TaskHandle_t Upper_Task_Handle;

/**
 * @brief 初始化主站 RS485（内部调用 RS485_Init）
 * @note  必须在 Upper_Task 启动前调用
 */
void Upper_Init(void);

/**
 * @brief 轮询任务：周期给两块从板下发动作字并收状态字
 * @param[in] pvParameters 未使用
 */
void Upper_Task(void *pvParameters);

/**
 * @brief 设置某块从板的目标动作
 * @param[in] addr 从板地址 UPPER_ADDR_xxx
 * @param[in] act  动作字：
 *                 Block_Manipulator 用 UpperBlockAct_t
 *                 GripFirstBlock    用 UPPER_GRIP_ACT_TURN
 * @note  只改目标，真正的下发由 Upper_Task 下一轮完成
 */
void Upper_SetAction(uint8_t addr, uint8_t act);

/**
 * @brief 读回从板最近一次上报的状态字
 * @param[in] addr 从板地址
 * @return 状态字，未通信过返回 0
 */
uint8_t Upper_GetState(uint8_t addr);

/**
 * @brief 从板是否在线
 * @param[in] addr 从板地址
 * @return 1=在线，0=离线
 */
uint8_t Upper_IsOnline(uint8_t addr);

#ifdef __cplusplus
}
#endif

#endif /* __UPPER_MECH_H__ */
