/**
 * @file    laser.h
 * @brief   激光测距模块（当前为空壳，仅提供接口占位）
 * @note    上行状态包 StatusPacket_t 需要 3 路测距：
 *            distance_head  车头
 *            distance_tail  车尾
 *            distance_grasp 抓爪
 *          目前外设尚未接入，全部返回 0。
 *          接入时只改 laser.c，usb_upper.c 不用动。
 */
#ifndef __LASER_H__
#define __LASER_H__

#include <stdint.h>

/* 返回值约定：有效距离 (mm)；未就绪 / 读取失败返回 0 */
#define LASER_INVALID_MM    0u

/**
 * @brief 初始化激光测距（当前无外设，空实现）
 * @note  在 UsbUpper_Init() 中调用一次
 */
void Laser_Init(void);

/** @brief 车头测距 (mm) */
uint16_t Laser_GetHead_mm(void);

/** @brief 车尾测距 (mm) */
uint16_t Laser_GetTail_mm(void);

/** @brief 抓爪测距 (mm) */
uint16_t Laser_GetGrasp_mm(void);

#endif /* __LASER_H__ */
