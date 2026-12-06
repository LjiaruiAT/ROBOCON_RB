/**
 * @file    laser.c
 * @brief   激光测距模块实现（当前为空壳）
 * @note    三路测距外设均未接入，接口先占位，返回值恒为 LASER_INVALID_MM。
 *
 *          接入时在此实现即可，usb_upper.c 的调用点无需修改：
 *            1. Laser_Init() 里完成 UART/I2C/定时器初始化
 *            2. 三路 Get 函数返回最新一帧距离 (mm)
 *            3. 读取失败或未就绪时返回 LASER_INVALID_MM，不要返回随机值
 */
#include "laser.h"

void Laser_Init(void)
{
    /* TODO: 接入激光测距外设后在此初始化 */
}

uint16_t Laser_GetHead_mm(void)
{
    /* TODO: 车头激光测距 */
    return (uint16_t)LASER_INVALID_MM;
}

uint16_t Laser_GetTail_mm(void)
{
    /* TODO: 车尾激光测距 */
    return (uint16_t)LASER_INVALID_MM;
}

uint16_t Laser_GetGrasp_mm(void)
{
    /* TODO: 抓爪激光测距（外设尚未加入） */
    return (uint16_t)LASER_INVALID_MM;
}
