/**
 * @file CommTask.cpp
 * @brief 板间通信任务接口（C++ → C 桥接）
 *
 * 提供 C 接口函数，让 freertos.c（C 文件）能够调用 C++ 类
 */

#include "BoardComm.hpp"

extern "C" {

/**
 * @brief 板间通信更新（C 接口）
 *
 * 在 FreeRTOS CommTask 任务中调用
 * 职责：
 *   1. 更新云台连接状态（超时检测）
 *   2. 发送底盘数据到云台（裁判系统数据）
 */
void CommTask_Update(void)
{
    BoardComm::gimbal_to_chassis.Update();
    BoardComm::chassis_to_gimbal.Transmit();
}

} // extern "C"