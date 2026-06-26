/**
 * @file state_watch.cpp
 * @brief 设备在线状态监视器实现
 *
 * 通过 HAL_GetTick() 获取系统毫秒时间戳，比较时间差判断在线状态。
 * 处理了 32 位计数器回绕（约 49 天溢出）的情况。
 */
#include "state_watch.hpp"

namespace BSP::WATCH_STATE
{

// 更新当前时间为系统滴答
void StateWatch::UpdateTime()
{
    update_time_ = HAL_GetTick();
}

// 更新上次数据更新时间（收到有效数据时调用）
void StateWatch::UpdateLastTime()
{
    last_update_time_ = HAL_GetTick();
}

/**
 * @brief 检查设备状态
 *
 * 比较当前时间与上次更新时间的差值：
 * - 处理 32 位计数器回绕（update_time_ < last_update_time_ 表示溢出）
 * - 差值 >= 阈值则离线，否则在线
 */
void StateWatch::CheckStatus()
{
    // 处理计时器溢出回绕情况
    if (update_time_ < last_update_time_)
    {
        // 时间已溢出，从 0 重新计数
        TimeThreshold_ = update_time_ + (0xFFFFFFFF - last_update_time_);
    }
    else
    {
        TimeThreshold_ = update_time_ - last_update_time_;
    }

    // 超时判断
    if (TimeThreshold_ >= timeout_ms_)
    {
        if (status_ == Status::ONLINE)
        {
            status_ = Status::OFFLINE;
        }
    }
    else
    {
        if (status_ == Status::OFFLINE)
        {
            status_ = Status::ONLINE;
        }
    }
}

} // namespace BSP::WATCH_STATE
