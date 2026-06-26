/**
 * @file state_watch.hpp
 * @brief 设备在线状态监视器
 *
 * 通过定时检查设备数据更新时间戳判断设备是否在线。
 * 当设备超过设定时间阈值未更新数据时，判定为离线。
 * 用于电机断联检测，保证系统安全。
 */
#ifndef STATE_WATCH_HPP
#define STATE_WATCH_HPP

#include "main.h"

namespace BSP::WATCH_STATE
{
    /**
     * @brief 设备状态枚举
     * 注意：OFFLINE=1, ONLINE=0 是特意设计的，便于位运算判断
     */
    enum class Status
    {
        OFFLINE = 1,  // 设备离线状态
        ONLINE = 0    // 设备在线状态
    };

    /**
     * @brief 设备在线状态监视器
     *
     * 工作原理：
     * - 设备收到数据时调用 UpdateLastTime() 记录时间戳
     * - 周期性调用 UpdateTime() + CheckStatus() 判断是否超时
     * - 超时则标记为 OFFLINE，恢复则标记为 ONLINE
     */
    class StateWatch
    {
        public:
            ~StateWatch() = default;

            // 默认构造：超时阈值 100ms
            StateWatch() : timeout_ms_(100), update_time_(0), last_update_time_(0), status_(Status::OFFLINE) {}

            // 指定超时阈值构造
            StateWatch(uint32_t TimeThreshold)
                : timeout_ms_(TimeThreshold), update_time_(0), last_update_time_(0), status_(Status::OFFLINE) {}

            // 更新当前时间（检查前调用）
            void UpdateTime();

            // 更新上次数据时间（收到数据时调用）
            void UpdateLastTime();

            // 检查设备状态（比较时间差，更新在线/离线）
            void CheckStatus();

            // 获取设备当前状态
            Status GetStatus() const { return status_; }

            // 获取超时时间阈值（毫秒）
            uint32_t GetTimeout() const { return timeout_ms_; }

        private:
            uint32_t TimeThreshold_;        // 当前时间差（计算中间量）
            uint32_t timeout_ms_;           // 超时时间阈值（毫秒）
            uint32_t update_time_;          // 当前检查时间
            uint32_t last_update_time_;     // 上次数据更新时间
            Status status_;                 // 当前设备状态
    };
}

#endif
