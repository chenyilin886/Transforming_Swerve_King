/**
 * @file RemoteControl.hpp
 * @brief 遥控器速度映射类声明
 *
 * 将 DR16 遥控器摇杆值映射到底盘速度（vx, vy, vw）。
 *
 * 数据流：
 *   Remote_Data.channel[0~3] → RemoteControl.MapToChassis() → Wheel_Data.vx/vy/vw
 *   云台在线时，平移输入会先按当前朝向旋转到车体坐标；小陀螺模式只额外决定 vw
 *
 * 映射关系：
 * - 右摇杆垂直（channel[1]）→ vx（前进/后退）
 * - 右摇杆水平（channel[0]）→ vy（左移/右移）
 * - 左摇杆水平（channel[2]）→ vw（旋转）
 *
 * 安全保护：
 * - 死区处理：摇杆值小于 dead_zone 时输出 0
 * - 离线保护：遥控器离线时输出 0
 *
 * 调试方法：
 * - Watch 中观察 Remote_Data.channel[0~3]（摇杆值）
 * - Watch 中观察 Wheel_Data.vx/vy/vw（底盘目标速度）
 * - Watch 中修改 Remote_Params.max_vx/vy/vw（最大速度）
 * - Watch 中修改 Remote_Params.dead_zone（死区）
 */
#pragma once

#include "../BSP/stdxxx.hpp"

/**
 * @brief 遥控器速度映射类
 *
 * 将遥控器摇杆值映射到底盘速度。
 * 通过全局实例 RemoteControl 调用。
 */
class RemoteControl_t
{
  public:
    /**
     * @brief 遥控器速度映射
     *
     * 将遥控器摇杆值映射到底盘速度，更新到 Wheel_Data.vx/vy/vw。
     *
     * 映射关系：
     * - vx = channel[1] * max_vx（右摇杆垂直 → 前进/后退）
     * - vy = channel[0] * max_vy（右摇杆水平 → 左移/右移）
     * - vw = channel[2] * max_vw（左摇杆水平 → 旋转）
     *
     * 安全保护：
     * - 死区处理：|摇杆值| < dead_zone 时输出 0
     * - 离线保护：遥控器离线时输出 0
     *
     * @note 调用频率：1kHz，在 ChassisTask 中调用
     */
    void MapToChassis();

    /**
     * @brief 死区处理
     * @param value 输入值
     * @param dead_zone 死区阈值
     * @retval 处理后的值（|value| < dead_zone 时返回 0）
     */
    float ApplyDeadZone(float value, float dead_zone);
};

// 全局遥控器速度映射实例
extern RemoteControl_t RemoteControl;
