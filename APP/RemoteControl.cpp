/**
 * @file RemoteControl.cpp
 * @brief 遥控器速度映射实现
 *
 * 将 DR16 遥控器摇杆值映射到底盘速度。
 *
 * 映射流程：
 * 1. 检查遥控器在线状态
 * 2. 读取摇杆值并应用死区
 * 3. 乘以最大速度参数
 * 4. 更新到 Wheel_Data.vx/vy/vw
 *
 * 安全保护：
 * - 遥控器离线时，底盘速度清零
 * - 摇杆死区处理，消除漂移
 *
 * 调试方法：
 * - Watch 中观察 Remote_Data.channel[0~3]（摇杆值）
 * - Watch 中观察 Wheel_Data.vx/vy/vw（底盘目标速度）
 * - Watch 中修改 Remote_Params.max_vx/vy/vw（最大速度）
 * - Watch 中修改 Remote_Params.dead_zone（死区）
 */
#include "RemoteControl.hpp"
#include "../BSP/Remote/DR16.hpp"
#include "Variable.hpp"

// 全局遥控器速度映射实例
RemoteControl_t RemoteControl;

void RemoteControl_t::MapToChassis()
{
    // 检查遥控器在线状态
    if (!DR16.IsOnline())
    {
        // 遥控器离线：底盘速度清零（安全保护）
        Wheel_Data.vx = 0;
        Wheel_Data.vy = 0;
        Wheel_Data.vw = 0;
        return;
    }

    // 读取摇杆值
    float ch0 = Remote_Data.channel[0];  // 右摇杆水平
    float ch1 = Remote_Data.channel[1];  // 右摇杆垂直
    float ch2 = Remote_Data.channel[2];  // 左摇杆水平

    // 死区处理
    ch0 = ApplyDeadZone(ch0, Remote_Params.dead_zone);
    ch1 = ApplyDeadZone(ch1, Remote_Params.dead_zone);
    ch2 = ApplyDeadZone(ch2, Remote_Params.dead_zone);

    // 速度映射（遥控器坐标系）
    // 右摇杆垂直 → vx_raw（前进/后退）
    // 右摇杆水平 → vy_raw（左移/右移）
    // 左摇杆水平 → vw（旋转）
    float vx_raw = ch1 * Remote_Params.max_vx;
    float vy_raw = ch0 * Remote_Params.max_vy;

    // 坐标系旋转：逆时针旋转 90 度 + 左右修正
    // new_vx = old_vy（取反修正左右方向）
    // new_vy = old_vx
    Wheel_Data.vx = vy_raw;
    Wheel_Data.vy = vx_raw;
    Wheel_Data.vw = ch2 * Remote_Params.max_vw;
}

float RemoteControl_t::ApplyDeadZone(float value, float dead_zone)
{
    // 死区处理：|value| < dead_zone 时返回 0
    if (value > -dead_zone && value < dead_zone)
    {
        return 0.0f;
    }
    return value;
}
