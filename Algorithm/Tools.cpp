/**
 * @file Tools.cpp
 * @brief 工具类实现（舵轮底盘专用）
 *
 * 提供舵轮角度控制所需的工具函数实现：
 * - clamp：限幅函数
 * - NormalizeAngle：角度归一化到 [0, 360)
 * - MinAnglePath：最短路径选择
 * - ZeroCrossingProcessing：跨零处理
 */
#include "Tools.hpp"

// 全局工具实例
Tools_t Tools;

/**
 * @brief 限幅函数
 *
 * 将输入值限制在 [miniValue, maxValue] 范围内。
 * 用于 PID 输出限幅、电流下发限幅等。
 *
 * @param value 输入值
 * @param maxValue 最大值
 * @param miniValue 最小值
 * @retval 限幅后的值
 */
float Tools_t::clamp(float value, float maxValue, float miniValue)
{
    if (value < miniValue)
        return miniValue;
    else if (value > maxValue)
        return maxValue;

    return value;
}

/**
 * @brief 角度归一化到 [0, 360)
 *
 * 实现原理：
 * - 使用 fmod 函数取余数，将角度映射到 [-360, 360]
 * - 如果结果为负，加上 360 使其变为正
 * - 最终范围 [0, 360)
 *
 * 为什么这样做：
 * - 舵向角度传感器输出可能超出 [0, 360)（如多圈累积）
 * - PID 计算需要标准化的角度输入
 * - 避免角度跳变导致控制异常
 *
 * @param angle 输入角度（度）
 * @retval 归一化后的角度 [0, 360)
 */
float Tools_t::NormalizeAngle(float angle)
{
    // 使用 fmod 取余数，结果在 [-360, 360] 范围内
    float normalized = fmod(angle, 360.0f);

    // 如果为负，加上 360 使其变为正
    if (normalized < 0)
    {
        normalized += 360.0f;
    }

    // 处理边界情况：360° 应归一化为 0°
    if (normalized >= 360.0f)
    {
        normalized = 0.0f;
    }

    return normalized;
}

/**
 * @brief 最短路径选择
 *
 * 实现原理：
 * - 计算目标角度与当前角度的差值
 * - 如果差值 > 180°，说明顺时针路径较长，应逆时针转（差值 - 360°）
 * - 如果差值 < -180°，说明逆时针路径较长，应顺时针转（差值 + 360°）
 * - 最终返回的角度差在 [-180, 180] 范围内
 *
 * 为什么这样做：
 * - 舵向电机物理上可以顺时针或逆时针转动
 * - 从 350° 到 10°，顺时针需要转 20°（实际路径：350→360→10，共20°）
 * - 但如果按差值计算：10-350=-340°，会逆时针转340°（错误）
 * - 最短路径选择后：返回 +20°，顺时针转20°（正确）
 *
 * @param target_angle 目标角度（度）
 * @param current_angle 当前角度（度）
 * @retval 最短路径角度差（度），范围 [-180, 180]
 */
float Tools_t::MinAnglePath(float target_angle, float current_angle)
{
    // 先归一化两个角度到 [0, 360)
    float target_norm = NormalizeAngle(target_angle);
    float current_norm = NormalizeAngle(current_angle);

    // 计算角度差
    float diff = target_norm - current_norm;

    // 最短路径选择
    // 如果差值 > 180°，逆时针路径更短（差值 - 360°）
    if (diff > 180.0f)
    {
        diff -= 360.0f;
    }
    // 如果差值 < -180°，顺时针路径更短（差值 + 360°）
    else if (diff < -180.0f)
    {
        diff += 360.0f;
    }

    return diff;
}

/**
 * @brief 跨零处理
 *
 * 实现原理：
 * - 当目标角度与当前角度跨零时（如 current=350°, target=10°）
 * - 直接计算误差：10-350=-340°，会导致 PID 输出巨大，舵向反转340°
 * - 跨零处理：调整目标角度使其连续，返回 370°（而非10°）
 * - PID 计算误差：370-350=20°，舵向正转20°（最短路径）
 *
 * 为什么这样做：
 * - PID 误差计算需要连续的角度输入
 * - 跨零时角度跳变会导致 PID 输出异常
 * - 通过调整目标角度，使误差计算结果符合最短路径
 *
 * 与 MinAnglePath 的区别：
 * - MinAnglePath 返回角度差（用于判断方向）
 * - ZeroCrossingProcessing 返回调整后的目标角度（用于 PID 输入）
 *
 * @param target_angle 目标角度（度）
 * @param current_angle 当前角度（度）
 * @retval 处理后的目标角度（度），确保路径连续
 */
float Tools_t::ZeroCrossingProcessing(float target_angle, float current_angle)
{
    // 先归一化两个角度到 [0, 360)
    float target_norm = NormalizeAngle(target_angle);
    float current_norm = NormalizeAngle(current_angle);

    // 计算角度差
    float diff = target_norm - current_norm;

    // 跨零处理
    // 如果差值 > 180°，说明目标在顺时针方向较远，应逆时针转
    // 调整目标角度：target_norm - 360°（使其小于 current_norm）
    if (diff > 180.0f)
    {
        return target_norm - 360.0f;
    }
    // 如果差值 < -180°，说明目标在逆时针方向较远，应顺时针转
    // 调整目标角度：target_norm + 360°（使其大于 current_norm）
    else if (diff < -180.0f)
    {
        return target_norm + 360.0f;
    }

    // 其他情况，无需调整
    return target_norm;
}