/**
 * @file Tools.hpp
 * @brief 工具类（舵轮底盘专用）
 *
 * 继承自旧工程 Tools_t，提供舵轮角度控制所需的工具函数：
 * - clamp：限幅函数
 * - NormalizeAngle：角度归一化到 [0, 360)
 * - MinAnglePath：最短路径选择（避免舵向转360度）
 * - ZeroCrossingProcessing：跨零处理（处理0/360度跳变）
 *
 * 调试方法：Tools 为全局实例，直接调用 Tools.clamp() 等。
 */
#pragma once

#include "../BSP/stdxxx.hpp"

/**
 * @brief 工具箱类
 *
 * 提供通用数学工具函数，避免在各模块中重复实现。
 * 舵轮底盘角度控制的核心工具。
 */
class Tools_t
{
  private:
  public:
    /**
     * @brief 限幅函数
     * @param value 输入值
     * @param maxValue 最大值
     * @param miniValue 最小值
     * @retval 限幅后的值
     * @note 用于 PID 输出限幅、电流限幅等场景
     */
    float clamp(float value, float maxValue, float miniValue);

    /**
     * @brief 角度归一化到 [0, 360)
     * @param angle 输入角度（度）
     * @retval 归一化后的角度 [0, 360)
     * @note 用于舵向角度处理，确保角度在标准范围内
     *
     * 例如：
     * - 370° → 10°
     * - -10° → 350°
     * - 720° → 0°
     */
    float NormalizeAngle(float angle);

    /**
     * @brief 最短路径选择
     * @param target_angle 目标角度（度）
     * @param current_angle 当前角度（度）
     * @retval 最短路径角度差（度），范围 [-180, 180]
     * @note 用于舵向控制，避免舵向转360度
     *
     * 原理：
     * - 从350°到10°，最短路径是-20°（逆时针转20度）
     * - 而非+20°（顺时针转20度，实际需要转370度）
     *
     * 例如：
     * - target=10°, current=350° → 返回 -20°
     * - target=350°, current=10° → 返回 +20°
     * - target=180°, current=0° → 返回 +180°
     */
    float MinAnglePath(float target_angle, float current_angle);

    /**
     * @brief 跨零处理
     * @param target_angle 目标角度（度）
     * @param current_angle 当前角度（度）
     * @retval 处理后的目标角度（度），确保路径连续
     * @note 用于舵向 PID 计算，处理 0/360 度跳变
     *
     * 原理：
     * - 当目标角度与当前角度跨零时，调整目标角度使其连续
     * - 例如：current=350°, target=10° → 返回 370°（而非10°）
     * - 这样 PID 计算的误差为 370-350=20°，而非 10-350=-340°
     *
     * 为什么这样做：
     * - PID 直接计算误差：10-350=-340°，会导致舵向反转340度
     * - 跨零处理后：370-350=20°，舵向正转20度（最短路径）
     */
    float ZeroCrossingProcessing(float target_angle, float current_angle);
};

// 全局工具实例
extern Tools_t Tools;