/**
 * @file Calibration.hpp
 * @brief 零位校准工具类
 *
 * 提供舵轮底盘零位校准所需的核心功能：
 * - CalibrateZero：校准零位，记录当前编码器角度为 offset
 * - GetRealAngle：计算真实角度（encoder_angle - offset）
 * - NormalizeRealAngle：归一化真实角度到 [0, 360)
 *
 * 零位校准原理：
 * - 机械零位：舵轮转向电机的物理零位（如：轮子朝前）
 * - offset：编码器角度与真实角度的偏移量
 * - 真实角度 = encoder_angle - offset
 *
 * 校准流程：
 * 1. 手动将舵轮转到机械零位（如：轮子朝前）
 * 2. Watch 中设置 Calib_Enable = 1
 * 3. 系统自动记录当前编码器角度为 offset
 * 4. Calib_Status = 1（已校准）
 * 5. 后续控制使用真实角度（encoder - offset）
 *
 * 数据流：
 *   MG4005 反馈 → encoder_angle → GetRealAngle → real_angle → 运动学/PID
 *
 * 调试方法：
 * - Watch 中观察 Steer_Data.encoder_angle（编码器原始角度）
 * - Watch 中观察 Steer_Data.offset（零位偏移）
 * - Watch 中观察 Steer_Data.real_angle（真实角度）
 * - Watch 中修改 Steer_Data.Calib_Enable = 1 开始校准
 */
#pragma once

#include "../BSP/stdxxx.hpp"

/**
 * @brief 零位校准工具类
 *
 * 提供零位校准的核心计算函数，与 Tools.hpp 设计风格保持一致。
 * 所有函数均为静态方法，可直接调用，无需实例化。
 */
class Calibration_t
{
  private:
  public:
    /**
     * @brief 校准零位（记录当前编码器角度为 offset）
     *
     * 校准流程：
     * 1. 读取当前编码器角度（MG4005 反馈）
     * 2. 将当前角度记录为 offset
     * 3. 设置 Calib_Status = 1（已校准）
     *
     * 使用场景：
     * - 手动将舵轮转到机械零位后，调用此函数记录 offset
     * - Watch 中设置 Calib_Enable = 1，系统自动调用
     *
     * @note 调用频率：仅在需要校准时调用，非周期调用
     */
    void CalibrateZero();

    /**
     * @brief 计算真实角度（encoder_angle - offset）
     * @param encoder_angle 编码器原始角度（度）
     * @param offset 零位偏移（度）
     * @retval 真实角度（度），可能超出 [0, 360) 范围
     *
     * 原理：
     * - 真实角度 = encoder_angle - offset
     * - 例如：encoder=180°, offset=90° → real=90°（真实角度）
     * - 例如：encoder=10°, offset=350° → real=-340°（需要归一化）
     *
     * @note 返回值可能超出 [0, 360) 范围，需调用 NormalizeRealAngle 归一化
     */
    float GetRealAngle(float encoder_angle, float offset);

    /**
     * @brief 归一化真实角度到 [0, 360)
     * @param real_angle 真实角度（度），可能超出 [0, 360) 范围
     * @retval 归一化后的真实角度 [0, 360)
     *
     * 原理：
     * - 使用 fmod 取余数，将角度映射到 [-360, 360]
     * - 如果结果为负，加上 360 使其变为正
     * - 最终范围 [0, 360)
     *
     * 例如：
     * - -340° → 20°
     * - 370° → 10°
     * - -10° → 350°
     *
     * @note 与 Tools.NormalizeAngle 功能相同，但语义不同：
     *       - NormalizeAngle：归一化编码器角度
     *       - NormalizeRealAngle：归一化真实角度（运动学使用）
     */
    float NormalizeRealAngle(float real_angle);

    /**
     * @brief 保存 offset 到 Flash（预留接口）
     * @note 后续实现 Flash 存储功能时使用
     */
    void SaveOffset();

    /**
     * @brief 从 Flash 加载 offset（预留接口）
     * @note 后续实现 Flash 存储功能时使用
     */
    void LoadOffset();
};

// 全局校准工具实例
extern Calibration_t Calibration;