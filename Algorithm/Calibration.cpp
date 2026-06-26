/**
 * @file Calibration.cpp
 * @brief 零位校准工具类实现
 *
 * 实现舵轮底盘零位校准的核心功能：
 * - CalibrateZero：校准零位，记录当前编码器角度为 offset
 * - GetRealAngle：计算真实角度（encoder_angle - offset）
 * - NormalizeRealAngle：归一化真实角度到 [0, 360)
 */
#include "Calibration.hpp"
#include "../APP/Variable.hpp"
#include "../BSP/Motor/Lk/Lk_motor.hpp"

// 全局校准工具实例
Calibration_t Calibration;

/**
 * @brief 校准零位（记录当前编码器角度为 offset）
 *
 * 实现流程：
 * 1. 读取 4 个 MG4005 当前编码器角度
 * 2. 将当前角度记录为 offset[i]
 * 3. 设置 Calib_Status = 1（已校准）
 *
 * 使用场景：
 * - 手动将舵轮转到机械零位后，Watch 中设置 Calib_Enable = 1
 * - ChassisTask.cpp 中检测到 Calib_Enable=1 时自动调用此函数
 *
 * @note 调用频率：仅在需要校准时调用，非周期调用
 */
void Calibration_t::CalibrateZero()
{
    // 读取 4 个 MG4005 当前编码器角度，记录为 offset
    for (int i = 0; i < 4; i++)
    {
        // 从 MG4005 读取编码器原始角度（度）
        Steer_Data.offset[i] = BSP::Motor::LK::Motor4005.getAngleDeg(i + 1);
    }

    // 设置校准状态为已校准
    Steer_Data.Calib_Status = 1;
}

/**
 * @brief 计算真实角度（encoder_angle - offset）
 *
 * 实现原理：
 * - 真实角度 = encoder_angle - offset
 * - 例如：encoder=180°, offset=90° → real=90°
 * - 例如：encoder=10°, offset=350° → real=-340°（需要归一化）
 *
 * @param encoder_angle 编码器原始角度（度）
 * @param offset 零位偏移（度）
 * @retval 真实角度（度），可能超出 [0, 360) 范围
 *
 * @note 返回值可能超出 [0, 360) 范围，需调用 NormalizeRealAngle 归一化
 */
float Calibration_t::GetRealAngle(float encoder_angle, float offset)
{
    // 计算真实角度（encoder - offset）
    float real_angle = encoder_angle - offset;

    return real_angle;
}

/**
 * @brief 归一化真实角度到 [0, 360)
 *
 * 实现原理：
 * - 使用 fmod 取余数，将角度映射到 [-360, 360]
 * - 如果结果为负，加上 360 使其变为正
 * - 最终范围 [0, 360)
 *
 * 例如：
 * - -340° → 20°
 * - 370° → 10°
 * - -10° → 350°
 *
 * @param real_angle 真实角度（度），可能超出 [0, 360) 范围
 * @retval 归一化后的真实角度 [0, 360)
 *
 * @note 与 Tools.NormalizeAngle 实现相同，但语义不同：
 *       - NormalizeAngle：归一化编码器角度
 *       - NormalizeRealAngle：归一化真实角度（运动学使用）
 */
float Calibration_t::NormalizeRealAngle(float real_angle)
{
    // 使用 fmod 取余数，结果在 [-360, 360] 范围内
    float normalized = fmod(real_angle, 360.0f);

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
 * @brief 保存 offset 到 Flash（预留接口）
 *
 * 后续实现 Flash 存储功能时使用：
 * 1. 将 Steer_Data.offset[4] 写入 Flash 指定扇区
 * 2. 写入校准状态标志（Calib_Status）
 * 3. 写入数据有效性标志（magic_number）
 *
 * @note 当前版本为空实现，后续添加 Flash 存储功能时实现
 */
void Calibration_t::SaveOffset()
{
    // TODO: 实现 Flash 存储功能
    // 1. 定义 Flash 存储扇区地址
    // 2. 解锁 Flash
    // 3. 写入 Steer_Data.offset[4]
    // 4. 写入 Steer_Data.Calib_Status
    // 5. 写入 magic_number（数据有效性标志）
    // 6. 锁定 Flash
}

/**
 * @brief 从 Flash 加载 offset（预留接口）
 *
 * 后续实现 Flash 存储功能时使用：
 * 1. 从 Flash 指定扇区读取 offset[4]
 * 2. 读取校准状态标志（Calib_Status）
 * 3. 验证数据有效性（magic_number）
 * 4. 加载到 Steer_Data.offset 和 Steer_Data.Calib_Status
 *
 * @note 当前版本为空实现，后续添加 Flash 存储功能时实现
 */
void Calibration_t::LoadOffset()
{
    // TODO: 实现 Flash 存储功能
    // 1. 定义 Flash 存储扇区地址
    // 2. 读取 offset[4]
    // 3. 读取 Calib_Status
    // 4. 验证 magic_number（数据有效性标志）
    // 5. 如果数据有效，加载到 Steer_Data
}