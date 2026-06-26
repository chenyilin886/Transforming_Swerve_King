/**
 * @file Kinematics.hpp
 * @brief 舵轮底盘运动学解算工具类
 *
 * 提供舵轮底盘运动学解算所需的核心功能：
 * - InverseKinematics：逆向运动学（底盘速度 → 各轮速度+角度）
 * - ForwardKinematics：正向运动学（各轮反馈 → 底盘速度）
 * - NearestTransposition：就近转位处理（避免舵轮转过 180° 以上）
 *
 * 运动学原理：
 * - 逆向运动学：给定底盘速度 (vx, vy, vw)，计算各轮速度和角度
 * - 正向运动学：给定各轮反馈 (speed, angle)，计算底盘实际速度
 *
 * 坐标系定义（右手坐标系）：
 * - X 轴：前进方向（朝前）
 * - Y 轴：左侧方向（朝左）
 * - Z 轴：垂直向上（旋转轴）
 * - 角度定义：0° = 朝前（X 轴正方向），90° = 朝左（Y 轴正方向）
 *
 * 数据流：
 *   遥控器/上位机 → (vx, vy, vw) → InverseKinematics → (tar_speed, tar_angle) → PID
 *   电机反馈 → (cur_speed, real_angle) → ForwardKinematics → (vx_fdb, vy_fdb, vw_fdb)
 *
 * 继承旧工程接口：
 * - 保持与旧工程 String_IK/String_FK 接口一致
 * - 保持数据结构一致（Wheel_Azimuth, Phase）
 * - 保持就近转位处理逻辑
 *
 * 调试方法：
 * - Watch 中观察 Wheel_Data.vx, vy, vw（底盘目标速度）
 * - Watch 中观察 Wheel_Data.tar_speed[0~3]（各轮目标速度）
 * - Watch 中观察 Steer_Data.tar_angle[0~3]（各轮目标角度）
 * - Watch 中观察 Wheel_Data.vx_fdb, vy_fdb, vw_fdb（底盘实际速度）
 * - Watch 中修改 Kinematics_Params.R, S（几何参数）
 * - Watch 中修改 Kinematics_Params.Wheel_Azimuth[4]（安装方位角）
 * - Watch 中修改 Kinematics_Params.Phase[4]（相位补偿）
 */
#pragma once

#include "../BSP/stdxxx.hpp"

/**
 * @brief 舵轮底盘运动学解算工具类
 *
 * 提供运动学解算的核心计算函数，继承旧工程接口设计。
 * 所有函数均为成员方法，通过全局实例 Kinematics 调用。
 *
 * 继承旧工程设计：
 * - 接口一致：InverseKinematics, ForwardKinematics
 * - 数据结构一致：Wheel_Azimuth, Phase
 * - 算法一致：就近转位处理、角度归一化
 *
 * 适配当前项目：
 * - 角度单位：度（当前项目使用度，旧工程使用弧度）
 * - 速度单位：rpm（当前项目使用 rpm）
 * - 使用 Tools.NormalizeAngle() 和 Tools.MinAnglePath()
 * - 使用 Kinematics_Params 结构体
 * - 使用 Wheel_Data 和 Steer_Data 结构体
 */
class Kinematics_t
{
  private:
    // 内部计算中间变量（Watch 中可观察）
    float tmp_velocity_x[4];  // 各轮 X 方向速度分量（m/s）
    float tmp_velocity_y[4];  // 各轮 Y 方向速度分量（m/s）
    float tmp_velocity_modulus[4]; // 各轮速度模值（m/s）

    float current_steer_angles_rad[4]; // 当前舵向角度（弧度），用于就近转位

  public:
    /**
     * @brief 逆向运动学解算（底盘速度 → 各轮速度+角度）
     *
     * 实现流程：
     * 1. 计算各轮速度分量（考虑平移和旋转）
     * 2. 计算各轮速度模值和方向角度
     * 3. 执行就近转位处理（避免舵轮转过 180° 以上）
     * 4. 输出到 Wheel_Data.tar_speed 和 Steer_Data.tar_angle
     *
     * 核心公式（继承旧工程）：
     * - tmp_velocity_x[i] = vx - vw * R * sin(Wheel_Azimuth[i])
     * - tmp_velocity_y[i] = vy + vw * R * cos(Wheel_Azimuth[i])
     * - tar_speed[i] = sqrt(tmp_velocity_x² + tmp_velocity_y²) / S
     * - tar_angle[i] = atan2(tmp_velocity_y, tmp_velocity_x) + Phase[i]
     *
     * 使用场景：
     * - 遥控器输入底盘速度 → 运动学解算 → 各轮目标值
     * - Watch 中设置 vx, vy, vw → 观察各轮目标值
     *
     * @note 调用频率：1kHz，在 ChassisTask.cpp 中调用
     * @note 必须先调用 SetCurrentSteerAngles() 设置当前舵向角度
     */
    void InverseKinematics();

    /**
     * @brief 正向运动学解算（各轮反馈 → 底盘速度）
     *
     * 实现流程：
     * 1. 计算各轮在底盘坐标系中的速度分量
     * 2. 累加各轮速度分量得到底盘速度
     * 3. 输出到 Wheel_Data.vx_fdb, vy_fdb, vw_fdb
     *
     * 核心公式（继承旧工程）：
     * - wheel_vx = cur_speed * S * cos(real_angle)
     * - wheel_vy = cur_speed * S * sin(real_angle)
     * - vx_fdb = Σ(wheel_vx) / 4
     * - vy_fdb = Σ(wheel_vy) / 4
     * - vw_fdb = Σ(cur_speed * S * sin(delta_angle)) / R / 4
     *
     * 使用场景：
     * - 电机反馈 → 运动学解算 → 底盘实际速度
     * - 用于反馈控制、速度闭环
     *
     * @note 调用频率：1kHz，在 ChassisTask.cpp 中调用
     * @note 使用 Steer_Data.real_angle（真实角度，已校准）
     */
    void ForwardKinematics();

    /**
     * @brief 设置当前舵向角度（用于就近转位处理）
     * @param angle 当前舵向角度（度）
     * @param index 舵向电机索引（0-3）
     *
     * 将当前舵向角度转换为弧度，存储在内部数组中。
     * 用于后续就近转位处理计算。
     *
     * @note 必须在调用 InverseKinematics() 之前调用
     * @note 角度单位：度（当前项目使用度）
     */
    void SetCurrentSteerAngles(float angle, int index);

    /**
     * @brief 舵轮就近转位处理（避免转过 180° 以上）
     *
     * 实现原理（继承旧工程）：
     * - 计算目标角度与当前角度的差值
     * - 如果差值在 ±90° 以内，直接转动
     * - 如果差值超过 ±90°，反转轮子方向并调整角度
     *
     * 优化效果：
     * - 减少舵轮转动时间
     * - 避免不必要的整圈转动
     * - 提高底盘响应速度
     *
     * @note 在 InverseKinematics() 内部自动调用
     */
    void NearestTransposition();

    /**
     * @brief 角度归一化到 [-π, π]（弧度）
     * @param angle 待归一化的角度（弧度）
     * @retval 归一化后的角度 [-π, π]
     *
     * 实现原理（继承旧工程）：
     * - 使用循环减去/加上 2π，将角度映射到 [-π, π]
     *
     * @note 用于就近转位处理计算
     */
    float NormalizeAngleRad(float angle);

    // ===== 调试接口（Watch 中可观察）=====

    /**
     * @brief 获取各轮 X 方向速度分量（调试用）
     * @param index 轮索引（0-3）
     * @retval X 方向速度分量（m/s）
     */
    float GetTmpVelocityX(int index);

    /**
     * @brief 获取各轮 Y 方向速度分量（调试用）
     * @param index 轮索引（0-3）
     * @retval Y 方向速度分量（m/s）
     */
    float GetTmpVelocityY(int index);

    /**
     * @brief 获取各轮速度模值（调试用）
     * @param index 轮索引（0-3）
     * @retval 速度模值（m/s）
     */
    float GetTmpVelocityModulus(int index);
};

// 全局运动学工具实例
extern Kinematics_t Kinematics;