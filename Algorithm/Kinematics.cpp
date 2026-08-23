/**
 * @file Kinematics.cpp
 * @brief 舵轮底盘运动学解算工具类实现
 *
 * 实现舵轮底盘运动学解算的核心功能：
 * - InverseKinematics：逆向运动学（底盘速度 → 各轮速度+角度）
 * - ForwardKinematics：正向运动学（各轮反馈 → 底盘速度）
 * - NearestTransposition：就近转位处理（避免舵轮转过 180° 以上）
 *
 * 继承旧工程算法：
 * - 核心公式继承自旧工程 String_IK/String_FK
 * - 保持就近转位处理逻辑
 * - 保持角度归一化逻辑
 *
 * 适配当前项目：
 * - 角度单位：度（当前项目使用度，旧工程使用弧度）
 * - 速度单位：rpm（当前项目使用 rpm）
 * - 使用 Tools.NormalizeAngle() 和 Tools.MinAnglePath()
 * - 使用 Kinematics_Params 结构体
 * - 使用 Wheel_Data 和 Steer_Data 结构体
 */
#include "Kinematics.hpp"
#include "../APP/Variable.hpp"
#include "../Algorithm/Tools.hpp"
#include <math.h>

// 全局运动学工具实例
Kinematics_t Kinematics;

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/**
 * @brief 角度转换：度 → 弧度
 * @param deg 角度（度）
 * @retval 角度（弧度）
 */
static inline float deg2rad(float deg)
{
    return deg * M_PI / 180.0f;
}

/**
 * @brief 角度转换：弧度 → 度
 * @param rad 角度（弧度）
 * @retval 角度（度）
 */
static inline float rad2deg(float rad)
{
    return rad * 180.0f / M_PI;
}

/**
 * @brief 速度转换：m/s → rpm
 * @param mps 速度（m/s）
 * @param wheel_radius 轮子半径（m）
 * @retval 速度（rpm）
 */
static inline float mps2rpm(float mps, float wheel_radius)
{
    // v = ω * r, ω = v / r
    // rpm = ω * 60 / (2π)
    return mps / wheel_radius * 60.0f / (2.0f * M_PI);
}

/**
 * @brief 速度转换：rpm → m/s
 * @param rpm 速度（rpm）
 * @param wheel_radius 轮子半径（m）
 * @retval 速度（m/s）
 */
static inline float rpm2mps(float rpm, float wheel_radius)
{
    // ω = rpm * 2π / 60
    // v = ω * r
    return rpm * 2.0f * M_PI / 60.0f * wheel_radius;
}

/**
 * @brief 逆向运动学解算（底盘速度 → 各轮速度+角度）
 *
 * 实现流程（继承旧工程）：
 * 1. 计算各轮速度分量（考虑平移和旋转）
 * 2. 计算各轮速度模值和方向角度
 * 3. 执行就近转位处理（避免舵轮转过 180° 以上）
 * 4. 输出到 Wheel_Data.tar_speed 和 Steer_Data.tar_angle
 *
 * 核心公式（继承旧工程 String_IK）：
 * - tmp_velocity_x[i] = vx - vw * R * sin(Wheel_Azimuth[i])
 * - tmp_velocity_y[i] = vy + vw * R * cos(Wheel_Azimuth[i])
 * - tar_speed[i] = sqrt(tmp_velocity_x² + tmp_velocity_y²) / S
 * - tar_angle[i] = atan2(tmp_velocity_y, tmp_velocity_x) + Phase[i]
 *
 * 单位转换：
 * - 输入：vx, vy, vw（m/s, rad/s）
 * - 输出：tar_speed（rpm），tar_angle（度）
 *
 * @note 调用频率：1kHz，在 ChassisTask.cpp 中调用
 * @note 必须先调用 SetCurrentSteerAngles() 设置当前舵向角度
 */
void Kinematics_t::InverseKinematics()
{
    // 获取底盘目标速度（应用增益）
    float vx = Wheel_Data.vx * Kinematics_Params.SpeedGain;
    float vy = Wheel_Data.vy * Kinematics_Params.SpeedGain;
    float vw = Wheel_Data.vw * Kinematics_Params.RotationalGain;

    // 获取几何参数
    float R = Kinematics_Params.R; // 底盘半径
    float S = Kinematics_Params.S; // 轮子半径

    // 计算各轮速度分量和目标角度
    for (int i = 0; i < 4; i++)
    {
        // 计算各轮速度分量（继承旧工程公式）
        // tmp_velocity_x = vx - vw * R * sin(Wheel_Azimuth)
        // tmp_velocity_y = vy + vw * R * cos(Wheel_Azimuth)
        tmp_velocity_x[i] = vx - vw * R * sinf(Kinematics_Params.Wheel_Azimuth[i]);
        tmp_velocity_y[i] = vy + vw * R * cosf(Kinematics_Params.Wheel_Azimuth[i]);

        // 计算速度模值（m/s）
        tmp_velocity_modulus[i] = sqrtf(tmp_velocity_x[i] * tmp_velocity_x[i] +
                                        tmp_velocity_y[i] * tmp_velocity_y[i]);

        // 转换为减速箱输出轴 rpm，与 Motor3508.getVelocityRpm() 单位一致
        // 乘以方向系数，补偿电机安装方向（1=正转，-1=反转）
        Wheel_Data.tar_speed[i] = mps2rpm(tmp_velocity_modulus[i], S) * Kinematics_Params.Wheel_Direction[i];

        // 计算目标角度（弧度）
        float tar_angle_rad = atan2f(tmp_velocity_y[i], tmp_velocity_x[i]) +
                              Kinematics_Params.Phase[i];

        // 转换为度（当前项目使用度）
        float tar_angle_deg = rad2deg(tar_angle_rad);

        // 归一化到 [0, 360)
        Steer_Data.tar_angle[i] = Tools.NormalizeAngle(tar_angle_deg);

        // 速度过小保护（继承旧工程）
        // 速度过小时，保持当前角度，避免除零问题
        if (tmp_velocity_modulus[i] < 0.05f)
        {
            Steer_Data.tar_angle[i] = Steer_Data.cur_angle[i];
            Wheel_Data.tar_speed[i] = 0.0f;
        }
    }

    // 执行就近转位处理（避免舵轮转过 180° 以上）
    NearestTransposition();

    // 四轮统一限速：保留运动学速度比例，避免平移和旋转叠加后单轮超速。
    float max_abs_speed = 0.0f;
    for (int i = 0; i < 4; i++)
    {
        max_abs_speed = fmaxf(max_abs_speed, fabsf(Wheel_Data.tar_speed[i]));
    }

    if (Kinematics_Params.MaxWheelSpeedRpm > 0.0f &&
        max_abs_speed > Kinematics_Params.MaxWheelSpeedRpm)
    {
        float scale = Kinematics_Params.MaxWheelSpeedRpm / max_abs_speed;
        for (int i = 0; i < 4; i++)
        {
            Wheel_Data.tar_speed[i] *= scale;
        }
    }
}

/**
 * @brief 正向运动学解算（各轮反馈 → 底盘速度）
 *
 * 实现流程（继承旧工程）：
 * 1. 计算各轮在底盘坐标系中的速度分量
 * 2. 累加各轮速度分量得到底盘速度
 * 3. 输出到 Wheel_Data.vx_fdb, vy_fdb, vw_fdb
 *
 * 核心公式（继承旧工程 String_FK）：
 * - wheel_vx = cur_speed * S * cos(real_angle)
 * - wheel_vy = cur_speed * S * sin(real_angle)
 * - vx_fdb = Σ(wheel_vx) / 4
 * - vy_fdb = Σ(wheel_vy) / 4
 * - vw_fdb = Σ(cur_speed * S * sin(delta_angle)) / R / 4
 *
 * 单位转换：
 * - 输入：cur_speed（rpm），real_angle（度）
 * - 输出：vx_fdb, vy_fdb, vw_fdb（m/s, rad/s）
 *
 * @note 调用频率：1kHz，在 ChassisTask.cpp 中调用
 * @note 使用 Steer_Data.real_angle（真实角度，已校准）
 */
void Kinematics_t::ForwardKinematics()
{
    // 获取几何参数
    float R = Kinematics_Params.R; // 底盘半径
    float S = Kinematics_Params.S; // 轮子半径

    // 初始化底盘速度
    float vx_sum = 0.0f;
    float vy_sum = 0.0f;
    float vw_sum = 0.0f;

    // 计算各轮速度贡献
    for (int i = 0; i < 4; i++)
    {
        // 3508 反馈已按减速比换算为轮端输出轴 rpm。
        float wheel_speed_mps = rpm2mps(
            BSP::Motor::Dji::Motor3508.getVelocityRpm(i + 1),
            S);

        // IK 给编码器目标叠加了 Phase；FK 需扣除 Phase 还原物理滚动方向。
        float steer_angle_rad = deg2rad(Steer_Data.real_angle[i]) -
                                Kinematics_Params.Phase[i];

        // 计算轮子在底盘坐标系中的速度分量
        float wheel_vx = wheel_speed_mps * cosf(steer_angle_rad);
        float wheel_vy = wheel_speed_mps * sinf(steer_angle_rad);

        // 累加速度分量
        vx_sum += wheel_vx;
        vy_sum += wheel_vy;

        // 计算角速度贡献（继承旧工程）
        // delta_angle = steer_angle - Wheel_Azimuth
        float delta_angle_rad = steer_angle_rad - Kinematics_Params.Wheel_Azimuth[i];
        vw_sum += wheel_speed_mps * sinf(delta_angle_rad) / R;
    }

    // 计算平均值得到底盘速度
    Wheel_Data.vx_fdb = vx_sum / 4.0f;
    Wheel_Data.vy_fdb = vy_sum / 4.0f;
    Wheel_Data.vw_fdb = vw_sum / 4.0f;
}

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
void Kinematics_t::SetCurrentSteerAngles(float angle, int index)
{
    if (index >= 0 && index < 4)
    {
        // 转换为弧度（就近转位计算使用弧度）
        current_steer_angles_rad[index] = deg2rad(angle);
    }
}

/**
 * @brief 舵轮就近转位处理（避免转过 180° 以上）
 *
 * 实现原理（继承旧工程 String_IK）：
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
void Kinematics_t::NearestTransposition()
{
    for (int i = 0; i < 4; i++)
    {
        // 【修复】速度为0时跳过就近转位处理
        // 原因：速度过小保护已设置tar_angle=cur_angle，不应再修改
        // 避免归中时4005异常转动
        if (fabsf(Wheel_Data.tar_speed[i]) < 0.1f)  // 速度死区
        {
            continue;  // 保持tar_angle不变，直接跳过
        }

        // 计算目标角度（弧度）
        float tar_angle_rad = deg2rad(Steer_Data.tar_angle[i]);

        // 计算角度差值（归一化到 [-π, π]）
        float delta_angle = NormalizeAngleRad(tar_angle_rad - current_steer_angles_rad[i]);

        // 判断是否需要就近转位
        if (-M_PI / 2.0f <= delta_angle && delta_angle <= M_PI / 2.0f)
        {
            // ±90° 以内，无需反转，直接转动
            // 目标角度 = 当前角度 + delta_angle
            Steer_Data.tar_angle[i] = rad2deg(current_steer_angles_rad[i] + delta_angle);
        }
        else
        {
            // 超过 ±90°，需要反转轮子方向并调整角度
            // 反转轮子方向：速度取负
            Wheel_Data.tar_speed[i] *= -1.0f;

            // 调整角度：delta_angle + π（反转 180°）
            float adjusted_angle = NormalizeAngleRad(delta_angle + M_PI);
            Steer_Data.tar_angle[i] = rad2deg(current_steer_angles_rad[i] + adjusted_angle);
        }

        // 归一化到 [0, 360)
        Steer_Data.tar_angle[i] = Tools.NormalizeAngle(Steer_Data.tar_angle[i]);
    }
}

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
float Kinematics_t::NormalizeAngleRad(float angle)
{
    while (angle > M_PI)
        angle -= 2.0f * M_PI;
    while (angle < -M_PI)
        angle += 2.0f * M_PI;
    return angle;
}

// ===== 调试接口（Watch 中可观察）=====

float Kinematics_t::GetTmpVelocityX(int index)
{
    if (index >= 0 && index < 4)
        return tmp_velocity_x[index];
    return 0.0f;
}

float Kinematics_t::GetTmpVelocityY(int index)
{
    if (index >= 0 && index < 4)
        return tmp_velocity_y[index];
    return 0.0f;
}

float Kinematics_t::GetTmpVelocityModulus(int index)
{
    if (index >= 0 && index < 4)
        return tmp_velocity_modulus[index];
    return 0.0f;
}
