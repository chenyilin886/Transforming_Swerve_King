/**
 * @file BoardComm.cpp
 * @brief 底盘-云台板间通信实现
 *
 * 实现内容：
 *   1. Gimbal_to_Chassis::HandleCANMessage() - 处理接收数据
 *   2. Gimbal_to_Chassis::Update() - 更新连接状态
 *   3. Chassis_to_Gimbal::Transmit() - 发送 CAN 帧
 *   4. 数据解包 / 打包函数
 *
 * 数据流：
 *   CAN2 接收 → HandleCANMessage() → ParseCANFrame() → ProcessReceivedData()
 *     → direction_/chassis_mode_/ui_list_
 *
 *   裁判系统数据 → setXXX() → booster_
 *     → Transmit() → CAN2 (0x207/0x208)
 *
 * 继承参考工程设计：
 *   - 帧头校验（0xA5）
 *   - 超时检测（500ms）
 *   - packed struct 解包方式
 *
 * @note 完全继承参考工程 H_SG_Chassis 的 CommunicationTask.cpp 实现
 */

#include "BoardComm.hpp"
#include "../../HAL/CAN/can_hal.hpp"
#include "../Variable.hpp"
#include "cmsis_os.h"
#include <cmath>

namespace BoardComm
{

// ========================================================================
// 全局实例定义
// ========================================================================

Gimbal_to_Chassis gimbal_to_chassis;
Chassis_to_Gimbal chassis_to_gimbal;

// ========================================================================
// Gimbal_to_Chassis 实现
// ========================================================================

/**
 * @brief 构造函数
 */
Gimbal_to_Chassis::Gimbal_to_Chassis()
    : state_watch_(800)  // 800ms 超时
{
    std::memset(&direction_, 0, sizeof(direction_));
    std::memset(&chassis_mode_, 0, sizeof(chassis_mode_));
    std::memset(&ui_list_, 0, sizeof(ui_list_));
    std::memset(rx_buffer_, 0, sizeof(rx_buffer_));
}

/**
 * @brief 初始化
 */
void Gimbal_to_Chassis::Init()
{
    ResetRxAssembly();
    last_frame_time_ = HAL_GetTick();
    state_watch_.UpdateLastTime();
    state_watch_.UpdateTime();
    state_watch_.CheckStatus();

    // 初始化调试变量
    BoardComm_Data.LX = 110;
    BoardComm_Data.LY = 110;
    BoardComm_Data.Rotating_vel = 110;
    BoardComm_Data.Yaw_encoder_raw_angle = 0.0f;
    BoardComm_Data.Yaw_encoder_angle_err = 0.0f;
    BoardComm_Data.chassis_mode = 0;
    BoardComm_Data.friction_enabled = 0;
    BoardComm_Data.Vision = 0;
    BoardComm_Data.online = false;
    BoardComm_Data.last_frame_time = 0;
    BoardComm_Data.frame_timeout_cnt = 0;
    BoardComm_Data.rx_frame1_cnt = 0;
    BoardComm_Data.rx_frame2_cnt = 0;
    BoardComm_Data.error_cnt = 0;
}

/**
 * @brief 处理CAN接收消息
 */
void Gimbal_to_Chassis::HandleCANMessage(uint32_t std_id, uint8_t* data)
{
    ParseCANFrame(std_id, data);
}

/**
 * @brief 周期更新（检查超时）
 */
void Gimbal_to_Chassis::Update()
{
    const uint32_t now = HAL_GetTick();
    const uint32_t time_since_last_frame = now - last_frame_time_;

    // 更新状态监视器
    state_watch_.UpdateTime();
    state_watch_.CheckStatus();

    // 更新调试变量
    BoardComm_Data.online = isConnectOnline();
    BoardComm_Data.last_frame_time = last_frame_time_;

    // 检查超时
    if (time_since_last_frame > FRAME_TIMEOUT)
    {
        // 超时，重置接收状态
        if (frame1_received_ || frame2_received_)
        {
            BoardComm_Data.frame_timeout_cnt++;
            ResetRxAssembly();
        }
    }
}

/**
 * @brief 获取右摇杆X通道（归一化）
 */
float Gimbal_to_Chassis::getLX()
{
    return (static_cast<float>(direction_.LX) - 110.0f) / 110.0f;
}

/**
 * @brief 获取右摇杆Y通道（归一化）
 */
float Gimbal_to_Chassis::getLY()
{
    return (static_cast<float>(direction_.LY) - 110.0f) / 110.0f;
}

/**
 * @brief 获取小陀螺速度（归一化）
 */
float Gimbal_to_Chassis::getRotatingVel()
{
    return (static_cast<float>(direction_.Rotating_vel) - 110.0f) / 110.0f;
}

/**
 * @brief 获取拨轮值（归一化到[-1.0, 1.0]）
 * @return 归一化值
 * @note wheel 是 int8_t 类型，范围 [-127, 127]，中值 0
 */
float Gimbal_to_Chassis::getWheel()
{
    return static_cast<float>(direction_.wheel) / 127.0f;
}

/**
 * @brief 获取云台-底盘角度误差
 */
float Gimbal_to_Chassis::getEncoderAngleErr()
{
    return CalcYawEncoderAngleErr();
}

float Gimbal_to_Chassis::CalcYawEncoderAngleErr()
{
    float yaw_err = (direction_.Yaw_encoder_angle_err - ChassisFollow_Params.yaw_encoder_offset) *
                    ChassisFollow_Params.yaw_encoder_direction -
                    ChassisFollow_Params.yaw_target_offset;

    while (yaw_err > 3.141592653589793f)
    {
        yaw_err -= 6.283185307179586f;
    }
    while (yaw_err < -3.141592653589793f)
    {
        yaw_err += 6.283185307179586f;
    }

    return yaw_err;
}

/**
 * @brief 获取目标偏角
 */
float Gimbal_to_Chassis::getTargetOffsetAngle()
{
    return static_cast<float>(direction_.target_offset_angle) * 0.017453f;  // deg to rad
}

/**
 * @brief 检查云台是否在线
 */
bool Gimbal_to_Chassis::isConnectOnline()
{
    state_watch_.UpdateTime();
    state_watch_.CheckStatus();
    return (state_watch_.GetStatus() == BSP::WATCH_STATE::Status::ONLINE);
}

/**
 * @brief 解析CAN帧
 */
void Gimbal_to_Chassis::ParseCANFrame(uint32_t std_id, uint8_t* data)
{
    const uint32_t current_time = HAL_GetTick();

    // 检查超时，如果超时则重置接收状态
    if (current_time - last_frame_time_ > FRAME_TIMEOUT)
    {
        ResetRxAssembly();
    }

    switch (std_id)
    {
        case CAN_G2C_FRAME1_ID:
            std::memcpy(rx_buffer_, data, 8);
            frame1_received_ = true;
            BoardComm_Data.rx_frame1_cnt++;
            break;

        case CAN_G2C_FRAME2_ID:
            std::memcpy(rx_buffer_ + 8, data, 8);
            frame2_received_ = true;
            BoardComm_Data.rx_frame2_cnt++;
            break;

        default:
            BoardComm_Data.error_cnt++;
            return;
    }

    last_frame_time_ = current_time;

    // 更新状态监视器
    state_watch_.UpdateLastTime();
    state_watch_.UpdateTime();
    state_watch_.CheckStatus();

    // 只有两帧都接收后才解析
    if (frame1_received_ && frame2_received_)
    {
        ProcessReceivedData();
        ResetRxAssembly();
    }
}

/**
 * @brief 处理接收数据
 */
void Gimbal_to_Chassis::ProcessReceivedData()
{
    const uint8_t EXPECTED_HEAD = 0xA5;  // 根据发送端设置的头字节

    if (rx_buffer_[0] != EXPECTED_HEAD)
    {
        BoardComm_Data.error_cnt++;
        ResetRxAssembly();
        return;
    }

    auto ptr = rx_buffer_ + 1;  // 跳过头字节

    // 解析 Direction 结构体（7字节）
    std::memcpy(&direction_, ptr, sizeof(direction_));
    ptr += sizeof(direction_);

    // 解析 ChassisMode 结构体（1字节）
    std::memcpy(&chassis_mode_, ptr, sizeof(chassis_mode_));
    raw_chassis_mode_ = *reinterpret_cast<uint8_t*>(&chassis_mode_);
    ptr += sizeof(chassis_mode_);

    // 解析 UiList 结构体（6字节）
    std::memcpy(&ui_list_, ptr, sizeof(ui_list_));

    // ========== 安全保护：校验数据有效性 ==========
    // 如果 Rotating_vel 为 0（云台未初始化），强制设为中值110（停止）
    if (direction_.Rotating_vel == 0)
    {
        direction_.Rotating_vel = 110;
    }

    // 更新调试变量（Watch观察）
    BoardComm_Data.LX = direction_.LX;
    BoardComm_Data.LY = direction_.LY;
    BoardComm_Data.Rotating_vel = direction_.Rotating_vel;
    BoardComm_Data.wheel = direction_.wheel;
    BoardComm_Data.Yaw_encoder_raw_angle = direction_.Yaw_encoder_angle_err;
    BoardComm_Data.Yaw_encoder_angle_err = CalcYawEncoderAngleErr();
    BoardComm_Data.chassis_mode = raw_chassis_mode_;
    BoardComm_Data.friction_enabled = ui_list_.friction_enabled;
    BoardComm_Data.Vision = ui_list_.Vision;
    BoardComm_Data.online = true;
}

/**
 * @brief 重置接收缓冲
 */
void Gimbal_to_Chassis::ResetRxAssembly()
{
    frame1_received_ = false;
    frame2_received_ = false;
    std::memset(rx_buffer_, 0, sizeof(rx_buffer_));
}

// ========================================================================
// Chassis_to_Gimbal 实现
// ========================================================================

/**
 * @brief 构造函数
 */
Chassis_to_Gimbal::Chassis_to_Gimbal()
{
    std::memset(&booster_, 0, sizeof(booster_));
    std::memset(tx_buffer_, 0, sizeof(tx_buffer_));
}

/**
 * @brief 初始化
 */
void Chassis_to_Gimbal::Init()
{
    booster_.heat_one = 0x21;
    booster_.heat_two = 0x12;
    booster_.booster_heat_cd = 0;
    booster_.booster_heat_max = 0;
    booster_.booster_now_heat = 0;
    booster_.launch_speed = 0.0f;

    // 初始化调试变量
    BoardComm_Data.booster_now_heat = 0;
    BoardComm_Data.booster_heat_max = 0;
    BoardComm_Data.booster_heat_cd = 0;
    BoardComm_Data.launch_speed = 0.0f;
    BoardComm_Data.tx_frame_cnt = 0;
}

/**
 * @brief 发送CAN帧
 */
void Chassis_to_Gimbal::Transmit()
{
    // 获取 CAN2 设备
    auto& can2 = HAL::CAN::get_can_bus_instance().get_can2();

    // 打包发送数据
    std::memcpy(tx_buffer_, &booster_, sizeof(booster_));

    // 发送帧1 (0x207)
    HAL::CAN::Frame frame1{};
    frame1.id = CAN_C2G_FRAME1_ID;
    frame1.dlc = 8;
    frame1.is_extended_id = false;
    frame1.is_remote_frame = false;
    std::memcpy(frame1.data, tx_buffer_, 8);

    // 发送帧2 (0x208)
    HAL::CAN::Frame frame2{};
    frame2.id = CAN_C2G_FRAME2_ID;
    frame2.dlc = 8;
    frame2.is_extended_id = false;
    frame2.is_remote_frame = false;
    std::memcpy(frame2.data, tx_buffer_ + 8, 5);  // 剩余5字节

    // 发送（带重试）
    if (can2.send(frame1))
    {
        BoardComm_Data.tx_frame_cnt++;
    }

    if (can2.send(frame2))
    {
        BoardComm_Data.tx_frame_cnt++;
    }
}

/**
 * @brief 设置当前热量
 */
void Chassis_to_Gimbal::setNowBoosterHeat(uint16_t now_heat)
{
    booster_.booster_now_heat = now_heat;
    BoardComm_Data.booster_now_heat = now_heat;
}

/**
 * @brief 设置热量上限
 */
void Chassis_to_Gimbal::setBoosterMAX(uint16_t booster_max_heat)
{
    booster_.booster_heat_max = booster_max_heat;
    BoardComm_Data.booster_heat_max = booster_max_heat;
}

/**
 * @brief 设置冷却时间
 */
void Chassis_to_Gimbal::setBoosterCd(uint16_t cd)
{
    booster_.booster_heat_cd = cd;
    BoardComm_Data.booster_heat_cd = cd;
}

/**
 * @brief 设置发射速度
 */
void Chassis_to_Gimbal::setLaunchSpeed(float speed)
{
    booster_.launch_speed = speed;
    BoardComm_Data.launch_speed = speed;
}

} // namespace BoardComm