/**
 * @file MotorBase.hpp
 * @brief 电机反馈数据与 CAN 回调注册的公共基类
 *
 * 模板参数 N 为管理的电机数量。提供统一的工程单位反馈接口
 * （角度/速度/电流/力矩/温度）与在线状态监视。
 * 派生类实现各自的 Parse() 协议解析逻辑。
 */
#pragma once

#include "../Common/StateWatch/state_watch.hpp"
#include "../../HAL/CAN/can_hal.hpp"
#include <cstring>

namespace BSP::Motor
{

/**
 * @brief 电机反馈数据与 CAN 回调注册的公共基类
 *
 * @tparam N 管理的电机数量
 */
template <uint8_t N>
class MotorBase
{
  protected:
    /**
     * @brief 工程单位表示的标准化反馈数据
     *
     * 所有电机反馈统一转换为此结构，方便上层使用与 Watch 观察。
     */
    struct UnitData
    {
        double angle_Deg;     // 单圈角度，单位度，范围 [0, 360)
        double angle_Rad;     // 单圈角度，单位弧度

        double velocity_Rad;  // 角速度，单位 rad/s
        double velocity_Rpm;   // 角速度，单位 rpm

        double current_A;     // 电流，单位 A
        double torque_Nm;     // 力矩，单位 Nm
        double temperature_C; // 温度，单位摄氏度

        double last_angle;   // 上一次单圈角度（度），用于累计角度计算
        double add_angle;    // 累计多圈角度增量（度），已含减速比换算
    };

    UnitData unit_data_[N];                          // 各电机反馈数据
    BSP::WATCH_STATE::StateWatch state_watch_[N];     // 各电机在线状态监视

    // 由派生类实现各自的 CAN 帧解析逻辑
    virtual void Parse(const HAL::CAN::Frame &frame) = 0;

  public:
    /**
     * @brief 通过公共 CAN 总线封装发送一帧数据
     * @param can_id CAN 标准帧 ID
     * @param data 帧数据区指针
     * @param dlc 数据长度
     * @param mailbox 发送邮箱
     */
    void send_can_frame(uint32_t can_id, const uint8_t *data, uint8_t dlc, uint32_t mailbox)
    {
        auto &can_bus = HAL::CAN::get_can_bus_instance();
        HAL::CAN::Frame frame;
        frame.id = can_id;
        frame.dlc = dlc;
        frame.is_extended_id = false;
        frame.is_remote_frame = false;
        frame.mailbox = mailbox;

        memcpy(frame.data, data, dlc);
        can_bus.get_can1().send(frame);
    }

    /**
     * @brief 将电机解析函数注册为 CAN 接收回调
     * @param can_device HAL CAN 设备实例
     */
    void registerCallback(HAL::CAN::ICanDevice *can_device)
    {
        if (can_device)
        {
            can_device->register_rx_callback([this](const HAL::CAN::Frame &frame) {
                this->Parse(frame);
            });
        }
    }

    // ===== 工程单位反馈获取接口（id 从 1 开始）=====

    float getAngleDeg(uint8_t id)     { return this->unit_data_[id - 1].angle_Deg; }      // 单圈角度（度）
    float getAngleRad(uint8_t id)     { return this->unit_data_[id - 1].angle_Rad; }      // 单圈角度（弧度）
    float getLastAngleDeg(uint8_t id) { return this->unit_data_[id - 1].last_angle; }     // 上次角度（度）
    float getAddAngleDeg(uint8_t id)  { return this->unit_data_[id - 1].add_angle; }      // 累计角度（度）
    float getAddAngleRad(uint8_t id)  { return this->unit_data_[id - 1].add_angle; }      // 累计角度（弧度）
    float getVelocityRads(uint8_t id) { return this->unit_data_[id - 1].velocity_Rad; }  // 角速度（rad/s）
    float getVelocityRpm(uint8_t id)  { return this->unit_data_[id - 1].velocity_Rpm; }   // 角速度（rpm）
    float getCurrent(uint8_t id)      { return this->unit_data_[id - 1].current_A; }      // 电流（A）
    float getTorque(uint8_t id)       { return this->unit_data_[id - 1].torque_Nm; }      // 力矩（Nm）
    float getTemperature(uint8_t id) { return this->unit_data_[id - 1].temperature_C; }  // 温度（摄氏度）

    /**
     * @brief 获取第一个离线电机的编号，全部在线时返回 0
     */
    uint8_t getOfflineStatus()
    {
        for (uint8_t i = 0; i < N; i++)
        {
            if (this->state_watch_[i].GetStatus() != BSP::WATCH_STATE::Status::ONLINE)
            {
                return i + 1;
            }
        }
        return 0;
    }

    /**
     * @brief 检查指定电机当前是否在线
     * @param id 电机序号，范围为 [1, N]
     */
    bool isMotorOnline(uint8_t id)
    {
        if (id >= 1 && id <= N)
        {
            state_watch_[id - 1].UpdateTime();
            state_watch_[id - 1].CheckStatus();
            return state_watch_[id - 1].GetStatus() == BSP::WATCH_STATE::Status::ONLINE;
        }
        return false;
    }

    /**
     * @brief 获取第一个离线电机的编号，全部在线时返回 0
     */
    uint8_t getFirstOfflineMotorId()
    {
        for (uint8_t i = 0; i < N; i++)
        {
            state_watch_[i].UpdateTime();
            state_watch_[i].CheckStatus();
            if (state_watch_[i].GetStatus() == BSP::WATCH_STATE::Status::OFFLINE)
            {
                return i + 1;
            }
        }
        return 0;
    }
};

} // namespace BSP::Motor
