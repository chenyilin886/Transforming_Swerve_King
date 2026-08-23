/**
 * @file DjiMotor.hpp
 * @brief DJI 电机驱动实现（GM3508/GM2006/GM6020）
 *
 * 基于 MotorBase 模板，实现 DJI 电机 CAN 协议解析与控制下发。
 * M3508 用于舵轮底盘驱动轮，4 个电机共用 0x200 发送 ID。
 *
 * CAN 协议：
 * - 反馈帧：0x200 + 电机ID（1~4），8 字节含角度/速度/电流/温度
 * - 控制帧：0x200，8 字节含 4 个电机的电流值（各 2 字节）
 */
#ifndef DJI_MOTOR_HPP
#define DJI_MOTOR_HPP

#pragma once

#include "../MotorBase.hpp"
#include "can.h"
#include <cstdint>
#include <cstring>

#define PI 3.14159265358979323846

namespace BSP::Motor::Dji
{

// M3508 official output-shaft parameters (M3508 + C620, 24 V).
// Keep these values as the single source of truth for chassis unit conversion.
static constexpr double GM3508_REDUCTION_RATIO = 3591.0 / 187.0;
static constexpr double GM3508_OUTPUT_TORQUE_CONSTANT_NM_PER_A = 0.3;
static constexpr double GM3508_RATED_OUTPUT_SPEED_RPM = 469.0;
static constexpr double GM3508_NO_LOAD_OUTPUT_SPEED_RPM = 482.0;

/**
 * @brief DJI 电机系列共用的换算参数
 *
 * 预计算单位换算系数，避免运行时重复除法。
 */
struct Parameters
{
    double reduction_ratio;      // 减速比
    double torque_constant;      // 电机转子侧力矩常数，单位 Nm/A
    double feedback_current_max; // 反馈值对应的最大电流（原始值）
    double current_max;          // 实际最大电流，单位 A
    double encoder_resolution;   // 编码器每圈分辨率（8192）

    // 预计算换算系数
    double encoder_to_deg;                   // 编码器值转角度
    double encoder_to_rpm;                   // 反馈速度转 rpm
    double rpm_to_radps;                     // rpm 转 rad/s
    double current_to_torque_coefficient;    // 反馈电流转力矩
    double feedback_to_current_coefficient;  // 反馈原始值转电流
    double deg_to_real;                      // 角度转输出轴实际角度（含减速比）

    static constexpr double deg_to_rad = 0.017453292519611;
    static constexpr double rad_to_deg = 1 / 0.017453292519611;

    Parameters(double rr, double tc, double fmc, double mc, double er)
        : reduction_ratio(rr),
          torque_constant(tc),
          feedback_current_max(fmc),
          current_max(mc),
          encoder_resolution(er)
    {
        encoder_to_deg = 360.0 / encoder_resolution;
        rpm_to_radps = 1 / reduction_ratio / 60 * 2 * PI;
        encoder_to_rpm = 1 / reduction_ratio;
        current_to_torque_coefficient = reduction_ratio * torque_constant / feedback_current_max * current_max;
        feedback_to_current_coefficient = current_max / feedback_current_max;
        deg_to_real = 1 / reduction_ratio;
    }
};

/**
 * @brief DJI 电机基类
 *
 * @tparam N 管理的电机数量
 */
template <uint8_t N>
class DjiMotorBase : public MotorBase<N>
{
  protected:
    /**
     * @brief 构造一组 DJI 电机对象
     * @param Init_id CAN 基准接收 ID（如 0x200）
     * @param recv_idxs 每个电机对应的接收相对 ID（如 {1,2,3,4}）
     * @param send_idxs 发送控制指令使用的 CAN ID（如 0x200）
     * @param params 单位换算参数
     */
    DjiMotorBase(uint16_t Init_id, const uint8_t (&recv_idxs)[N], uint32_t send_idxs, Parameters params)
        : init_address(Init_id), params_(params)
    {
        for (uint8_t i = 0; i < N; ++i)
        {
            recv_idxs_[i] = recv_idxs[i];
        }
        send_idxs_ = send_idxs;
    }

  public:
    /**
     * @brief 解析接收到的 CAN 帧并更新电机缓存状态
     *
     * 匹配帧 ID 与各电机接收 ID，解析 8 字节反馈数据。
     * 处理大端字节序，更新工程单位反馈与累计角度。
     */
    void Parse(const HAL::CAN::Frame &frame) override
    {
        const uint16_t received_id = frame.id;

        for (uint8_t i = 0; i < N; ++i)
        {
            if (received_id == init_address + recv_idxs_[i])
            {
                // 拷贝原始反馈数据
                memcpy(&feedback_[i], frame.data, sizeof(DjiMotorfeedback));

                // DJI 反馈为大端字节序，需转换为小端
                feedback_[i].angle = __builtin_bswap16(feedback_[i].angle);
                feedback_[i].velocity = __builtin_bswap16(feedback_[i].velocity);
                feedback_[i].current = __builtin_bswap16(feedback_[i].current);

                // 转换为工程单位
                Configure(i);

                // 收到有效反馈后刷新在线状态时间戳
                this->state_watch_[i].UpdateLastTime();
            }
        }
    }

    /**
     * @brief 将单个电机控制量写入共享的 8 字节发送帧
     * @param data 控制电流值（原始值，范围 -16384~16384）
     * @param id 电机序号（1~4）
     */
    void setCAN(int16_t data, int id)
    {
        msd.data[(id - 1) * 2] = data >> 8;
        msd.data[(id - 1) * 2 + 1] = data << 8 >> 8;
    }

    /**
     * @brief 发送已经组装完成的控制帧
     */
    void sendCAN()
    {
        HAL::CAN::Frame frame;
        frame.id = send_idxs_;
        frame.dlc = 8;
        memcpy(frame.data, msd.data, 8);
        frame.is_extended_id = false;
        frame.is_remote_frame = false;

        HAL::CAN::get_can_bus_instance().get_can1().send(frame);
    }

  protected:
    // DJI 电机原始反馈数据格式（8 字节）
    struct alignas(uint64_t) DjiMotorfeedback
    {
        int16_t angle;       // 转子机械角度（0~8191）
        int16_t velocity;    // 转子转速（rpm）
        int16_t current;     // 实际转矩电流
        uint8_t temperature; // 温度（摄氏度）
        uint8_t unused;      // 保留
    };

    Parameters CreateParams(double rr, double tc, double fmc, double mc, double er) const
    {
        return Parameters(rr, tc, fmc, mc, er);
    }

  private:
    /**
     * @brief 将原始反馈值转换为工程单位
     *
     * 处理 0/360 度跳变，保证累计角度连续。
     * 累计角度已乘以减速比换算到输出轴。
     */
    void Configure(size_t i)
    {
        const auto &params = params_;

        this->unit_data_[i].angle_Deg = feedback_[i].angle * params.encoder_to_deg;
        this->unit_data_[i].angle_Rad = this->unit_data_[i].angle_Deg * params.deg_to_rad;
        this->unit_data_[i].velocity_Rad = feedback_[i].velocity * params.rpm_to_radps;
        this->unit_data_[i].velocity_Rpm = feedback_[i].velocity * params.encoder_to_rpm;
        this->unit_data_[i].current_A = feedback_[i].current * params.feedback_to_current_coefficient;
        this->unit_data_[i].torque_Nm = feedback_[i].current * params.current_to_torque_coefficient;
        this->unit_data_[i].temperature_C = feedback_[i].temperature;

        double lastData = this->unit_data_[i].last_angle;
        double Data = this->unit_data_[i].angle_Deg;

        // 处理 0/360 度跳变，保证累计角度连续
        if (Data - lastData < -180)
            this->unit_data_[i].add_angle += (360 - lastData + Data) * params.deg_to_real;
        else if (Data - lastData > 180)
            this->unit_data_[i].add_angle += -(360 - Data + lastData) * params.deg_to_real;
        else
            this->unit_data_[i].add_angle += (Data - lastData) * params.deg_to_real;

        this->unit_data_[i].last_angle = Data;
    }

    const int16_t init_address;    // CAN 基准接收地址
    DjiMotorfeedback feedback_[N]; // 缓存的原始反馈数据
    uint8_t recv_idxs_[N];         // 接收相对 ID 列表
    uint32_t send_idxs_;           // 发送命令使用的 CAN ID
    HAL::CAN::Frame msd;           // 打包后的发送帧数据

  public:
    Parameters params_; // 当前使用的单位换算参数（Watch 可观察）
};

/**
 * @brief GM3508 电机参数预设
 *
 * M3508 + C620 电调，减速比 3591/187。
 * getVelocityRpm() 返回减速箱输出轴转速；getTorque() 返回输出轴估算力矩。
 * 官方输出轴等效力矩常数 0.3 Nm/A，最大电流按 20A 换算。
 */
template <uint8_t N>
class GM3508 : public DjiMotorBase<N>
{
  public:
    GM3508(uint16_t Init_id, const uint8_t (&recv_idxs)[N], uint32_t send_idxs)
        : DjiMotorBase<N>(
              Init_id,
              recv_idxs,
              send_idxs,
              Parameters(
                  GM3508_REDUCTION_RATIO,
                  GM3508_OUTPUT_TORQUE_CONSTANT_NM_PER_A / GM3508_REDUCTION_RATIO,
                  16384,
                  20,
                  8192))
    {
    }
};

// 全局电机实例：4 个 M3508，接收 ID 0x201~0x204，发送 ID 0x200
// 对应 robot_config.md 中左前/右前/左后/右后四个驱动轮
inline GM3508<4> Motor3508(0x200, {1, 2, 3, 4}, 0x200);

} // namespace BSP::Motor::Dji

#endif
