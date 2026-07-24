/**
 * @file Init.cpp
 * @brief BSP 初始化实现与调试变量定义
 *
 * Day1 阶段：初始化 CAN 总线，提供电机反馈调试变量。
 * 继承旧工程结构，精简为底盘 CAN 通信所需最小集。
 */
#include "Init.hpp"
#include "../HAL/CAN/can_hal.hpp"
#include "Motor/Dji/DjiMotor.hpp"
#include "Motor/Lk/Lk_motor.hpp"
#include "Remote/DR16.hpp"
#include "../APP/Communication/BoardComm.hpp"

// 全局调试变量实例
chassis_debug_t chassis_debug = {0};

// 初始化完成标志，供外部确认初始化状态
bool InitFlag = false;

/**
 * @brief 全局初始化
 *
 * 获取 CAN 总线单例时自动触发：
 * - 配置 CAN1/CAN2 过滤器
 * - 启动 CAN1/CAN2
 * - 使能接收中断
 * 
 * 随后使能 MG4005 舵向电机，触发其开始上报反馈。
 * 初始化板间通信模块（云台→底盘数据接收）。
 */
extern "C" void Init()
{
    // 获取 CAN 总线单例，首次调用自动完成 init + start + 中断使能
    HAL::CAN::get_can_bus_instance();

    // 使能 4 个 MG4005 舵向电机（LK-TECH 电机需要先发送使能指令才会上报反馈）
    BSP::Motor::LK::Motor4005.On(1);
    BSP::Motor::LK::Motor4005.On(2);
    BSP::Motor::LK::Motor4005.On(3);
    BSP::Motor::LK::Motor4005.On(4);

    // 初始化 DR16 遥控器（启动 UART3 DMA + 空闲中断接收）
    DR16.Init();

    // ========== 初始化板间通信（云台→底盘）==========
    BoardComm::gimbal_to_chassis.Init();
    BoardComm::chassis_to_gimbal.Init();

    InitFlag = true;
}

/**
 * @brief 发送零电流控制帧到 M3508 和 MG4005
 *
 * M3508：向 0x200 发送 4 个电机的零电流帧，触发 C620 电调上报反馈。
 * MG4005：向 0x280 发送广播零力矩帧，维持电机反馈上报。
 */
extern "C" void Chassis_SendZeroCurrent()
{
    // M3508 零电流帧
    BSP::Motor::Dji::Motor3508.setCAN(0, 1);
    BSP::Motor::Dji::Motor3508.setCAN(0, 2);
    BSP::Motor::Dji::Motor3508.setCAN(0, 3);
    BSP::Motor::Dji::Motor3508.setCAN(0, 4);
    BSP::Motor::Dji::Motor3508.sendCAN();

    // MG4005 广播零力矩帧（维持反馈上报）
    int16_t zero_torque[4] = {0, 0, 0, 0};
    BSP::Motor::LK::Motor4005.ctrl_Multi(zero_torque);
}

/**
 * @brief 刷新调试变量
 *
 * 将电机反馈从 MotorBase 内部结构拷贝到扁平数组，
 * 便于 Keil Watch 集中观察。在主循环周期调用。
 */
extern "C" void Chassis_DebugUpdate()
{
    // 刷新 4 个 M3508 驱动电机反馈
    for (int i = 0; i < 4; i++)
    {
        chassis_debug.drive_angle_deg[i]  = BSP::Motor::Dji::Motor3508.getAngleDeg(i + 1);
        chassis_debug.drive_speed_rpm[i]  = BSP::Motor::Dji::Motor3508.getVelocityRpm(i + 1);
        chassis_debug.drive_current_a[i] = BSP::Motor::Dji::Motor3508.getCurrent(i + 1);
        chassis_debug.drive_temp_c[i]    = BSP::Motor::Dji::Motor3508.getTemperature(i + 1);
    }

    // 刷新 4 个 MG4005 舵向电机反馈
    for (int i = 0; i < 4; i++)
    {
        chassis_debug.steer_angle_deg[i]  = BSP::Motor::LK::Motor4005.getAngleDeg(i + 1);
        chassis_debug.steer_speed_rpm[i]   = BSP::Motor::LK::Motor4005.getVelocityRpm(i + 1);
        chassis_debug.steer_current_a[i]   = BSP::Motor::LK::Motor4005.getCurrent(i + 1);
    }

    // 在线状态检查
    chassis_debug.drive_online = 0;
    chassis_debug.steer_online = 0;
    for (int i = 0; i < 4; i++)
    {
        if (BSP::Motor::Dji::Motor3508.isMotorOnline(i + 1))
            chassis_debug.drive_online |= (1 << i);
        if (BSP::Motor::LK::Motor4005.isMotorOnline(i + 1))
            chassis_debug.steer_online |= (1 << i);
    }

    // 第一个离线电机编号（0=全部在线）
    uint8_t off = BSP::Motor::Dji::Motor3508.getFirstOfflineMotorId();
    if (off == 0)
        off = BSP::Motor::LK::Motor4005.getFirstOfflineMotorId();
    chassis_debug.first_offline = off;
}

