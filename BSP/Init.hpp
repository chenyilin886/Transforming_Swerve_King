/**
 * @file Init.hpp
 * @brief BSP 初始化接口与调试变量声明
 *
 * Day1 阶段：仅初始化 CAN 总线，提供电机反馈调试变量供 Keil Watch 观察。
 * 后续阶段在此扩展 UART/定时器/遥控器等初始化。
 *
 * 所有符号均使用 C 链接，确保：
 * 1. main.c 可直接调用 Init/Chassis_* 函数
 * 2. chassis_debug 变量符号无 C++ 名称修饰，Keil Watch 可直接添加观察
 */
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 全局初始化入口
 *
 * 调用顺序：HAL_Init → SystemClock → MX_GPIO_Init → MX_CANx_Init → Init()
 * 当前阶段仅初始化 CAN 总线单例（触发过滤器配置+启动+中断使能）。
 */
void Init();

/**
 * @brief 刷新调试变量（从电机反馈拷贝到 chassis_debug）
 *
 * 在主循环中周期调用，将 Motor3508/Motor4005 的反馈同步到扁平数组，
 * 方便 Keil Watch 集中观察。
 */
void Chassis_DebugUpdate();

/**
 * @brief 发送零电流控制帧到 M3508
 *
 * 向 0x200 发送 4 个电机的零电流帧，触发 C620 电调上报反馈。
 * Day1 验证 CAN 通信时调用，确保电机不转动但反馈持续更新。
 */
void Chassis_SendZeroCurrent();

/**
 * @brief 底盘调试变量结构体
 *
 * 在 Keil Watch 窗口中添加 chassis_debug 即可实时观察全部电机反馈。
 * 由 Chassis_DebugUpdate() 在主循环中周期刷新。
 */
typedef struct
{
    /* ===== 4 个 M3508 驱动电机反馈 ===== */
    float drive_angle_deg[4];   // 单圈角度（度），范围 [0,360)
    float drive_speed_rpm[4];   // 减速箱输出轴转速（rpm）
    float drive_current_a[4];   // 电流（A）
    float drive_temp_c[4];      // 温度（摄氏度）

    /* ===== 4 个 MG4005 舵向电机反馈 ===== */
    float steer_angle_deg[4];   // 单圈角度（度），范围 [0,360)
    float steer_speed_rpm[4];   // 转速（rpm）
    float steer_current_a[4];   // 电流（A）

    /* ===== 在线状态 ===== */
    uint8_t drive_online;       // 驱动电机在线位图（bit0~3 对应电机1~4）
    uint8_t steer_online;       // 舵向电机在线位图
    uint8_t first_offline;      // 第一个离线电机编号（0=全部在线）
} chassis_debug_t;

// 全局调试变量实例，Watch 窗口直接添加 chassis_debug 即可观察
extern chassis_debug_t chassis_debug;

#ifdef __cplusplus
}
#endif
