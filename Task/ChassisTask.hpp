/**
 * @file ChassisTask.hpp
 * @brief 底盘控制任务
 *
 * 当前阶段：底盘状态机 + 3508 四轮速度环控制 + MG4005 四舵向串级 PID（角度环+速度环）
 *
 * 功能：
 * - 底盘状态机：CHASSIS_STOP（急停）/ CHASSIS_REMOTE（遥控器控制）【新增】
 * - 轮向电机：4 个 3508 速度环 PID 计算
 * - 舵向电机：4 个 MG4005 串级 PID（角度环 + 速度环）
 * - 最短路径选择（避免舵向转360度）
 * - 跨零处理（处理0/360度跳变）
 * - CAN 电流/力矩下发
 *
 * 状态机：
 * - 双下(DR16 S1==2 && S2==2) → CHASSIS_STOP：清零+零电流，摇杆无效
 * - 其它 → CHASSIS_REMOTE：正常遥控器控制
 *
 * 调用方式：在 FreeRTOS chassisTask 线程中以 1ms 周期调用 Chassis_Task_Loop()
 *
 * 调试变量：
 * 轮向电机：
 * - Wheel_Data.tar_speed[i]：目标速度（rpm）
 * - pid_vel_Wheel[i].pid.now_e：速度误差
 * - pid_vel_Wheel[i].pid.cout：PID 输出
 * - Kpid_3508_vel.kp/ki/kd：在线调参
 *
 * 舵向电机：
 * - Steer_Data.tar_angle[i]：目标角度（度）
 * - Steer_Data.cur_angle[i]：当前角度（度）
 * - Steer_Data.angle_diff[i]：角度差（最短路径）
 * - pid_angle_Steer[i].pid.now_e：角度误差
 * - pid_angle_Steer[i].pid.cout：PID 输出（目标速度）
 * - pid_vel_Steer[i].pid.cout：PID 输出（力矩）
 * - Kpid_4005_angle.kp/ki/kd：在线调角度环
 * - Kpid_4005_vel.kp/ki/kd：在线调速度环
 *
 * 状态机：
 * - ChassisState_Data.state：当前状态（0=STOP, 1=REMOTE）
 * - ChassisState_Data.last_state：上一状态
 * - ChassisState_Data.stop_trigger：急停触发标志
 * - ChassisState_Data.state_change_cnt：状态切换次数
 */
#pragma once

#include "../BSP/stdxxx.hpp"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 底盘控制任务主循环
 * @note 调用频率：1kHz（1ms 周期）
 *       在 main.c 主循环中调用
 */
extern void Chassis_Task_Loop(void);

#ifdef __cplusplus
}
#endif