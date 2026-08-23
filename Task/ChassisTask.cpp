/**
 * @file ChassisTask.cpp
 * @brief 底盘控制任务实现
 *
 * 当前阶段：3508 四轮速度环控制（增量式 PID） + MG4005 四舵向串级 PID（角度环+速度环）
 *
 * ===== 轮向电机控制（3508） =====
 *
 * 数据流：
 *   Wheel_Data.tar_speed[i]（目标 rpm）
 *     ↓
 *   pid_vel_Wheel[i].GetPidInc(Kpid_3508_vel, 目标, 实际反馈, 16384)
 *     ↓
 *   Wheel_Data.final_3508_Out[i]（PID 输出，累积电流值）
 *     ↓
 *   Motor3508.setCAN(输出, i+1) → sendCAN()
 *
 * 安全保护：
 * - Wheel_Enable=0 时，3508 只发零电流（上电默认 0）
 * - kp=0 时，清除 PID 状态并输出零电流（增量式 PID 累积值不会自动归零）
 *
 * ===== 舵向电机控制（MG4005） =====
 *
 *
 * 串级 PID 数据流：
 *   Steer_Data.tar_angle[i]（目标角度，度）
 *     ↓
 *   Tools.NormalizeAngle(目标) → 归一化到 [0, 360)
 *     ↓
 *   Tools.ZeroCrossingProcessing(目标, 当前) → 跨零处理
 *     ↓
 *   pid_angle_Steer[i].GetPidPos（角度环，位置式）
 *     ↓ 输出：目标速度（rpm），限幅 ±300 rpm
 *   Steer_Data.tar_speed[i]
 *     ↓
 *   pid_vel_Steer[i].GetPidInc（速度环，增量式）
 *     ↓ 输出：力矩（-2048~2048）
 *   Steer_Data.final_4005_Out[i]
 *     ↓
 *   Motor4005.ctrl_Multi(力矩数组) → 内部已发送 CAN
 *
 * 安全保护（三重保护，防止上电疯转）：
 * 1. 使能保护：Steer_Enable=0 时，只发零力矩，不执行 PID
 * 2. 初始角度同步：首次使能时，tar_angle 自动同步为 cur_angle（保持当前位置）
 * 3. 离线保护：电机离线时，该电机只发零力矩
 *
 * 为什么需要初始角度同步：
 * - 上电时 tar_angle 初始化为 0，但电机当前角度可能是任意值（如 180°）
 * - 如果不同步，角度误差 = 0 - 180 = -180°，电机全力矩转向 0° → 疯转
 * - 同步后 tar_angle = 180°，角度误差 = 0，电机保持不动
 *
 * ===== 板间通信（云台→底盘）【新增】=====
 *
 * 数据流：
 *   云台 → CAN2 (0x205/0x206) → BoardComm::gimbal_to_chassis
 *     → getLX/getLY/getRotatingVel → 速度映射
 *
 * 安全保护：
 * - 云台离线时：isConnectOnline() 返回 false，速度输出归零
 *
 * ===== 调试方法（Keil Watch） =====
 *
 * 轮向电机：
 * - 修改 Wheel_Data.Wheel_Enable = 1 使能 3508
 * - 修改 Wheel_Data.tar_speed[0~3] 设置目标速度
 * - 修改 Kpid_3508_vel.kp 在线调参
 *
 * 舵向电机：
 * - 修改 Steer_Data.Steer_Enable = 1 开始控制（上电默认 0）
 * - 修改 Steer_Data.tar_angle[0~3] 设置目标角度
 * - 观察 Steer_Data.cur_angle[0~3] 当前角度
 * - 观察 Steer_Data.Steer_Online 电机在线状态
 * - 观察 Steer_Data.Steer_InitSync 是否已同步
 * - 修改 Kpid_4005_angle.kp 在线调角度环
 * - 修改 Kpid_4005_vel.kp 在线调速度环
 *
 * 板间通信：
 * - 观察 BoardComm_Data.LX/LY 云台遥控器数据
 * - 观察 BoardComm_Data.online 云台在线状态
 */
#include "ChassisTask.hpp"
#include "../APP/Variable.hpp"
#include "../BSP/Init.hpp"
#include "../BSP/Motor/Lk/Lk_motor.hpp"
#include "../Algorithm/Tools.hpp"
#include "../Algorithm/Calibration.hpp"
#include "../Algorithm/Kinematics.hpp"
#include "../BSP/Remote/DR16.hpp"
#include "../APP/RemoteControl.hpp"
#include "../APP/Vofa.hpp"
#include "../APP/Communication/BoardComm.hpp"

/**
 * ===== 底盘状态机【新增】=====
 *
 * 状态机位于 Chassis_Task_Loop 最顶层，先裁决整车状态再执行底层控制。
 *
 * 裁决规则（电平触发，无需锁存）：
 * - DR16 在线 且 switch_left==2 且 switch_right==2 → CHASSIS_STOP（双下急停）
 * - 其它情况（含遥控器离线）→ CHASSIS_REMOTE
 *
 * 为什么遥控器离线不强制进入 STOP：
 * - 原有 RemoteControl.MapToChassis() 已有离线保护：离线时 vx/vy/vw 清零
 * - 状态机只需负责"整车急停"语义，离线保护由底层负责，职责分离
 *
 * STOP 状态处理：
 * - 清零所有目标速度/角度
 * - 清除增量式 PID 累积值（3508 速度环、4005 速度环）
 * - 3508 发零电流、MG4005 发零力矩
 * - 摇杆无效（因为 STOP 分支直接 return，不调用 MapToChassis 输出到目标）
 */

/**
 * @brief 底盘状态机更新
 *
 * 根据 DR16 拨码开关裁决底盘状态。
 * 仅做状态裁决，不执行任何电机控制。
 *
 * 触发条件：DR16 在线 且 左右拨码开关均为"下"(==2)
 *
 * @note 调用频率：1kHz，由 Chassis_Task_Loop() 在最顶层调用
 */
static void ChassisState_Update(void)
{
    // ========== 急停判定逻辑（多数据源）==========
    // 数据源优先级：
    //   1. 云台遥控器（板间通信）- 比赛时主用
    //   2. 本地 DR16 遥控器 - 单独调试时使用
    // 只要有一个触发急停，就进入 STOP 状态

    bool estop_triggered = false;

    // ========== 检查云台急停信号 ==========
    if (BoardComm::gimbal_to_chassis.isConnectOnline())
    {
        // 云台在线：检查云台发送的急停标志
        if (BoardComm::gimbal_to_chassis.getStop())
        {
            estop_triggered = true;  // 云台触发急停
        }
    }

    // ========== 检查本地 DR16 急停信号 ==========
    if (DR16.IsOnline())
    {
        // 本地遥控器在线：检查左右开关是否都拨到下方（DOWN=2）
        // DR16 拨码开关编码：1=上, 2=下, 3=中, 0=未知
        if (Remote_Data.switch_left == 2 && Remote_Data.switch_right == 2)
        {
            estop_triggered = true;  // 本地遥控器触发急停
        }
    }

    // ========== 状态裁决 ==========
    if (estop_triggered)
    {
        ChassisState_Data.state = CHASSIS_STOP;
    }
    else
    {
        // 退出急停即恢复遥控器控制
        ChassisState_Data.state = CHASSIS_REMOTE;
    }
}

/**
 * @brief 底盘急停处理
 *
 * CHASSIS_STOP 状态下执行整车清零与零电流下发。
 * 该函数直接 return，不再执行后续 PID 与运动学，确保底盘完全失去控制。
 *
 * 处理内容：
 * 1. 清零所有目标速度/角度（防止恢复时残留目标导致跳变）
 * 2. 清除增量式 PID 累积值（3508 速度环、MG4005 速度环）
 *    - 位置式角度环无需清除（输出随误差自动归零）
 * 3. 3508 发零电流帧（4 个电机）
 * 4. MG4005 发零力矩帧（4 个电机）
 * 5. 底盘目标速度 vx/vy/vw 清零（摇杆无效的体现）
 *
 * @note 调用频率：1kHz，由 Chassis_Task_Loop() 在 CHASSIS_STOP 分支调用
 */
static void ChassisState_StopHandle(void)
{
    // 1. 清零所有目标值（恢复时不会残留旧目标导致跳变）
    for (int i = 0; i < 4; i++)
    {
        Wheel_Data.tar_speed[i] = 0;
        Steer_Data.tar_angle[i] = 0;
        Steer_Data.tar_speed[i] = 0;
        Steer_Data.final_4005_Out[i] = 0;
        Wheel_Data.final_3508_Out[i] = 0;
    }
    // 底盘目标速度清零（摇杆无效）
    Wheel_Data.vx = 0;
    Wheel_Data.vy = 0;
    Wheel_Data.vw = 0;

    // 2. 清除增量式 PID 累积值
    //    增量式 PID 的输出是历史累积值，不主动清零会导致恢复时输出不为 0
    //    位置式角度环输出随误差自动归零，无需单独清除
    for (int i = 0; i < 4; i++)
    {
        pid_vel_Wheel[i].clearPID();   // 3508 速度环
        pid_vel_Steer[i].clearPID();   // MG4005 速度环
        Ramp_Params.last_tar_speed[i] = 0.0f;
    }

    // 3. 3508 发零电流帧（触发 C620 电调反馈上报）
    BSP::Motor::Dji::Motor3508.setCAN(0, 1);
    BSP::Motor::Dji::Motor3508.setCAN(0, 2);
    BSP::Motor::Dji::Motor3508.setCAN(0, 3);
    BSP::Motor::Dji::Motor3508.setCAN(0, 4);
    BSP::Motor::Dji::Motor3508.sendCAN();

    // 4. MG4005 发零力矩帧（4 个舵向电机）
    int16_t zero_torque[4] = {0, 0, 0, 0};
    BSP::Motor::LK::Motor4005.ctrl_Multi(zero_torque);
}



/**
 * @brief 舵向控制子函数
 *
 * 执行流程：
 * 1. 获取 4 个 MG4005 当前角度和速度反馈
 * 2. 检查使能标志和电机在线状态
 * 3. 首次使能时同步目标角度为当前角度
 * 4. 角度环 PID：目标角度 → 目标速度
 * 5. 速度环 PID：目标速度 → 力矩输出
 * 6. 批量 CAN 力矩下发
 *
 * @note 调用频率：1kHz，由 Chassis_Task_Loop() 调用
 */
static void Steer_Task_Loop(void)
{
    // ===== 零位校准流程【新增】=====
    // 校准流程优先级高于控制流程，校准期间不执行控制
    if (Steer_Data.Calib_Enable)
    {
        switch (Steer_Data.Calib_Step)
        {
        case 0: // 等待开始
            // 用户手动将舵轮转到机械零位后，Watch 中设置 Calib_Enable=1
            // 系统自动进入下一步
            Steer_Data.Calib_Step = 1;
            break;

        case 1: // 记录 offset
            // 调用 Calibration.CalibrateZero() 记录当前编码器角度为 offset
            Calibration.CalibrateZero();
            Steer_Data.Calib_Step = 2;
            break;

        case 2: // 校准完成
            // 校准完成，清除使能标志
            Steer_Data.Calib_Enable = 0;
            Steer_Data.Calib_Step = 0;
            break;
        }

        // 校准期间只发零力矩，不执行控制
        int16_t zero_torque[4] = {0, 0, 0, 0};
        BSP::Motor::LK::Motor4005.ctrl_Multi(zero_torque);
        return;
    }

    // 1. 获取当前角度和速度反馈
    for (int i = 0; i < 4; i++)
    {
        // MG4005 反馈角度（度），原始编码器角度
        float raw_angle = BSP::Motor::LK::Motor4005.getAngleDeg(i + 1);

        // 记录编码器原始角度（用于调试）
        Steer_Data.encoder_angle[i] = raw_angle;

        // 计算真实角度（encoder - offset）
        float real_angle = Calibration.GetRealAngle(raw_angle, Steer_Data.offset[i]);

        // 归一化真实角度到 [0, 360)
        Steer_Data.real_angle[i] = Calibration.NormalizeRealAngle(real_angle);

        // 使用真实角度作为当前角度（运动学使用）
        Steer_Data.cur_angle[i] = Steer_Data.real_angle[i];

        // MG4005 反馈速度（rpm）
        Steer_Data.cur_speed[i] = BSP::Motor::LK::Motor4005.getVelocityRpm(i + 1);

        // MG4005 反馈实际扭矩（Nm），用于 Watch 观察与负载监控
        Steer_Data.torque_Nm[i] = BSP::Motor::LK::Motor4005.getTorque(i + 1);
    }

    // 2. 更新电机在线状态
    Steer_Data.Steer_Online = 0;
    for (int i = 0; i < 4; i++)
    {
        if (BSP::Motor::LK::Motor4005.isMotorOnline(i + 1))
            Steer_Data.Steer_Online |= (1 << i);
    }

    // 3. 使能保护：未使能时只发零力矩
    // 上电默认 Steer_Enable=0，必须在 Watch 中手动设为 1 才开始控制
    // 这样可以防止上电时 tar_angle=0 与实际角度不一致导致疯转
    if (!Steer_Data.Steer_Enable)
    {
        // 未使能：清除 PID 状态，发零力矩
        for (int i = 0; i < 4; i++)
        {
            pid_angle_Steer[i].clearPID();
            pid_vel_Steer[i].clearPID();
            Steer_Data.final_4005_Out[i] = 0;
            Steer_Data.tar_speed[i] = 0;
        }
        int16_t zero_torque[4] = {0, 0, 0, 0};
        BSP::Motor::LK::Motor4005.ctrl_Multi(zero_torque);
        return;
    }

    // 4. 初始角度同步：首次使能时，将 tar_angle 同步为 cur_angle
    // 这样电机保持当前位置不动，而不是冲向 tar_angle=0
    // 如果不同步：tar_angle=0, cur_angle=180 → 误差-180° → 疯转
    //
    // 【关键修复】必须等待电机反馈有效后才执行同步
    // 上电时 unit_data_[i] 是未定义值，CAN 反馈还没到达
    // 如果此时同步，tar_angle 会同步到错误值，后续真实反馈到达后产生大误差 → 乱转
    // 解决：只有所有 4 个电机都在线（反馈已到达）后才执行同步
    if (!Steer_Data.Steer_InitSync)
    {
        // 检查所有舵向电机是否都已在线（反馈已到达）
        // Steer_Online 位图：bit0~3 对应电机 1~4，1=在线
        bool all_online = (Steer_Data.Steer_Online == 0x0F);  // 0x0F = 所有 4 个电机在线

        if (all_online)
        {
            // 所有电机反馈已到达，可以安全同步
            for (int i = 0; i < 4; i++)
            {
                Steer_Data.tar_angle[i] = Steer_Data.cur_angle[i];
            }
            Steer_Data.Steer_InitSync = 1;
        }
        else
        {
            // 电机还没全部在线，反馈未到达，跳过 PID，发零力矩等待
            int16_t zero_torque[4] = {0, 0, 0, 0};
            BSP::Motor::LK::Motor4005.ctrl_Multi(zero_torque);
            return;  // 下一帧再检查
        }
    }

    // 5. kp=0 保护：增量式 PID 累积值不会自动归零
    // MG4005 速度环是增量式，kp=0 时必须清除 PID 状态并输出零力矩
    // 角度环是位置式，kp=0 时输出自动为 0，不需要额外处理
    if (Kpid_4005_vel.kp == 0)
    {
        // 清除速度环 PID 状态
        for (int i = 0; i < 4; i++)
        {
            pid_vel_Steer[i].clearPID();
            Steer_Data.final_4005_Out[i] = 0;
        }

        // MG4005 零力矩
        int16_t zero_torque[4] = {0, 0, 0, 0};
        BSP::Motor::LK::Motor4005.ctrl_Multi(zero_torque);
        return;
    }

    // ===== 运动学解算【新增】=====
    // 如果 Kinematics_Enable=1，执行逆向运动学解算
    // 否则，使用直接控制（手动设置 tar_speed 和 tar_angle）
    if (Wheel_Data.Kinematics_Enable)
    {
        // 设置当前舵向角度（用于就近转位处理）
        for (int i = 0; i < 4; i++)
        {
            Kinematics.SetCurrentSteerAngles(Steer_Data.cur_angle[i], i);
        }

        // 执行逆向运动学解算
        // 输入：Wheel_Data.vx, vy, vw
        // 输出：Wheel_Data.tar_speed[4], Steer_Data.tar_angle[4]
        Kinematics.InverseKinematics();
    }

    // 6. 角度环 PID（外环，位置式）
    for (int i = 0; i < 4; i++)
    {
        // 目标角度归一化到 [0, 360)
        float target_norm = Tools.NormalizeAngle(Steer_Data.tar_angle[i]);

        // 跨零处理：调整目标角度使其连续
        float target_processed = Tools.ZeroCrossingProcessing(target_norm, Steer_Data.cur_angle[i]);

        // 计算最短路径角度差（用于观察）
        Steer_Data.angle_diff[i] = Tools.MinAnglePath(target_norm, Steer_Data.cur_angle[i]);

        // 角度环位置式 PID
        // 输出为目标速度（rpm），限幅由 Steer_Data.max_steer_speed 控制（Watch 可在线修改）
        pid_angle_Steer[i].GetPidPos(
            Kpid_4005_angle,
            target_processed,
            Steer_Data.cur_angle[i],
            Steer_Data.max_steer_speed);

        Steer_Data.tar_speed[i] = pid_angle_Steer[i].GetCout();
    }

    // 7. 速度环 PID（内环，增量式）
    for (int i = 0; i < 4; i++)
    {
        // 【修复】速度为0时清除PID累积值，避免残留导致异常转动
        // 原因：增量式PID输出是历史累积值，不主动清零会导致残留输出
        // 效果：遥控器归中时，4005保持静止，不会乱转
        if (fabsf(Steer_Data.tar_speed[i]) < 0.1f)  // 速度死区
        {
            pid_vel_Steer[i].clearPID();
            Steer_Data.final_4005_Out[i] = 0;
        }
        else
        {
            pid_vel_Steer[i].GetPidInc(
                Kpid_4005_vel,
                Steer_Data.tar_speed[i],
                Steer_Data.cur_speed[i],
                16384.0f);

            Steer_Data.final_4005_Out[i] = pid_vel_Steer[i].GetCout();
        }
    }

    // 8. 批量 CAN 力矩下发
    // 离线保护：离线电机输出零力矩
    int16_t torque_array[4];
    for (int i = 0; i < 4; i++)
    {
        // 电机离线时输出零力矩，防止失控
        if (!(Steer_Data.Steer_Online & (1 << i)))
        {
            torque_array[i] = 0;
            Steer_Data.final_4005_Out[i] = 0;
        }
        else
        {
            torque_array[i] = (int16_t)Tools.clamp(Steer_Data.final_4005_Out[i], 16384, -16384);
        }
    }
    BSP::Motor::LK::Motor4005.ctrl_Multi(torque_array);

    // ===== 正运动学解算【新增】=====
    // 计算底盘实际速度反馈（用于调试和反馈控制）
    // 输入：Steer_Data.cur_speed[4], Steer_Data.real_angle[4]
    // 输出：Wheel_Data.vx_fdb, vy_fdb, vw_fdb
    if (Wheel_Data.Kinematics_Enable)
    {
        Kinematics.ForwardKinematics();
    }
}

/**
 * @brief 底盘控制任务主循环
 *
 * 执行流程：
 * 1. 轮向电机使能保护
 * 2. 4 个 3508 速度环增量式 PID 计算
 * 3. CAN 电流下发到 3508
 * 4. 舵向电机串级 PID 控制（调用 Steer_Task_Loop）
 *
 * @note 调用频率：1kHz（1ms 周期）
 *       在 main.c 主循环中调用
 */
extern "C" void Chassis_Task_Loop(void)
{
    // ========== 板间通信更新【已移至 CommTask】==========
    // 周期检查云台连接状态，更新调试变量
    // 调用频率：1kHz
    // BoardComm::gimbal_to_chassis.Update();  // 已在 freertos.c 的 CommTask 中调用

    // ===== VOFA串口发送【关键修复：移到函数开头】=====
    // 【为什么必须放在这里】
    // 原代码将VOFA发送放在函数底部，但前面有多个安全保护分支直接return：
    //   - CHASSIS_STOP 急停分支 → return
    //   - Wheel_Enable=0 未使能分支 → return（上电默认就是这个！）
    //   - kp=0 参数保护分支 → return
    // 导致：只有底盘完全正常运转时才发送VOFA，上电常态下根本不执行
    // 【修复思路】
    // 将VOFA发送解耦到函数最开头，确保无论电机状态如何都能稳定上报数据
    // 这样调参时（kp=0、Enable=0）也能看到波形
    static uint8_t vofa_counter = 0;
    vofa_counter++;
    bool send_vofa = (vofa_counter >= 2);  // 500Hz降频（每2帧发一次）

    if (send_vofa)
    {
        vofa_counter = 0;  // 重置计数器

        // 发送底盘ID1电机的目标与反馈值
        // Channel 0: 3508 ID1 目标速度（rpm）
        // Channel 1: 3508 ID1 实际速度（rpm）
        // Channel 2: 4005 ID1 目标角度（°）
        // Channel 3: 4005 ID1 实际角度（°）
        // Channel 4: 4005 ID1 目标速度（rpm）
        // Channel 5: 4005 ID1 实际速度（rpm）
        APP::Vofa.Send6Floats(
            Wheel_Data.tar_speed[0],                        // Channel 0: 3508 ID1 目标速度（rpm）
            BSP::Motor::Dji::Motor3508.getVelocityRpm(1),   // Channel 1: 3508 ID1 实际速度（rpm）
            Steer_Data.tar_angle[0],                        // Channel 2: 4005 ID1 目标角度（°）
            Steer_Data.cur_angle[0],                        // Channel 3: 4005 ID1 实际角度（°）
            Steer_Data.tar_speed[0],                        // Channel 4: 4005 ID1 目标速度（rpm）
            Steer_Data.cur_speed[0]                         // Channel 5: 4005 ID1 实际速度（rpm）
        );
    }

    // ===== 顶层状态机裁决【新增】=====
    // 先裁决整车状态，再决定是否执行底层控制
    // 双下(S1==2 && S2==2) → CHASSIS_STOP；否则 → CHASSIS_REMOTE
    ChassisState_Update();

    // ===== 急停优先处理【新增】=====
    // CHASSIS_STOP：清零所有目标/PID 累积值，发零电流，摇杆无效
    // 该分支直接 return，不再执行运动学与 PID，确保底盘完全失去控制
    if (ChassisState_Data.state == CHASSIS_STOP)
    {
        ChassisState_StopHandle();
        return;
    }

    // ===== 遥控器速度映射【新增】=====
    // 仅在 CHASSIS_REMOTE 状态下执行：摇杆有效
    // 将遥控器摇杆值映射到底盘速度（vx, vy, vw）
    // 更新到 Wheel_Data.vx/vy/vw，供运动学解算使用
    // 安全保护：遥控器离线时输出 0
    RemoteControl.MapToChassis();

    // 1. 使能保护：未使能时只发零电流
    // 上电默认 Wheel_Enable=0，必须在 Watch 中手动设为 1
    if (!Wheel_Data.Wheel_Enable)
    {
        // 3508 零电流
        BSP::Motor::Dji::Motor3508.setCAN(0, 1);
        BSP::Motor::Dji::Motor3508.setCAN(0, 2);
        BSP::Motor::Dji::Motor3508.setCAN(0, 3);
        BSP::Motor::Dji::Motor3508.setCAN(0, 4);
        BSP::Motor::Dji::Motor3508.sendCAN();

        // 清除 PID 状态
        for (int i = 0; i < 4; i++)
        {
            pid_vel_Wheel[i].clearPID();
            Wheel_Data.final_3508_Out[i] = 0;
            Ramp_Params.last_tar_speed[i] = 0.0f;
        }

        // MG4005 仍然调用 Steer_Task_Loop（内部有自己的使能保护）
        Steer_Task_Loop();
        return;
    }

    // 2. kp=0 保护：增量式 PID 累积值不会自动归零
    // 当 kp=0 时，必须清除 PID 状态并输出零电流
    if (Kpid_3508_vel.kp == 0)
    {
        // 清除 PID 状态
        for (int i = 0; i < 4; i++)
        {
            pid_vel_Wheel[i].clearPID();
            Wheel_Data.final_3508_Out[i] = 0;
            Ramp_Params.last_tar_speed[i] = 0.0f;
        }

        // 3508 零电流
        BSP::Motor::Dji::Motor3508.setCAN(0, 1);
        BSP::Motor::Dji::Motor3508.setCAN(0, 2);
        BSP::Motor::Dji::Motor3508.setCAN(0, 3);
        BSP::Motor::Dji::Motor3508.setCAN(0, 4);
        BSP::Motor::Dji::Motor3508.sendCAN();

        // MG4005 仍然调用 Steer_Task_Loop（内部有自己的 kp=0 保护）
        Steer_Task_Loop();
        return;
    }

    // 3. 3508 速度环增量式 PID 计算 + 斜坡规划
    // 【新增斜坡规划】解决快速拨动遥控器导致的失控问题
    // 原理：增量式PID的ΔP响应误差变化率，快速拨动导致误差突变，ΔP巨大，引发失控
    // 解决：限制目标速度变化率，避免误差突变，ΔP不会巨大，PID平滑响应
    //
    // 斜坡计算：
    // max_delta_per_frame = max_rate * control_period
    // 例如：max_rate=1000 rpm/s, control_period=0.001s → 每帧最多改变1 rpm
    // 快速拨动：tar_speed突变到100 → ramped_tar_speed逐步增大（每帧+1）
    // 匀速拨动：tar_speed逐步增大 → ramped_tar_speed跟随（变化率未超限）
    //
    // PID失控修复：
    // 目标归零时清除PID累积值，避免cout残留导致电机失控旋转
    for (int i = 0; i < 4; i++)
    {
        // ===== 步骤1：斜坡规划（限制目标速度变化率）=====
        float target = Wheel_Data.tar_speed[i];           // 原始目标（可能突变）
        float last = Ramp_Params.last_tar_speed[i];       // 上次目标（上次斜坡输出）
        float max_delta = fabsf(Ramp_Params.max_rate) * Ramp_Params.control_period;

        // 计算目标变化量
        float delta = target - last;

        // 限制变化量：正向变化不超过max_delta，反向变化不超过-max_delta
        if (delta > max_delta)
            delta = max_delta;
        else if (delta < -max_delta)
            delta = -max_delta;

        // 斜坡后的目标值：上次目标 + 限制后的变化量
        float ramped_tar_speed = last + delta;

        // 保存斜坡后的目标值，供下次计算使用
        Ramp_Params.last_tar_speed[i] = ramped_tar_speed;

        // ===== 步骤2：PID计算（用斜坡后的目标）=====
        // 目标归零时：不清除PID，让增量式PID自然制动
        // 增量式PID特性：误差=-feedback → ΔI累积负值 → cout变为反向电流 → 主动制动
        //
        // 原理：
        // - 目标归零：tar_speed=0
        // - 误差：0 - feedback = -feedback（负值）
        // - ΔI：ki * (-feedback)，每帧累积负值
        // - cout：逐渐变为负值（反向电流）
        // - 电机输出反向力矩 → 主动制动，底盘快速停下
        //
        // 注意：
        // - 增量式PID的积分项不会累积历史误差，只累积当前误差
        // - 当feedback接近零时，ΔI接近零，cout稳定，电机自然停止
        // - 如果反馈完全为0，误差为0，ΔI为0，cout不再变化，电机输出恒定值（可能残留）
        // - 残留累积可能导致低速抖动，后续可添加速度死区检测清除PID
        pid_vel_Wheel[i].GetPidInc(
            Kpid_3508_vel,
            ramped_tar_speed,  // 可能为0（归零时）
            BSP::Motor::Dji::Motor3508.getVelocityRpm(i + 1),
            16384.0f);
        Wheel_Data.final_3508_Out[i] = pid_vel_Wheel[i].GetCout();
    }

    // 4. CAN 电流下发到 3508（500Hz降频）
    //    使用计数器实现：每2次循环发送1次CAN
    //    PID控制仍为1kHz，只是CAN发送频率降低
    static uint8_t can_send_counter = 0;
    can_send_counter++;

    if (can_send_counter >= 2)  // 每2帧发送1次 → 500Hz
    {
        can_send_counter = 0;  // 重置计数器

        // 组装并发送CAN帧
        for (int i = 0; i < 4; i++)
        {
            BSP::Motor::Dji::Motor3508.setCAN(
                Tools.clamp(Wheel_Data.final_3508_Out[i], 16384, -16384),
                i + 1);
        }
        BSP::Motor::Dji::Motor3508.sendCAN();
    }

    // 5. MG4005 舵向串级 PID 控制（500Hz降频）
    //    MG4005 内部也使用计数器降频，保持与3508一致
    static uint8_t mg4005_send_counter = 0;
    mg4005_send_counter++;

    if (mg4005_send_counter >= 2)  // 每2帧发送1次 → 500Hz
    {
        mg4005_send_counter = 0;  // 重置计数器
        Steer_Task_Loop();
    }
}
