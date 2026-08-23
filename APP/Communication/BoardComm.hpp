/**
 * @file BoardComm.hpp
 * @brief 底盘-云台板间通信管理（CAN2）
 *
 * 设计原因：
 *   底盘和云台分属两块MCU，需要通过CAN总线交换数据：
 *   - 云台→底盘：遥控器通道、云台角度、控制模式
 *   - 底盘→云台：裁判系统数据（热量、发射速度）
 *
 * 继承参考工程设计：
 *   - 帧头校验（0xA5 / 0x21 0x12）
 *   - 超时检测（500ms）
 *   - 重试发送（3次）
 *   - packed struct 紧凑布局
 *   - 16字节数据分两帧传输（0x205/0x206 接收，0x207/0x208 发送）
 *
 * 数据流（发送）：
 *   裁判系统数据
 *     → Chassis_to_Gimbal::Update()
 *       → 填充 booster 结构体
 *         → Transmit() → CAN2 发送 0x207/0x208
 *
 * 数据流（接收）：
 *   CAN2 中断 → HAL_CAN_RxFifo1MsgPendingCallback
 *     → Gimbal_to_Chassis::HandleCANMessage()
 *       → 解析 0x205/0x206 → direction/chassis_mode/ui_list
 *
 * 使用方式：
 *   1. 在 freertos.c 中创建通信任务：
 *      void CommunicationTask(void *argument);
 *
 *   2. 周期调用：
 *      gimbal_to_chassis.Update();      // 检查超时
 *      chassis_to_gimbal.Transmit();    // 发送数据
 *
 *   3. 在 CAN 回调中：
 *      gimbal_to_chassis.HandleCANMessage(frame.id, frame.data);
 *
 *   4. 底盘任务读取：
 *      gimbal_to_chassis.getLX()
 *      gimbal_to_chassis.getLY()
 *      gimbal_to_chassis.getEncoderAngleErr()
 *
 * @note 完全继承参考工程 H_SG_Chassis 的 CommunicationTask 架构
 *       数据内容与云台端保持一致
 */

#pragma once

#include "main.h"
#include <cstdint>
#include <cstring>
#include "../BSP/Common/StateWatch/state_watch.hpp"

// ========================================================================
// CAN 帧ID定义（完全继承参考工程）
// ========================================================================
// 注意：宏定义必须在 namespace 外部，因为 #define 不受 namespace 限制
#define CAN_G2C_FRAME1_ID 0x205  // 云台→底盘 帧1
#define CAN_G2C_FRAME2_ID 0x206  // 云台→底盘 帧2

#define CAN_C2G_FRAME1_ID 0x207  // 底盘→云台 帧1
#define CAN_C2G_FRAME2_ID 0x208  // 底盘→云台 帧2

namespace BoardComm
{

// ========================================================================
// 云台→底盘数据结构（完全继承云台定义）
// ========================================================================

/**
 * @brief 方向控制数据
 *
 * 字段说明：
 *   LX/LY             : 遥控器右摇杆（X/Y轴），范围 0-220，中值 110
 *   Rotating_vel      : 小陀螺模式速度（范围 0-220，中值 110）
 *   Yaw_encoder_angle_err : 云台相对底盘的角度误差（rad）
 *   target_offset_angle    : 目标偏角（预留）
 *   wheel             : 遥控器拨轮值，范围 [-127, 127]，中值 0
 *
 * @note uint8_t 类型数据映射到 [0, 220]，中值为 110
 *       int8_t 类型数据范围 [-127, 127]，中值为 0
 *       float 类型直接传输原始值
 */
struct __attribute__((packed)) Direction_t
{
    uint8_t LX;                     // 右摇杆X通道（0-220，中值110）
    uint8_t LY;                     // 右摇杆Y通道（0-220，中值110）
    uint8_t Rotating_vel;           // 小陀螺速度（0-220，中值110）
    float Yaw_encoder_angle_err;    // gimbal yaw encoder raw angle (rad), legacy field name
    uint8_t target_offset_angle;    // 目标偏角（预留）
    int8_t wheel;                   // 拨轮值（-127~127，中值0）
};

/**
 * @brief 底盘控制模式（位域）
 *
 * 位域说明：
 *   Universal_mode : 通用模式
 *   Follow_mode    : 跟随模式（底盘跟随云台）
 *   Rotating_mode  : 小陀螺模式
 *   KeyBoard_mode  : 键盘模式
 *   stop           : 停止模式
 *
 * @note 使用位域节省传输带宽
 */
struct __attribute__((packed)) ChassisMode_t
{
    uint8_t Universal_mode : 1;  // 通用模式
    uint8_t Follow_mode : 1;     // 跟随模式
    uint8_t Rotating_mode : 1;   // 小陀螺模式
    uint8_t KeyBoard_mode : 1;   // 键盘模式
    uint8_t stop : 1;            // 停止模式
};

/**
 * @brief UI及视觉相关数据
 *
 * 字段说明：
 *   MCL/BP/UI_F5    : UI相关标志位（预留）
 *   Vision          : 视觉状态（2bit）
 *   friction_enabled: 摩擦轮使能状态
 *   aim_x/aim_y     : 瞄准点坐标（预留）
 *   projectile_count: 弹丸计数（预留）
 *
 * @note 当前阶段暂不使用，预留扩展
 */
struct __attribute__((packed)) UiList_t
{
    uint8_t MCL : 1;              // UI预留
    uint8_t BP : 1;               // UI预留
    uint8_t UI_F5 : 1;            // UI预留
    uint8_t Shift : 1;            // Shift键状态
    uint8_t Vision : 2;           // 视觉状态
    uint8_t friction_enabled : 1; // 摩擦轮使能
    uint8_t aim_x;                // 瞄准点X（预留）
    uint8_t aim_y;                // 瞄准点Y（预留）
    int16_t projectile_count;     // 弹丸计数（预留）
};

// ========================================================================
// 底盘→云台数据结构（完全继承参考工程）
// ========================================================================

/**
 * @brief 裁判系统数据帧1（底盘→云台）
 *
 * 帧头：0x21 0x12
 * 内容：电容冷却时间 / 热量上限 / 当前热量
 */
struct __attribute__((packed)) Booster_t
{
    uint8_t heat_one;              // 帧头1: 0x21
    uint8_t heat_two;              // 帧头2: 0x12
    uint16_t booster_heat_cd;      // 电容冷却时间
    uint16_t booster_heat_max;     // 热量上限
    uint16_t booster_now_heat;     // 当前热量
    float launch_speed;            // 发射速度(m/s)
};

// ========================================================================
// 云台→底盘板间通信管理类
// ========================================================================

/**
 * @brief 云台→底盘板间通信管理（接收端）
 *
 * 职责：
 *   1. 接收云台发送的遥控器通道 / 云台角度 / 模式状态（CAN2, 0x205/0x206）
 *   2. 数据解包 / 校验
 *   3. 提供数据查询接口
 *
 * 设计原则：
 *   - 继承参考工程架构
 *   - 数据内容与云台端保持一致
 *   - 支持超时检测和连接状态监测
 */
class Gimbal_to_Chassis
{
public:
    /**
     * @brief 构造函数
     */
    Gimbal_to_Chassis();

    /**
     * @brief 初始化
     */
    void Init();

    /**
     * @brief 处理CAN接收消息
     * @param std_id CAN帧ID
     * @param data 数据指针
     */
    void HandleCANMessage(uint32_t std_id, uint8_t* data);

    /**
     * @brief 周期更新（检查超时）
     */
    void Update();

    // ========== 数据获取接口 ==========

    /**
     * @brief 获取右摇杆X通道（归一化到[-1.0, 1.0]）
     * @return 归一化值
     */
    float getLX();

    /**
     * @brief 获取右摇杆Y通道（归一化到[-1.0, 1.0]）
     * @return 归一化值
     */
    float getLY();

    /**
     * @brief 获取小陀螺速度（归一化到[-1.0, 1.0]）
     * @return 归一化值
     */
    float getRotatingVel();

    /**
     * @brief 获取拨轮值（归一化到[-1.0, 1.0]）
     * @return 归一化值
     */
    float getWheel();

    /**
     * @brief 获取云台-底盘角度误差（rad）
     * @return 角度误差
     */
    float getEncoderAngleErr();

    /**
     * @brief 获取目标偏角（预留）
     * @return 目标偏角
     */
    float getTargetOffsetAngle();

    // ========== 模式获取接口 ==========

    bool getUniversal() { return chassis_mode_.Universal_mode; }
    bool getFollow() { return chassis_mode_.Follow_mode; }
    bool getRotating() { return chassis_mode_.Rotating_mode; }
    bool getKeyBoard() { return chassis_mode_.KeyBoard_mode; }
    bool getStop() { return chassis_mode_.stop; }

    // ========== UI/视觉接口 ==========

    bool getShift() { return ui_list_.Shift; }
    uint8_t getVisionMode() { return ui_list_.Vision; }
    bool getFrictionEnabled() { return ui_list_.friction_enabled; }
    uint8_t getAimX() { return ui_list_.aim_x; }
    uint8_t getAimY() { return ui_list_.aim_y; }
    int16_t getProjectileCount() { return ui_list_.projectile_count; }

    // ========== 连接状态接口 ==========

    /**
     * @brief 检查云台是否在线
     * @return true=在线，false=离线
     */
    bool isConnectOnline();

    /**
     * @brief 获取最后接收时间戳
     * @return 时间戳（ms）
     */
    uint32_t getLastFrameTime() { return last_frame_time_; }

private:
    // ========== 接收解析 ==========

    /**
     * @brief 解析CAN帧
     */
    void ParseCANFrame(uint32_t std_id, uint8_t* data);

    /**
     * @brief 处理接收数据
     */
    void ProcessReceivedData();

    /**
     * @brief Calculate chassis follow yaw error from gimbal yaw encoder raw angle.
     */
    float CalcYawEncoderAngleErr();

    /**
     * @brief 重置接收缓冲
     */
    void ResetRxAssembly();

    // ========== 数据成员 ==========

    Direction_t direction_;           // 方向数据
    ChassisMode_t chassis_mode_;      // 模式数据
    UiList_t ui_list_;                // UI数据

    uint8_t rx_buffer_[16];           // 接收缓冲（15字节+1字节对齐）
    bool frame1_received_ = false;    // 帧1接收标志
    bool frame2_received_ = false;    // 帧2接收标志

    uint32_t last_frame_time_ = 0;    // 最后接收时间戳
    static constexpr uint32_t FRAME_TIMEOUT = 500; // 超时阈值（ms）

    BSP::WATCH_STATE::StateWatch state_watch_; // 状态监视器（800ms超时）

    uint8_t raw_chassis_mode_;        // 原始模式字节（用于Watch）
};

// ========================================================================
// 底盘→云台板间通信管理类
// ========================================================================

/**
 * @brief 底盘→云台板间通信管理（发送端）
 *
 * 职责：
 *   1. 定时发送裁判系统数据（CAN2, 0x207/0x208）
 *   2. 数据打包 / 校验
 *
 * 设计原则：
 *   - 继承参考工程架构
 *   - 数据内容与云台端保持一致
 */
class Chassis_to_Gimbal
{
public:
    /**
     * @brief 构造函数
     */
    Chassis_to_Gimbal();

    /**
     * @brief 初始化
     */
    void Init();

    /**
     * @brief 发送CAN帧
     */
    void Transmit();

    // ========== 数据设置接口 ==========

    /**
     * @brief 设置当前热量
     */
    void setNowBoosterHeat(uint16_t now_heat);

    /**
     * @brief 设置热量上限
     */
    void setBoosterMAX(uint16_t booster_max_heat);

    /**
     * @brief 设置冷却时间
     */
    void setBoosterCd(uint16_t cd);

    /**
     * @brief 设置发射速度
     */
    void setLaunchSpeed(float speed);

private:
    Booster_t booster_;               // 裁判系统数据
    uint8_t tx_buffer_[16];           // 发送缓冲
};

// ========================================================================
// 全局实例声明
// ========================================================================

extern Gimbal_to_Chassis gimbal_to_chassis;
extern Chassis_to_Gimbal chassis_to_gimbal;

} // namespace BoardComm