/**
 * @file DR16.hpp
 * @brief DR16 遥控器解析类声明
 *
 * 继承旧工程 Dbus.hpp 的数据结构和解析逻辑，适配当前项目。
 *
 * 数据流：
 *   DR16 → UART3 DMA → HAL_UARTEx_RxEventCallback → DR16.Parse() → Remote_Data
 *
 * 帧格式（18 字节）：
 * - Part1（6 字节）：4 个摇杆通道 + 2 个拨码开关
 * - Part2（8 字节）：鼠标速度 + 鼠标按键（暂不解析）
 * - Part3（4 字节）：键盘（2 字节，暂不解析）+ 拨轮（2 字节）
 *
 * 摇杆通道归一化：
 * - 原始值范围：0~2047（11 位）
 * - 中心值：1024
 * - 归一化公式：(raw - 1024) / 660.0
 * - 归一化范围：-1.0~1.0
 *
 * 拨轮归一化：
 * - 原始值范围：0~2047（11 位）
 * - 中心值：1024
 * - 归一化公式：(1024 - raw) / 660.0
 * - 归一化范围：-1.0~1.0（后拉为正，前推为负）
 *
 * 调试方法：
 * - Watch 中观察 Remote_Data.channel[0~3]（摇杆值）
 * - Watch 中观察 Remote_Data.switch_left/right（拨码开关）
 * - Watch 中观察 Remote_Data.dial_wheel（拨轮值）
 * - Watch 中观察 Remote_Data.online（在线状态）
 *
 * @note 暂时只解析摇杆、拨码开关和拨轮，鼠标/键盘数据结构后续按需添加
 */
#pragma once

#include "usart.h"
#include "../../APP/Variable.hpp"

// DR16 数据帧长度（固定 18 字节）
#define DR16_FRAME_LEN 18

// 遥控器在线超时阈值（ms）
// DR16 正常发送频率约 100Hz（10ms 一帧），100ms 超时表示离线
#define DR16_TIMEOUT_MS 100

/**
 * @brief DR16 遥控器解析类
 *
 * 继承旧工程 Dr16 类的数据结构和解析逻辑。
 * 适配当前项目：
 * - 使用 Remote_Data 全局结构体存储解析结果
 * - 使用 StateWatch 进行在线检测
 * - 保持与旧工程一致的解析算法
 */
class DR16_t
{
  public:
    /**
     * @brief 构造函数
     * 初始化接收缓冲区和在线状态
     */
    DR16_t();

    /**
     * @brief 初始化 DR16
     * 启动 UART3 DMA 空闲中断接收
     * @note 在 Init() 中调用
     */
    void Init();

    /**
     * @brief 解析 DR16 数据帧
     * @param huart UART 句柄
     * @param size 接收到的数据长度
     *
     * 在 HAL_UARTEx_RxEventCallback 中调用。
     * 验证数据长度后调用 SaveData() 和 UpdateStatus()。
     */
    void Parse(UART_HandleTypeDef *huart, uint16_t size);

    /**
     * @brief 检查遥控器在线状态
     * @retval true 在线，false 离线
     *
     * 在 ChassisTask 中周期调用，更新 Remote_Data.online。
     */
    bool IsOnline();

    /**
     * @brief 获取接收缓冲区指针
     * @retval 缓冲区指针
     *
     * 用于 UART 回调中启动 DMA 接收。
     */
    uint8_t *GetRxBuffer() { return rx_buffer_; }

    /**
     * @brief 获取接收缓冲区大小
     * @retval 缓冲区大小
     */
    uint16_t GetRxBufferSize() { return DR16_FRAME_LEN; }

  private:
    /**
     * @brief 保存原始数据到内部缓冲区
     * @param pData 原始数据指针
     *
     * 将 18 字节数据按 Part1/Part2/Part3 分别存储。
     */
    void SaveData(const uint8_t *pData);

    /**
     * @brief 更新遥控器状态
     *
     * 将内部缓冲区的原始数据解析为归一化值，
     * 更新到 Remote_Data 全局结构体。
     */
    void UpdateStatus();

    /**
     * @brief 更新在线状态
     *
     * 检查距离上次收到数据的时间，判断在线/离线。
     */
    void UpdateOnlineStatus();

  private:
    // ===== 接收缓冲区 =====
    uint8_t rx_buffer_[DR16_FRAME_LEN];  // DMA 接收缓冲区

    // ===== 原始数据（按帧格式分 3 部分）=====
    // Part1（6 字节）：摇杆 + 拨码开关
    uint64_t data_part1_;
    // Part2（8 字节）：鼠标（暂不解析，仅保存）
    uint64_t data_part2_;
    // Part3（4 字节）：键盘 + 拨轮（暂不解析，仅保存）
    uint64_t data_part3_;

    // ===== 在线检测 =====
    uint32_t last_update_time_;   // 上次收到数据的时间戳（HAL_GetTick）
    uint32_t current_time_;       // 当前时间戳
    bool is_online_;              // 在线状态

    // ===== 原始数据结构体（继承旧工程）=====
    // Part1：摇杆通道（11 位）+ 拨码开关（2 位）
    struct __attribute__((packed)) Dr16DataPart1
    {
        uint64_t joystick_channel0 : 11;  // 右摇杆水平
        uint64_t joystick_channel1 : 11;  // 右摇杆垂直
        uint64_t joystick_channel2 : 11;  // 左摇杆水平
        uint64_t joystick_channel3 : 11;  // 左摇杆垂直
        uint64_t switch_right : 2;        // 右拨码开关
        uint64_t switch_left : 2;         // 左拨码开关
        uint64_t padding : 16;            // 填充位
    };

    // Part3：键盘（2 字节，暂不解析）+ 拨轮（11 位）
    // 拨轮位于 Part3 的第 2~3 字节，11 位
    struct __attribute__((packed)) Dr16DataPart3
    {
        uint16_t keyboard;       // 键盘数据（2 字节，暂不解析）
        uint64_t dial_wheel : 11; // 拨轮（11 位）
        uint64_t padding : 5;     // 填充位
    };
};

// 全局 DR16 实例
extern DR16_t DR16;
