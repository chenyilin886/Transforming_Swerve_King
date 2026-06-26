/**
 * @file DR16.cpp
 * @brief DR16 遥控器解析实现
 *
 * 继承旧工程 Dbus.cpp 的解析算法，适配当前项目。
 *
 * 解析流程：
 * 1. UART3 DMA + 空闲中断接收 18 字节数据帧
 * 2. HAL_UARTEx_RxEventCallback 调用 DR16.Parse()
 * 3. Parse() 验证数据长度后调用 SaveData() 和 UpdateStatus()
 * 4. SaveData() 将原始数据按 Part1/Part2/Part3 分别存储
 * 5. UpdateStatus() 将 Part1 原始数据解析为归一化值，更新到 Remote_Data
 *
 * 在线检测：
 * - 每次收到数据时更新 last_update_time_
 * - 周期性调用 UpdateOnlineStatus() 检查超时
 * - 超过 DR16_TIMEOUT_MS 未收到数据则标记为离线
 *
 * 调试方法：
 * - Watch 中观察 Remote_Data.channel[0~3]（摇杆值，范围 -1.0~1.0）
 * - Watch 中观察 Remote_Data.switch_left/right（拨码开关，1=上,2=下,3=中）
 * - Watch 中观察 Remote_Data.online（在线状态）
 * - Watch 中观察 Remote_Data.offline_cnt（离线计数）
 *
 * @note 暂时只解析摇杆和拨码开关，鼠标/键盘数据结构后续按需添加
 */
#include "DR16.hpp"
#include <cstring>

// 全局 DR16 实例
DR16_t DR16;

// 使用 USART3 作为 DR16 通信串口
// 配置：100000 波特率，9 位数据位，偶校验，1 停止位
#define DR16_HUART huart3

DR16_t::DR16_t()
    : data_part1_(0)
    , data_part2_(0)
    , data_part3_(0)
    , last_update_time_(0)
    , current_time_(0)
    , is_online_(false)
{
    memset(rx_buffer_, 0, sizeof(rx_buffer_));
}

void DR16_t::Init()
{
    // 启动 UART3 DMA + 空闲中断接收
    // 接收到数据后由 HAL_UARTEx_RxEventCallback 回调处理
    HAL_UARTEx_ReceiveToIdle_DMA(&DR16_HUART, rx_buffer_, DR16_FRAME_LEN);
}

void DR16_t::Parse(UART_HandleTypeDef *huart, uint16_t size)
{
    // 验证：必须是 DR16 对应的 UART，且数据长度必须为 18 字节
    if (huart == &DR16_HUART && size == DR16_FRAME_LEN)
    {
        // 保存原始数据
        SaveData(rx_buffer_);

        // 解析数据到 Remote_Data
        UpdateStatus();

        // 更新在线状态
        last_update_time_ = HAL_GetTick();
        is_online_ = true;
        Remote_Data.online = 1;
        Remote_Data.offline_cnt = 0;
    }

    // 重新启动 DMA 接收（无论是否解析成功，都要继续接收下一帧）
    HAL_UARTEx_ReceiveToIdle_DMA(&DR16_HUART, rx_buffer_, DR16_FRAME_LEN);
}

void DR16_t::SaveData(const uint8_t *pData)
{
    // Part1：前 6 字节 → 摇杆 + 拨码开关
    std::memcpy(&data_part1_, pData, 6);
    pData += 6;

    // Part2：接下来 8 字节 → 鼠标（暂不解析，仅保存）
    std::memcpy(&data_part2_, pData, 8);
    pData += 8;

    // Part3：最后 4 字节 → 键盘 + 拨轮（暂不解析，仅保存）
    std::memcpy(&data_part3_, pData, 4);
}

void DR16_t::UpdateStatus()
{
    // ===== 解析 Part1：摇杆 + 拨码开关 =====
    // 使用 reinterpret_cast 将 uint64_t 强转为位域结构体
    auto &part1 = *reinterpret_cast<Dr16DataPart1 *>(&data_part1_);

    // 摇杆通道归一化函数
    // 原始值范围：0~2047（11 位），中心值 1024
    // 归一化公式：(raw - 1024) / 660.0 → 范围 -1.0~1.0
    auto channel_to_float = [](uint16_t value) -> float {
        return (static_cast<int32_t>(value) - 1024) / 660.0f;
    };

    // 摇杆通道映射（注意方向适配）
    // DR16 遥控器摇杆方向定义：
    // - channel0：右摇杆水平（右为正）
    // - channel1：右摇杆垂直（上为正）
    // - channel2：左摇杆水平（右为正）
    // - channel3：左摇杆垂直（上为正）
    Remote_Data.channel[0] = channel_to_float(static_cast<uint16_t>(part1.joystick_channel0));
    Remote_Data.channel[1] = channel_to_float(static_cast<uint16_t>(part1.joystick_channel1));
    Remote_Data.channel[2] = channel_to_float(static_cast<uint16_t>(part1.joystick_channel2));
    Remote_Data.channel[3] = channel_to_float(static_cast<uint16_t>(part1.joystick_channel3));

    // 拨码开关状态（1=上, 2=下, 3=中, 0=未知）
    Remote_Data.switch_left = static_cast<uint8_t>(part1.switch_left);
    Remote_Data.switch_right = static_cast<uint8_t>(part1.switch_right);

    // ===== 解析 Part3：拨轮 =====
    // 键盘数据暂不解析，只解析拨轮
    auto &part3 = *reinterpret_cast<Dr16DataPart3 *>(&data_part3_);

    // 拨轮归一化（与摇杆相同的归一化方式）
    // 原始值范围：0~2047，中心值 1024
    // 归一化公式：(1024 - raw) / 660.0 → 范围 -1.0~1.0
    // 后拉为正，前推为负
    Remote_Data.dial_wheel = (1024 - static_cast<int32_t>(part3.dial_wheel)) / 660.0f;

    // ===== Part2 暂不解析 =====
    // 鼠标数据结构后续按需添加
}

void DR16_t::UpdateOnlineStatus()
{
    current_time_ = HAL_GetTick();

    // 检查超时
    if (is_online_ && (current_time_ - last_update_time_ > DR16_TIMEOUT_MS))
    {
        // 超时，标记为离线
        is_online_ = false;
        Remote_Data.online = 0;
        Remote_Data.offline_cnt++;

        // 离线时清零摇杆数据（安全保护）
        Remote_Data.channel[0] = 0;
        Remote_Data.channel[1] = 0;
        Remote_Data.channel[2] = 0;
        Remote_Data.channel[3] = 0;
        Remote_Data.dial_wheel = 0;
    }
}

bool DR16_t::IsOnline()
{
    UpdateOnlineStatus();
    return is_online_;
}
