/**
 * @file can_device.hpp
 * @brief CAN 设备抽象接口定义
 *
 * 定义单个 CAN 外设（如 CAN1/CAN2）的收发与回调接口。
 * 通过纯虚接口隔离硬件依赖，便于单元测试与多 CAN 扩展。
 */
#pragma once
#include "can.h"
#include <functional>

namespace HAL::CAN
{

// CAN 消息 ID 类型
using ID_t = uint32_t;

/**
 * @brief CAN 数据帧结构体
 *
 * 统一封装一帧 CAN 报文的全部字段，收发均使用该结构。
 */
struct Frame
{
    uint8_t data[8];          // 帧数据区，最多 8 字节
    ID_t id;                  // CAN 帧 ID（标准帧为 11 位）
    uint8_t dlc;              // 数据长度码
    uint32_t mailbox;         // 发送邮箱
    bool is_extended_id;      // 是否是扩展 ID（29 位）
    bool is_remote_frame;     // 是否是远程帧
};

// CAN 接收回调函数类型，收到一帧时被调用
using RxCallback = std::function<void(const Frame &)>;

/**
 * @brief CAN 设备抽象接口
 *
 * 抽象单个 CAN 外设的初始化、启动、收发与回调注册。
 * 具体实现见 impl/can_device_impl。
 */
class ICanDevice
{
  public:
    virtual ~ICanDevice() = default;

    // 初始化 CAN 设备（配置过滤器）
    virtual void init() = 0;

    // 启动 CAN 设备并使能接收中断
    virtual void start() = 0;

    // 发送一帧 CAN 数据，成功返回 true
    virtual bool send(const Frame &frame) = 0;

    // 接收一帧 CAN 数据（非阻塞），成功返回 true 并触发已注册回调
    virtual bool receive(Frame &frame) = 0;

    // 获取底层 HAL CAN 句柄
    virtual CAN_HandleTypeDef *get_handle() const = 0;

    // 注册接收回调函数，收到帧时会被调用
    virtual void register_rx_callback(RxCallback callback) = 0;

    // 触发所有已注册的回调函数
    virtual void trigger_rx_callbacks(const Frame &frame) = 0;

    // 从 RX 头提取 CAN ID（标准帧取 StdId，扩展帧取 ExtId）
    static ID_t extract_id(const CAN_RxHeaderTypeDef &rx_header);
};

} // namespace HAL::CAN
