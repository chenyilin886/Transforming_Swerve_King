/**
 * @file can_bus.hpp
 * @brief CAN 总线管理抽象接口
 *
 * 以单例方式管理多个 CAN 外设（CAN1/CAN2/...），
 * 通过 CanDeviceId 枚举统一索引，新增 CAN 通道只需扩展枚举。
 */
#pragma once
#include "can_device.hpp"
#include <cstdint>

namespace HAL::CAN
{

// CAN 设备 ID 枚举，新增 CAN 通道时在此扩展
enum class CanDeviceId : uint8_t
{
    HAL_Can1 = 0,
    HAL_Can2 = 1,
    HAL_Can3 = 2,
    // 可以在此处添加更多 CAN 设备，无需修改接口
    MAX_DEVICES
};

/**
 * @brief CAN 总线抽象接口
 *
 * 管理所有 CAN 设备的初始化与访问，具体实现见 impl/can_bus_impl。
 */
class ICanBus
{
  public:
    virtual ~ICanBus() = default;

    // 初始化所有已注册的 CAN 设备
    virtual void init() = 0;

    // 获取指定 ID 的 CAN 设备
    virtual ICanDevice &get_device(CanDeviceId id) = 0;

    // 兼容旧 API 的便捷方法
    ICanDevice &get_can1()
    {
        return get_device(CanDeviceId::HAL_Can1);
    }
    ICanDevice &get_can2()
    {
        return get_device(CanDeviceId::HAL_Can2);
    }

    // 检查指定 ID 的设备是否存在
    virtual bool has_device(CanDeviceId id) const = 0;
};

// 获取 CAN 总线单例实例（懒汉模式，首次调用时初始化）
ICanBus &get_can_bus_instance();

} // namespace HAL::CAN
