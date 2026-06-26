/**
 * @file can_bus_impl.hpp
 * @brief CAN 总线管理实现类
 *
 * 单例模式管理所有 CAN 设备实例，统一初始化与访问入口。
 */
#pragma once
#include "../interface/can_bus.hpp"
#include "can_device_impl.hpp"

namespace HAL::CAN
{

// CAN 总线管理实现类（单例）
class CanBus : public ICanBus
{
  public:
    // 获取单例实例（懒汉模式，首次调用时初始化）
    static CanBus &instance();

    ~CanBus() override = default;

    // 实现 ICanBus 接口
    ICanDevice &get_device(CanDeviceId id) override;
    bool has_device(CanDeviceId id) const override;
    void init() override;

  private:
    // 私有构造函数（单例模式）
    CanBus();

    // 注册一个 CAN 设备到管理表
    void register_device(CanDeviceId id, CanDevice *device);

    bool initialized_ = false;  // 是否已初始化标志

    // 禁止拷贝构造和赋值操作
    CanBus(const CanBus &) = delete;
    CanBus &operator=(const CanBus &) = delete;

    // 设备指针数组，按 CanDeviceId 索引
    CanDevice *devices_[(size_t)CanDeviceId::MAX_DEVICES] = {nullptr};

    // 实际设备实例（CAN1 / CAN2）
    CanDevice can1_;
    CanDevice can2_;
};

} // namespace HAL::CAN
