/**
 * @file can_bus_impl.cpp
 * @brief CAN 总线单例实现
 *
 * 绑定 hcan1/hcan2 硬件句柄，首次获取实例时完成全部初始化。
 * CAN1 使用过滤器组 0 + FIFO0，CAN2 使用过滤器组 14 + FIFO1。
 */
#include "can_bus_impl.hpp"

// 引用 CubeMX 生成的 CAN 句柄
extern "C" {
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
}

namespace HAL::CAN
{

// 单例获取：首次调用时触发 init()
CanBus &CanBus::instance()
{
    static CanBus instance;
    if (!instance.initialized_)
    {
        instance.init();
        instance.initialized_ = true;
    }
    return instance;
}

// 构造函数：绑定硬件句柄与过滤器/FIFO
CanBus::CanBus()
    : can1_(&hcan1, 0, CAN_FILTER_FIFO0),    // CAN1: 过滤器组 0, FIFO0
      can2_(&hcan2, 14, CAN_FILTER_FIFO1)    // CAN2: 过滤器组 14, FIFO1
{
    // 注册设备到管理表
    register_device(CanDeviceId::HAL_Can1, &can1_);
    register_device(CanDeviceId::HAL_Can2, &can2_);

    // 后续如需扩展 CAN3，在此注册即可
}

// 初始化所有已注册设备：配置过滤器 + 启动 + 使能中断
void CanBus::init()
{
    for (size_t i = 0; i < (size_t)CanDeviceId::MAX_DEVICES; ++i)
    {
        if (devices_[i] != nullptr)
        {
            devices_[i]->init();
            devices_[i]->start();
        }
    }
}

void CanBus::register_device(CanDeviceId id, CanDevice *device)
{
    if (id < CanDeviceId::MAX_DEVICES && device != nullptr)
    {
        devices_[(size_t)id] = device;
    }
}

ICanDevice &CanBus::get_device(CanDeviceId id)
{
    if (id < CanDeviceId::MAX_DEVICES && devices_[(size_t)id] != nullptr)
    {
        return *devices_[(size_t)id];
    }
    // 无可用设备时返回 can1_，保证永远有返回值
    return can1_;
}

bool CanBus::has_device(CanDeviceId id) const
{
    return id < CanDeviceId::MAX_DEVICES && devices_[(size_t)id] != nullptr;
}

} // namespace HAL::CAN
