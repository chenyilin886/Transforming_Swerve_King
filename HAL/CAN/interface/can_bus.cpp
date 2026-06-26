/**
 * @file can_bus.cpp
 * @brief CAN 总线单例入口实现
 *
 * 将接口与实现解耦，编译期链接到 impl/can_bus_impl 的具体实现。
 */
#include "can_bus.hpp"
#include "../impl/can_bus_impl.hpp"

namespace HAL::CAN
{

// 全局函数实现：返回 CanBus 单例
ICanBus &get_can_bus_instance()
{
    return CanBus::instance();
}

} // namespace HAL::CAN
