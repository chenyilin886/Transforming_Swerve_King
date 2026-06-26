/**
 * @file can_hal.hpp
 * @brief CAN 总线 HAL 层统一入口
 *
 * 包含所有 CAN 接口头文件，使用命名空间 HAL::CAN 即可访问全部 CAN 功能。
 * 继承自旧工程，保持接口一致，便于后期维护与扩展。
 */
#pragma once

// 包含所有 CAN 接口头文件
#include "interface/can_bus.hpp"
#include "interface/can_device.hpp"

// 使用命名空间 HAL::CAN 即可访问所有 CAN 相关功能
