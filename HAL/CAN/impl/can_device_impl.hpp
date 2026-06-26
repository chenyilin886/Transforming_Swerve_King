/**
 * @file can_device_impl.hpp
 * @brief CAN 硬件设备实现类
 *
 * 封装 STM32 HAL CAN 库，实现 ICanDevice 接口。
 * 每个实例对应一个 CAN 外设，管理过滤器、收发与回调列表。
 */
#pragma once
#include "../interface/can_device.hpp"
#include <vector>

namespace HAL::CAN
{

// CAN 硬件设备实现类
class CanDevice : public ICanDevice
{
  public:
    // 构造函数，绑定 HAL 句柄、过滤器组号与 FIFO
    explicit CanDevice(CAN_HandleTypeDef *handle, uint32_t filter_bank, uint32_t fifo);

    ~CanDevice() override = default;

    // 禁止拷贝构造和赋值操作（持有硬件资源）
    CanDevice(const CanDevice &) = delete;
    CanDevice &operator=(const CanDevice &) = delete;

    // 实现ICanDevice接口
    void init() override;
    void start() override;
    bool send(const Frame &frame) override;
    bool receive(Frame &frame) override;
    CAN_HandleTypeDef *get_handle() const override;

    // 实现回调机制
    void register_rx_callback(RxCallback callback) override;
    void trigger_rx_callbacks(const Frame &frame) override;

  private:
    CAN_HandleTypeDef *handle_;   // HAL CAN 句柄
    uint32_t filter_bank_;        // 过滤器组号（CAN1:0-13, CAN2:14-27）
    uint32_t fifo_;               // 接收 FIFO（FIFO0 或 FIFO1）
    uint32_t mailbox_;           // 发送邮箱

    // 存储已注册的接收回调函数列表
    std::vector<RxCallback> rx_callbacks_;

    // 配置 CAN 过滤器（默认全通，由上层按 ID 分发）
    void configure_filter();
};

} // namespace HAL::CAN
