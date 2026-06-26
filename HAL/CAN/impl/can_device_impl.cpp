/**
 * @file can_device_impl.cpp
 * @brief CAN 硬件设备实现
 *
 * 封装 STM32 HAL CAN 库的收发与中断使能逻辑。
 * receive() 读取一帧后自动触发所有已注册回调，实现数据分发。
 */
#include "can_device_impl.hpp"

namespace HAL::CAN
{

// 构造函数：绑定硬件资源
CanDevice::CanDevice(CAN_HandleTypeDef *handle, uint32_t filter_bank, uint32_t fifo)
    : handle_(handle), filter_bank_(filter_bank), fifo_(fifo), mailbox_(0)
{
}

// 初始化：配置过滤器
void CanDevice::init()
{
    configure_filter();
}

// 启动 CAN 并使能接收/错误中断
void CanDevice::start()
{
    HAL_CAN_Start(handle_);

    // 根据 FIFO 选择对应的中断使能
    if (fifo_ == CAN_FILTER_FIFO0)
    {
        HAL_CAN_ActivateNotification(handle_, CAN_IT_RX_FIFO0_MSG_PENDING |
                                              CAN_IT_RX_FIFO0_OVERRUN |
                                              CAN_IT_BUSOFF |
                                              CAN_IT_ERROR_WARNING |
                                              CAN_IT_ERROR_PASSIVE |
                                              CAN_IT_LAST_ERROR_CODE);
    }
    else if (fifo_ == CAN_FILTER_FIFO1)
    {
        HAL_CAN_ActivateNotification(handle_, CAN_IT_RX_FIFO1_MSG_PENDING |
                                              CAN_IT_RX_FIFO1_OVERRUN |
                                              CAN_IT_BUSOFF |
                                              CAN_IT_ERROR_WARNING |
                                              CAN_IT_ERROR_PASSIVE |
                                              CAN_IT_LAST_ERROR_CODE);
    }
}

// 发送一帧 CAN 数据
bool CanDevice::send(const Frame &frame)
{
    // 邮箱满时直接返回，避免阻塞
    if (HAL_CAN_GetTxMailboxesFreeLevel(handle_) == 0)
    {
        return false;
    }

    CAN_TxHeaderTypeDef tx_header;
    tx_header.DLC = frame.dlc;
    tx_header.IDE = frame.is_extended_id ? CAN_ID_EXT : CAN_ID_STD;
    tx_header.RTR = frame.is_remote_frame ? CAN_RTR_REMOTE : CAN_RTR_DATA;
    uint32_t temp_mailbox = frame.mailbox;

    if (frame.is_extended_id)
    {
        tx_header.ExtId = frame.id;
        tx_header.StdId = 0;
    }
    else
    {
        tx_header.StdId = frame.id;
        tx_header.ExtId = 0;
    }

    tx_header.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_AddTxMessage(handle_, &tx_header, const_cast<uint8_t *>(frame.data), &temp_mailbox) != HAL_OK)
    {
        return false;
    }

    return true;
}

// 接收一帧 CAN 数据并触发回调
bool CanDevice::receive(Frame &frame)
{
    CAN_RxHeaderTypeDef rx_header;

    // FIFO 空则返回
    if (HAL_CAN_GetRxFifoFillLevel(handle_, fifo_) == 0)
    {
        return false;
    }

    if (HAL_CAN_GetRxMessage(handle_, fifo_, &rx_header, frame.data) != HAL_OK)
    {
        return false;
    }

    // 填充 Frame 结构体
    frame.id = rx_header.IDE == CAN_ID_STD ? rx_header.StdId : rx_header.ExtId;
    frame.dlc = rx_header.DLC;
    frame.is_extended_id = (rx_header.IDE == CAN_ID_EXT);
    frame.is_remote_frame = (rx_header.RTR == CAN_RTR_REMOTE);

    // 自动触发所有注册的回调函数，实现一对多分发
    trigger_rx_callbacks(frame);

    return true;
}

CAN_HandleTypeDef *CanDevice::get_handle() const
{
    return handle_;
}

// 配置过滤器：默认全通模式，由上层按 ID 分发到各电机
void CanDevice::configure_filter()
{
    CAN_FilterTypeDef filter;
    filter.FilterActivation = CAN_FILTER_ENABLE;   // 使能过滤器
    filter.FilterBank = filter_bank_;              // 过滤器组号
    filter.FilterFIFOAssignment = fifo_;           // 绑定的 FIFO
    filter.FilterIdHigh = 0x0;                     // 掩码模式下 ID 高位
    filter.FilterIdLow = 0x0;                      // 掩码模式下 ID 低位
    filter.FilterMaskIdHigh = 0x0;                // 掩码高位为 0 表示全通
    filter.FilterMaskIdLow = 0x0;                 // 掩码低位为 0 表示全通
    filter.FilterMode = CAN_FILTERMODE_IDMASK;    // 掩码模式
    filter.FilterScale = CAN_FILTERSCALE_32BIT;   // 32 位尺度
    filter.SlaveStartFilterBank = 14;             // CAN2 过滤器起始组号

    HAL_CAN_ConfigFilter(handle_, &filter);
}

// 注册接收回调
void CanDevice::register_rx_callback(RxCallback callback)
{
    if (callback)
    {
        rx_callbacks_.push_back(callback);
    }
}

// 触发所有已注册回调
void CanDevice::trigger_rx_callbacks(const Frame &frame)
{
    for (auto &callback : rx_callbacks_)
    {
        if (callback)
        {
            callback(frame);
        }
    }
}

} // namespace HAL::CAN
