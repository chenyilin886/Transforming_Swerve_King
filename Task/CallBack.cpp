/**
 * @file CallBack.cpp
 * @brief CAN 接收回调实现
 *
 * 连接 STM32 HAL CAN 中断与电机协议解析。
 * 当 CAN FIFO 收到报文时，HAL 调用此处的回调，
 * 回调内调用 can_device.receive() 读取帧并直接分发到各电机 Parse()。
 *
 * CAN1：驱动电机 M3508 + 舵向电机 MG4005
 * CAN2：板间通信（云台→底盘 0x205/0x206）
 */
#include "../HAL/CAN/can_hal.hpp"
#include "../BSP/Motor/Dji/DjiMotor.hpp"
#include "../BSP/Motor/Lk/Lk_motor.hpp"
#include "../BSP/Remote/DR16.hpp"
#include "../APP/Vofa.hpp"
#include "../APP/Communication/BoardComm.hpp"

extern "C" {
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
}

/**
 * @brief CAN1 FIFO0 接收中断回调
 *
 * CAN1 收到报文时由 HAL 触发。读取帧后直接调用各电机 Parse()。
 * M3508 反馈 ID：0x201~0x204
 * MG4005 反馈 ID：0x141~0x144
 * 两者均挂在 CAN1，由各 Parse 内部按 ID 匹配分发。
 */
extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    HAL::CAN::Frame rx_frame;
    auto &can1 = HAL::CAN::get_can_bus_instance().get_device(HAL::CAN::CanDeviceId::HAL_Can1);

    if (hcan == can1.get_handle())
    {
        // receive() 内部调用 HAL_CAN_GetRxMessage 读取帧并触发已注册回调
        can1.receive(rx_frame);

        // 直接分发到各电机解析（与旧工程保持一致）
        BSP::Motor::Dji::Motor3508.Parse(rx_frame);
        BSP::Motor::LK::Motor4005.Parse(rx_frame);
    }
}

/**
 * @brief CAN2 FIFO1 接收中断回调
 *
 * 处理云台→底盘板间通信数据（CAN ID: 0x205/0x206）
 * 数据流：
 *   云台 → CAN2 (0x205/0x206) → BoardComm::Gimbal_to_Chassis::HandleCANMessage
 *     → 解析遥控器通道、云台角度、控制模式
 */
extern "C" void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    auto &can2 = HAL::CAN::get_can_bus_instance().get_device(HAL::CAN::CanDeviceId::HAL_Can2);

    if (hcan == can2.get_handle())
    {
        HAL::CAN::Frame rx_frame2;
        while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO1) > 0)
        {
            if (!can2.receive(rx_frame2))
            {
                break;
            }

            // ========== 板间通信接收（云台→底盘）==========
            // CAN ID: 0x205 (帧1), 0x206 (帧2)
            if (rx_frame2.id == CAN_G2C_FRAME1_ID ||
                rx_frame2.id == CAN_G2C_FRAME2_ID)
            {
                BoardComm::gimbal_to_chassis.HandleCANMessage(rx_frame2.id, rx_frame2.data);
            }

            // 后续可在此添加：超级电容、视觉模块等CAN2设备接收
        }
    }
}

/**
 * @brief CAN 错误回调
 *
 * 总线故障或 FIFO 溢出时重启 CAN 并重新使能中断，避免死锁。
 */
extern "C" void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    const uint32_t error = HAL_CAN_GetError(hcan);
    if (error == HAL_CAN_ERROR_NONE)
    {
        return;
    }

    // 重启 CAN 恢复总线
    HAL_CAN_Stop(hcan);
    HAL_CAN_Start(hcan);

    if (hcan == &hcan1)
    {
        HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING |
                                           CAN_IT_RX_FIFO0_OVERRUN |
                                           CAN_IT_BUSOFF |
                                           CAN_IT_ERROR_WARNING |
                                           CAN_IT_ERROR_PASSIVE |
                                           CAN_IT_LAST_ERROR_CODE);
    }
    else if (hcan == &hcan2)
    {
        HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO1_MSG_PENDING |
                                           CAN_IT_RX_FIFO1_OVERRUN |
                                           CAN_IT_BUSOFF |
                                           CAN_IT_ERROR_WARNING |
                                           CAN_IT_ERROR_PASSIVE |
                                           CAN_IT_LAST_ERROR_CODE);
    }
}

/**
 * @brief UART 接收完成回调（DMA + 空闲中断）
 *
 * 当 UART3 收到一帧数据后由 HAL 触发。
 * 调用 DR16.Parse() 解析 DR16 遥控器数据。
 *
 * @param huart UART 句柄
 * @param Size  接收到的数据长度
 */
extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    // DR16 遥控器数据解析（USART3）
    if (huart == &huart3)
    {
        DR16.Parse(huart, Size);
    }
}

/**
 * @brief UART 错误回调
 *
 * UART 通信错误时清除错误标志并恢复接收/发送。
 * 防止 ORE/FE 错误导致通信卡死。
 *
 * @param huart UART 句柄
 */
extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    // USART3（DR16遥控器）：清除ORE并重启DMA接收
    if (huart == &huart3)
    {
        // 清除 ORE 错误标志
        __HAL_UART_CLEAR_OREFLAG(huart);
        // 终止当前接收
        HAL_UART_AbortReceive(huart);
        // 重新启动 DMA + 空闲中断接收
        HAL_UARTEx_ReceiveToIdle_DMA(huart, DR16.GetRxBuffer(), DR16.GetRxBufferSize());
    }

    // USART6（VOFA调试串口）：清除错误并强制复位忙状态
    // 【关键修复】防止拔插串口线、上位机开关串口导致的死锁
    // STM32 HAL一旦检测到Frame Error/Overrun Error会锁死DMA发送
    // 如果不处理，huart6会永久罢工，VOFA无法发送数据
    if (huart == &huart6)
    {
        // 清除所有可能的错误标志
        __HAL_UART_CLEAR_OREFLAG(huart);   // Overrun Error（数据溢出）
        __HAL_UART_CLEAR_FEFLAG(huart);    // Frame Error（帧错误）
        __HAL_UART_CLEAR_NEFLAG(huart);    // Noise Error（噪声错误）
        __HAL_UART_CLEAR_PEFLAG(huart);    // Parity Error（校验错误）

        // 强制复位VOFA忙状态，防止DMA发送死锁
        // 如果不清除busy_，后续所有Send6Floats都会被return跳过
        Vofa_TxComplete();

        // 终止当前DMA发送（如果有）
        HAL_UART_AbortTransmit(huart);
    }
}

/**
 * @brief UART DMA发送完成回调
 *
 * 当USART6 DMA发送完成时调用，通知VOFA模块清除忙标志。
 * 准备发送下一帧数据。
 *
 * @param huart UART 句柄
 */
extern "C" void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    // USART6 DMA发送完成（VOFA调试串口）
    if (huart == &huart6)
    {
        // 通知VOFA模块发送完成，清除忙标志
        Vofa_TxComplete();
    }
}
