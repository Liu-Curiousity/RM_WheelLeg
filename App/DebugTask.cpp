#include <algorithm>
#include "task_public.h"
#include "main.h"
#include "fdcan.h"
#include "cmsis_os.h"
#include "DM_Motor.h"
#include "GM3508.h"
#include "ET08A.h"
#include "PID/PID.h"
#include "tim.h"
#include "usart.h"
#include "BMI088.h"

extern BMI088 bmi088;

__attribute__((section(".bss_D1"))) uint8_t UART5_RxBuffer[50];

ET08A et08a{};

DM_Motor LegMotors[4]{
    DM_Motor(&hfdcan1, 0x1, DM_Motor::ctrl_mode::mit_mode),
    DM_Motor(&hfdcan1, 0x2, DM_Motor::ctrl_mode::mit_mode),
    DM_Motor(&hfdcan1, 0x3, DM_Motor::ctrl_mode::mit_mode),
    DM_Motor(&hfdcan1, 0x4, DM_Motor::ctrl_mode::mit_mode)
};

GM3508 WheelMotors[2]{
    GM3508(&hfdcan2, 0x3),
    GM3508(&hfdcan2, 0x4)
};

#include "WheelLeg.h"

WheelLeg wheel_leg(1000,
                   WheelMotors[0], WheelMotors[1],
                   Leg(LegMotors[3], LegMotors[0]),
                   Leg(LegMotors[1], LegMotors[2]));
HAL_StatusTypeDef status;

void StartDebugTask(void *argument) {
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
    HAL_FDCAN_Start(&hfdcan1);
    HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
    HAL_FDCAN_Start(&hfdcan2);

    status = HAL_UARTEx_ReceiveToIdle_DMA(&huart5, UART5_RxBuffer, sizeof(UART5_RxBuffer)); // 开启DBUS接收
    __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT);                                         // 关闭DMA半传输中断

    // LegMotors[0].set_pos_zero();
    // LegMotors[1].set_pos_zero();
    // LegMotors[2].set_pos_zero();
    // LegMotors[3].set_pos_zero();
    // while (true) {
    //     osDelay(100);
    // }

    // wheel_leg.enable();
    osDelay(1000);
    HAL_TIM_Base_Start_IT(&htim6);
    osDelay(2000);

    while (true) {
        while (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != pdPASS) {}
        // if (et08a.sa != 2 || et08a.sd != 2) {
        //      wheel_leg.disable();
        // }
        wheel_leg.ctrl_isr(bmi088.yaw, bmi088.roll, bmi088.pitch, et08a.ly / 400.0f, et08a.rx / 200'000.0);
    }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    static FDCAN_RxHeaderTypeDef RxHeader;
    /*如果FIFO中有数据*/
    if (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0)) {
        /*读取数据*/
        uint8_t rx_data[8];
        HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, rx_data);
        if (hfdcan == &hfdcan1) {
            if (RxHeader.Identifier == 0x70) {
                LegMotors[0].update(rx_data);
                LegMotors[1].update(rx_data);
                LegMotors[2].update(rx_data);
                LegMotors[3].update(rx_data);
            }
        } else if (hfdcan == &hfdcan2) {
            if (RxHeader.Identifier == 0x200 + WheelMotors[0].id) {
                WheelMotors[0].update(rx_data);
            } else if (RxHeader.Identifier == 0x200 + WheelMotors[1].id) {
                WheelMotors[1].update(rx_data);
            }
        }
    }
}

// PID leg_position_pidL{
//     PID::PID_type::position_type,
//     10.0, 0.0f, 600.0f,
//     20.0f, -20.0f,
//     10.0f, -10.0f
// };
// PID leg_position_pidR{
//     PID::PID_type::position_type,
//     10.0, 0.0f, 600.0f,
//     20.0f, -20.0f,
//     10.0f, -10.0f
// };
//
// PID pitch_pid{
//     PID::PID_type::position_type,
//     3.0f, 0.00001f, 0.0f,
//     1000, -1000,
//     0.5f, -0.5f
// };
//
// PID height_pidL{
//     PID::PID_type::position_type,
//     50.0f, 0.0f, 1450.0f,
//     0.05f, -0.05f,
//     5.0f, -5.0f
// };
//
// PID height_pidR{
//     PID::PID_type::position_type,
//     50.0f, 0.0f, 1450.0f,
//     0.05f, -0.05f,
//     5.0f, -5.0f
// };
//
// PID roll_pid{
//     PID::PID_type::position_type,
//     0.25f, 0.0005f, 0.0f,
//     10, -10,
//     0.1f, -0.1f
// };

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    // constexpr float max_leg_length = 0.325f;
    // constexpr float min_leg_length = 0.225f;
    // static bool flag = true;
    // // 1000Hz
    // if (htim == &htim6) {
    //     // 分成500Hz错峰控制
    //     if (flag) {
    //         // roll轴平衡
    //         const auto leg_angle_diff = roll_pid.calc(-bmi088.pitch);
    //         height_pidL.SetTarget(std::clamp((max_leg_length + min_leg_length) / 2 - leg_angle_diff,
    //                                          min_leg_length, max_leg_length));
    //         height_pidR.SetTarget(std::clamp((max_leg_length + min_leg_length) / 2 + leg_angle_diff,
    //                                          min_leg_length, max_leg_length));
    //         // pitch轴平衡
    //         auto leg_angle = pitch_pid.calc(bmi088.roll);
    //         leg_position_pidL.SetTarget(-leg_angle);
    //         leg_position_pidR.SetTarget(leg_angle);
    //     }
    //     if (flag) {
    //         auto [length,angle] = wheel_leg.left_leg.getPosition();
    //         wheel_leg.left_leg.setTorque({34.0f + height_pidL.calc(length), leg_position_pidL.calc(angle)});
    //     } else {
    //         auto [length,angle] = wheel_leg.right_leg.getPosition();
    //         wheel_leg.right_leg.setTorque({34.0f + height_pidR.calc(length), leg_position_pidR.calc(angle)});
    //     }
    //     flag = !flag;
    // }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    if (huart->Instance == huart5.Instance) {
        if (Size == 25) et08a.decode(UART5_RxBuffer);
        HAL_UARTEx_ReceiveToIdle_DMA(&huart5, UART5_RxBuffer, sizeof(UART5_RxBuffer));
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart == &huart5) {
        __HAL_UNLOCK(huart);
        HAL_UARTEx_ReceiveToIdle_DMA(huart, UART5_RxBuffer, sizeof(UART5_RxBuffer));
        __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT); // 关闭DMA半传输中断
    }
}
