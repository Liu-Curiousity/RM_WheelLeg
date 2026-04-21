#include <algorithm>
#include "task_public.h"
#include "main.h"
#include "fdcan.h"
#include "cmsis_os.h"
#include "DM_Motor.h"
#include "GM3508.h"
#include "ET08A.h"
#include "tim.h"
#include "usart.h"
#include "BMI088.h"
#include "WheelLeg.h"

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

WheelLeg wheel_leg(1000,
                   WheelMotors[0], WheelMotors[1],
                   Leg(LegMotors[3], LegMotors[0]),
                   Leg(LegMotors[1], LegMotors[2]));
HAL_StatusTypeDef status;

void FDCAN_Init();

void StartDebugTask(void *argument) {
    FDCAN_Init();

    status = HAL_UARTEx_ReceiveToIdle_DMA(&huart5, UART5_RxBuffer, sizeof(UART5_RxBuffer)); // 开启DBUS接收
    __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT);                                         // 关闭DMA半传输中断

    // LegMotors[0].set_pos_zero();
    // LegMotors[1].set_pos_zero();
    // LegMotors[2].set_pos_zero();
    // LegMotors[3].set_pos_zero();
    // while (true);

    wheel_leg.enable();
    wheel_leg.right_leg.setTorque({0, 0});
    osDelay(1000);
    HAL_TIM_Base_Start_IT(&htim6);
    osDelay(2000);

    while (true) {
        while (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != pdPASS) {}
        if (et08a.sa != 2 || et08a.sd != 2) {
            wheel_leg.left_wheel.disable();
            wheel_leg.right_wheel.disable();
        } else {
            wheel_leg.left_wheel.enable();
            wheel_leg.right_wheel.enable();
        }
        wheel_leg.ctrl_isr(bmi088.yaw, -bmi088.pitch, -bmi088.roll,
                           et08a.ly / 400.0f, et08a.rx / 200'000.0,
                           et08a.ld / 400.0f + 0.5f);
    }
}

void FDCAN_Init() {
    FDCAN_FilterTypeDef sFilterConfig;
    /* Configure Rx filter */
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_RANGE;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1 = 0x00000000;
    sFilterConfig.FilterID2 = 0x000007FF;
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) !=
        HAL_OK) {
        Error_Handler();
    }
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
        Error_Handler();
    }

    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 1;
    sFilterConfig.FilterType = FDCAN_FILTER_RANGE;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
    sFilterConfig.FilterID1 = 0x00000000;
    sFilterConfig.FilterID2 = 0x000007FF;
    if (HAL_FDCAN_ConfigFilter(&hfdcan2, &sFilterConfig) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 1) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) !=
        HAL_OK) {
        Error_Handler();
    }
    if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK) {
        Error_Handler();
    }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    // 如果是新消息中断,则处理消息
    if (RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) {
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
            }
        }
    }
}

void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs) {
    // 如果是新消息中断,则处理消息
    if (RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) {
        static FDCAN_RxHeaderTypeDef RxHeader;
        /*如果FIFO中有数据*/
        if (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO1)) {
            /*读取数据*/
            uint8_t rx_data[8];
            HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &RxHeader, rx_data);
            if (hfdcan == &hfdcan2) {
                if (RxHeader.Identifier == 0x200 + WheelMotors[0].id) {
                    WheelMotors[0].update(rx_data);
                } else if (RxHeader.Identifier == 0x200 + WheelMotors[1].id) {
                    WheelMotors[1].update(rx_data);
                }
            }
        }
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {}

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
