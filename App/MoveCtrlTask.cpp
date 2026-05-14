#include "task_public.h"
#include "cmsis_os.h"
#include "WheelLeg.h"
#include "BMI088.h"

extern BMI088 bmi088;

DM_Motor LegMotors[4]{
    DM_Motor(&hfdcan1, 0x1, DM_Motor::ctrl_mode::mit_mode, false),
    DM_Motor(&hfdcan1, 0x2, DM_Motor::ctrl_mode::mit_mode, true),
    DM_Motor(&hfdcan1, 0x3, DM_Motor::ctrl_mode::mit_mode, true),
    DM_Motor(&hfdcan1, 0x4, DM_Motor::ctrl_mode::mit_mode, false)
};

GM3508 WheelMotors[2]{
    GM3508(&hfdcan2, 0x1),
    GM3508(&hfdcan2, 0x4)
};

constexpr float ctrl_frequency = 1000.0f; // 控制频率
WheelLeg wheel_leg(ctrl_frequency,
                   WheelMotors[0], WheelMotors[1],
                   Leg(LegMotors[3], LegMotors[0],
                       PID{
                           PID::PID_type::position_type,
                           2000.0f, 0.0f, 76.0f, 2 / ctrl_frequency,
                           0.05f, -0.05f,
                           130.0f, -130.0f
                       },
                       PID{
                           PID::PID_type::position_type,
                           140.0, 0.0f, 8.0f, 2 / ctrl_frequency,
                           20.0f, -20.0f,
                           60.0f, -60.0f
                       }),
                   Leg(LegMotors[2], LegMotors[1],
                       PID{
                           PID::PID_type::position_type,
                           2000.0f, 0.0f, 76.0f, 2 / ctrl_frequency,
                           0.05f, -0.05f,
                           130.0f, -130.0f
                       },
                       PID{
                           PID::PID_type::position_type,
                           140.0, 0.0f, 8.0f, 2 / ctrl_frequency,
                           20.0f, -20.0f,
                           60.0f, -60.0f
                       }),
                   PID{
                       PID::PID_type::position_type,
                       0.003f, 0.0f, 0.0f, 1 / ctrl_frequency
                   });

void FDCAN_Init();

void StartMoveCtrlTask(void *argument) {
    FDCAN_Init();

    // LegMotors[0].set_pos_zero();
    // LegMotors[1].set_pos_zero();
    // LegMotors[2].set_pos_zero();
    // LegMotors[3].set_pos_zero();
    // while (true) osDelay(1000);

    while (true) {
        while (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != pdPASS) {}
        wheel_leg.ctrl_isr(bmi088.yaw, -bmi088.pitch, -bmi088.roll);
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
