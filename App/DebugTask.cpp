#include <algorithm>
#include "task_public.h"
#include "main.h"
#include "can.h"
#include "cmsis_os.h"
#include "DM_Motor.h"
#include "GM3508.h"
#include "PID/PID.h"
// #include "usart.h"

extern float INS_angle[3];
uint8_t UART6_RxBuffer[16];
float offset_x, offset_y;

DM_Motor LegMotors[4]{
    DM_Motor(&hcan1, 0x1, DM_Motor::ctrl_mode::mit_mode),
    DM_Motor(&hcan1, 0x2, DM_Motor::ctrl_mode::mit_mode),
    DM_Motor(&hcan1, 0x3, DM_Motor::ctrl_mode::mit_mode),
    DM_Motor(&hcan1, 0x4, DM_Motor::ctrl_mode::mit_mode)
};
GM3508 WheelMotors[2]{
    GM3508(&hcan1, 0x3),
    GM3508(&hcan1, 0x4)
};

float kp = 20;
float kd = 1.0;

PID leg_position_pidL{
    PID::PID_type::position_type,
    10.0, 0.0f, 50.0f,
    20.0f, -20.0f,
    5.0f, -5.0f
};
PID leg_position_pidR{
    PID::PID_type::position_type,
    10.0, 0.0f, 50.0f,
    20.0f, -20.0f,
    5.0f, -5.0f
};

PID stand_pid{
    PID::PID_type::position_type,
    0.7f, 0.0f, 90.0f,
    NAN, NAN,
    2.0f, -2.0f
};
PID speed_pid{
    PID::PID_type::position_type,
    -0.0004f, -2.0e-7f, 0.0f,
    80000, -80000,
    1.0f, -1.0f
};

void CAN_InterfaceInit();

void shutdown_motors() {
    stand_pid.set_sum_error(0);
    WheelMotors[0].ctrl(0);
    WheelMotors[1].ctrl(0);
    {
        static uint32_t txMailbox;
        static uint8_t TxBuffer[8];
        static CAN_TxHeaderTypeDef tx_header;

        tx_header.StdId = 0x200;
        tx_header.ExtId = 0;
        tx_header.IDE = 0;
        tx_header.RTR = 0;
        tx_header.DLC = 8;

        TxBuffer[4] = WheelMotors[0].current_to_ctrl >> 8;
        TxBuffer[5] = WheelMotors[0].current_to_ctrl & 0xFF;
        TxBuffer[6] = WheelMotors[1].current_to_ctrl >> 8;
        TxBuffer[7] = WheelMotors[1].current_to_ctrl & 0xFF;
        while (HAL_CAN_AddTxMessage(&hcan1, &tx_header, TxBuffer, &txMailbox) != HAL_OK) {}
    }

    osDelay(pdMS_TO_TICKS(20));
}

#include "WheelLeg.h"
Leg robot_legs[2]{
    Leg(LegMotors[3], LegMotors[0]),
    Leg(LegMotors[2], LegMotors[1])
};

dqDomain temp;
float torque_d = 0;

//关节之差0~0.84rad
void StartDebugTask(void *argument) {
    // HAL_UARTEx_ReceiveToIdle_IT(&huart6, UART6_RxBuffer, 16);
    CAN_InterfaceInit();
    LegMotors[0].enable();
    LegMotors[1].enable();
    LegMotors[2].enable();
    LegMotors[3].enable();
    LegMotors[0].mit_ctrl(0, 0, kp, kd, -2.5f);
    LegMotors[1].mit_ctrl(0, 0, kp, kd, 2.5f);
    LegMotors[2].mit_ctrl(0, 0, kp, kd, -2.5f);
    LegMotors[3].mit_ctrl(0, 0, kp, kd, 2.5f);
    osDelay(5000);
    while (true) {
        while (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != pdPASS) {}
        temp = robot_legs[0].getPosition();
        if (std::abs(INS_angle[2]) > 0.4f) {
            shutdown_motors();
            continue;
        }
        float currentL = leg_position_pidL.calc((LegMotors[0].angle + LegMotors[3].angle) / 2.0f);
        float currentR = leg_position_pidR.calc((LegMotors[1].angle + LegMotors[2].angle) / 2.0f);
        LegMotors[0].mit_ctrl(0, 0, kp, kd, -2.5f + currentL);
        LegMotors[1].mit_ctrl(0, 0, kp, kd, 2.5f + currentR);
        LegMotors[2].mit_ctrl(0, 0, kp, kd, -2.5f + currentR);
        LegMotors[3].mit_ctrl(0, 0, kp, kd, 2.5f + currentL);
        // robot_legs[0].setTorque({torque_d, 0});

        stand_pid.target = 0.11f;
        float trogue = stand_pid.calc(INS_angle[2]);
        trogue += speed_pid.calc(WheelMotors[0].speed - WheelMotors[1].speed);
        // WheelMotors[0].ctrl(trogue < 0 ? trogue - 0.0025f : trogue + 0.0025f);
        // WheelMotors[1].ctrl(-(trogue < 0 ? trogue - 0.0074f : trogue + 0.0074f));
        WheelMotors[0].ctrl(trogue);
        WheelMotors[1].ctrl(-trogue);
        {
            static uint32_t txMailbox;
            static uint8_t TxBuffer[8];
            static CAN_TxHeaderTypeDef tx_header;

            tx_header.StdId = 0x200;
            tx_header.ExtId = 0;
            tx_header.IDE = 0;
            tx_header.RTR = 0;
            tx_header.DLC = 8;

            TxBuffer[4] = WheelMotors[0].current_to_ctrl >> 8;
            TxBuffer[5] = WheelMotors[0].current_to_ctrl & 0xFF;
            TxBuffer[6] = WheelMotors[1].current_to_ctrl >> 8;
            TxBuffer[7] = WheelMotors[1].current_to_ctrl & 0xFF;
            while (HAL_CAN_AddTxMessage(&hcan1, &tx_header, TxBuffer, &txMailbox) != HAL_OK) {}
        }
    }
}

// void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
//     if (huart->Instance == huart6.Instance) {
//         if (Size == 13) {
//             offset_x = std::strtof(reinterpret_cast<const char *>(UART6_RxBuffer), nullptr);
//             offset_y = std::strtof(reinterpret_cast<const char *>(UART6_RxBuffer + 7), nullptr);
//         }
//         std::fill_n(UART6_RxBuffer, 16, 0);
//         HAL_UARTEx_ReceiveToIdle_IT(&huart6, UART6_RxBuffer, 16);
//     }
// }

void CAN_InterfaceInit() {
    CAN_FilterTypeDef sFilterConfig;
    sFilterConfig.FilterBank = 0;
    sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
    sFilterConfig.FilterIdLow = 0x0000;
    sFilterConfig.FilterIdHigh = 0x0000;
    sFilterConfig.FilterMaskIdLow = 0x0000;
    sFilterConfig.FilterMaskIdHigh = 0x0000;
    sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
    sFilterConfig.FilterActivation = ENABLE;
    sFilterConfig.SlaveStartFilterBank = 14;
    if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK) Error_Handler();
    if (HAL_CAN_Start(&hcan1) != HAL_OK) Error_Handler();
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) Error_Handler();
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    if (hcan == &hcan1) {
        CAN_RxHeaderTypeDef rx_header;
        uint8_t rx_data[8];
        HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
        if (rx_header.StdId == 0x70) {
            LegMotors[0].update(rx_data);
            LegMotors[1].update(rx_data);
            LegMotors[2].update(rx_data);
            LegMotors[3].update(rx_data);
        } else if (rx_header.StdId == 0x200 + WheelMotors[0].id) {
            WheelMotors[0].update(rx_data);
        } else if (rx_header.StdId == 0x200 + WheelMotors[1].id) {
            WheelMotors[1].update(rx_data);
        }
    }
}
