#include <algorithm>
#include "task_public.h"
#include "main.h"
#include "can.h"
#include "cmsis_os.h"
#include "DM_Motor.h"
#include "GM3508.h"
#include "ET08A.h"
#include "PID/PID.h"
#include "tim.h"
#include "usart.h"

extern float INS_angle[3];
uint8_t UART3_RxBuffer[25];
uint8_t UART6_RxBuffer[16];
float offset_x, offset_y;

ET08A et08a{};

DM_Motor LegMotors[4]{
    DM_Motor(&hcan1, 0x1, DM_Motor::ctrl_mode::mit_mode),
    DM_Motor(&hcan1, 0x2, DM_Motor::ctrl_mode::mit_mode),
    DM_Motor(&hcan1, 0x3, DM_Motor::ctrl_mode::mit_mode),
    DM_Motor(&hcan1, 0x4, DM_Motor::ctrl_mode::mit_mode)
};
GM3508 WheelMotors[2]{
    GM3508(&hcan2, 0x3),
    GM3508(&hcan2, 0x4)
};

PID yaw_pid{
    PID::PID_type::position_type,
    0.2f, 0.0f, 18.0f,
    1000, -1000,
    0.3f, -0.3f
};

void CAN_InterfaceInit();

float wrap(float value, const float min, const float max) {
    value = std::fmod(value - min, max - min);
    return value < 0 ? value + max : value + min;
}

#include "WheelLeg.h"
Leg robot_legs[2]{
    Leg(LegMotors[3], LegMotors[0]),
    Leg(LegMotors[1], LegMotors[2])
};

void shutdown_motors() {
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
        while (HAL_CAN_AddTxMessage(&hcan2, &tx_header, TxBuffer, &txMailbox) != HAL_OK) {}
    }

    osDelay(pdMS_TO_TICKS(20));
}

float speed;
float x = 0.0f;
float roll;
float last_roll = 0.0f;
float droll;

float torque;

void StartDebugTask(void *argument) {
    CAN_InterfaceInit();

    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, UART3_RxBuffer, sizeof(UART3_RxBuffer));

    LegMotors[0].enable();
    LegMotors[1].enable();
    LegMotors[2].enable();
    LegMotors[3].enable();
    osDelay(1000);
    HAL_TIM_Base_Start_IT(&htim6);
    osDelay(2000);
    constexpr float balance_angle = 0.21f;

    float K[4]{-0.0911f, -0.1821f, 0.7f, 0.09f};

    while (true) {
        while (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != pdPASS) {}
        // if (std::abs(INS_angle[2]) > 0.4f) {
        //     shutdown_motors();
        //     continue;
        // }
        static float yaw_target = 0;
        yaw_target = wrap(yaw_target - et08a.rx / 200'000.0f, -std::numbers::pi_v<float>, std::numbers::pi_v<float>);
        if (et08a.sa != 2 || et08a.sd != 2) {
            shutdown_motors();
            continue;
        }
        roll = INS_angle[2] + (robot_legs[0].getPosition().q - robot_legs[1].getPosition().q) / 2;
        speed = (WheelMotors[0].speed - WheelMotors[1].speed) / 2 / 14.8f * 0.065f; // unit: m/s, 14.8为减速比,0.065为轮子半径
        x += speed / 1000;                                                          // 1000为控制频率
        x = std::clamp(x, -0.5f, 0.5f);
        droll = (roll - last_roll) * 1000; // 1000为控制频率
        last_roll = roll;

        torque = -(K[0] * x + K[1] * (speed + et08a.ly / 400.0f) + K[2] * (roll - balance_angle) + K[3] * droll);

        float yaw_torque = yaw_pid.calc(wrap(INS_angle[0] - yaw_target, -std::numbers::pi_v<float>,
                                             std::numbers::pi_v<float>));
        WheelMotors[0].ctrl(torque + yaw_torque);
        WheelMotors[1].ctrl(-torque + yaw_torque);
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
            while (HAL_CAN_AddTxMessage(&hcan2, &tx_header, TxBuffer, &txMailbox) != HAL_OK) {}
        }
    }
}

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
    sFilterConfig.SlaveStartFilterBank = 0;
    if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK) Error_Handler();
    if (HAL_CAN_Start(&hcan1) != HAL_OK) Error_Handler();
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) Error_Handler();

    sFilterConfig.FilterBank = 14;
    sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
    sFilterConfig.FilterIdLow = 0x0000;
    sFilterConfig.FilterIdHigh = 0x0000;
    sFilterConfig.FilterMaskIdLow = 0x0000;
    sFilterConfig.FilterMaskIdHigh = 0x0000;
    sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO1;
    sFilterConfig.FilterActivation = ENABLE;
    sFilterConfig.SlaveStartFilterBank = 14;
    if (HAL_CAN_ConfigFilter(&hcan2, &sFilterConfig) != HAL_OK) Error_Handler();
    if (HAL_CAN_Start(&hcan2) != HAL_OK) Error_Handler();
    if (HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING) != HAL_OK) Error_Handler();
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
        }
    }
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    if (hcan == &hcan2) {
        CAN_RxHeaderTypeDef rx_header;
        uint8_t rx_data[8];
        HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &rx_header, rx_data);
        if (rx_header.StdId == 0x200 + WheelMotors[0].id) {
            WheelMotors[0].update(rx_data);
        } else if (rx_header.StdId == 0x200 + WheelMotors[1].id) {
            WheelMotors[1].update(rx_data);
        }
    }
}

PID leg_position_pidL{
    PID::PID_type::position_type,
    10.0, 0.0f, 600.0f,
    20.0f, -20.0f,
    10.0f, -10.0f
};
PID leg_position_pidR{
    PID::PID_type::position_type,
    10.0, 0.0f, 600.0f,
    20.0f, -20.0f,
    10.0f, -10.0f
};

PID pitch_pid{
    PID::PID_type::position_type,
    3.0f, 0.00001f, 0.0f,
    1000, -1000,
    0.5f, -0.5f
};

PID height_pidL{
    PID::PID_type::position_type,
    50.0f, 0.0f, 1450.0f,
    0.05f, -0.05f,
    5.0f, -5.0f
};

PID height_pidR{
    PID::PID_type::position_type,
    50.0f, 0.0f, 1450.0f,
    0.05f, -0.05f,
    5.0f, -5.0f
};

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    if (huart->Instance == huart3.Instance) {
        if (Size == 25) et08a.decode(UART3_RxBuffer);
        HAL_UARTEx_ReceiveToIdle_DMA(&huart3, UART3_RxBuffer, sizeof(UART3_RxBuffer));
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    constexpr float max_leg_length = 0.325f;
    constexpr float min_leg_length = 0.225f;
    static uint8_t flag = 0;
    if (htim->Instance == htim6.Instance) {
        height_pidL.SetTarget(0.27f);
        height_pidR.SetTarget(0.27f);
        if (flag) {
            // pitch轴平衡
            auto leg_angle = pitch_pid.calc(INS_angle[2]);
            leg_position_pidL.SetTarget(-leg_angle);
            leg_position_pidR.SetTarget(leg_angle);
        }
        if (flag) {
            auto [length,angle] = robot_legs[0].getPosition();
            robot_legs[0].setTorque({1.3f + height_pidL.calc(length), leg_position_pidL.calc(angle)});
        } else {
            auto [length,angle] = robot_legs[1].getPosition();
            robot_legs[1].setTorque({1.3f + height_pidR.calc(length), leg_position_pidR.calc(angle)});
        }
        flag = !flag;
    }
}
