#include <cstring>
#include <filesystem>

#include "task_public.h"
#include "cmsis_os.h"
#include "dev_referee_ui.h"
#include "ET08A.h"
#include "sys_public.h"
#include "usart.h"
#include "WheelLeg.h"
#include "SuperCap.h"

bool ctrl_channel = false; // true:ETA08A, false:Gimbal

__attribute__((section(".bss_D1"))) uint8_t UART5_RxBuffer[50];

struct TransmitPack {
    int16_t Vw : 16;                 // 角速度[0:15]
    uint8_t shoot_limit : 8;         // 射速上限[32:39]
    uint8_t cooling_value : 8;       // 冷却[40:47]
    uint8_t current_shoot_value : 8; // 当前热量[48:55]
    //裁判系统数据
    WheelLeg::Status chassis_state : 3; // [56:58]
} transmit_data;

struct RecievePack {
    bool robot_state : 1;    // 使能状态[0：0]
    bool supercap_state : 1; // 超电[1:1]
    bool gyro_state : 1;     // 小陀螺状态[2:2]
    uint8_t reserved : 5;
    uint8_t target_l0 : 8;   // 目标腿长[8:15]
    uint16_t Vx : 16;        // 前后速度[16:31]
    uint16_t Vw_gimbal : 16; // 云台角速度[32:47]

    bool ui_flash : 1;
    bool FRC_alive_left : 1;
    bool FRC_alive_right : 1;
    bool FRC_open : 1;
    bool supply_open : 1;
    bool auto_aim_fu : 1;
    bool auto_aim_outpost : 1;
    bool find_bool : 1;
    //UI数据[48:55]
} receive_data;

ET08A et08a{};
extern WheelLeg wheel_leg;
extern RefereeInstance_s *Referee;
DM_Motor YawMotor(&hfdcan1, 0x19, DM_Motor::ctrl_mode::mit_mode, false, std::numbers::pi);
SuperCap super_cap{&hfdcan3, 0xC2, 0xC1};
static void FDCAN_Init();

osThreadId_t TransmitTaskHandle;

void StartTransmitTask(void *argument) {
    while (true) {
        transmit_data.Vw = wheel_leg.omega_yaw / 20 * INT16_MAX + INT16_MAX; // yaw轴角速度, 单位rad/s
        transmit_data.shoot_limit = Referee->origin_data.ext_robot_status.shooter_barrel_heat_limit;
        transmit_data.cooling_value = Referee->origin_data.ext_robot_status.shooter_barrel_cooling_value;
        transmit_data.current_shoot_value = Referee->origin_data.ext_power_heat_data.shooter_17mm_1_barrel_heat;
        transmit_data.chassis_state = wheel_leg.status;
        /*定义CAN数据包头*/
        static FDCAN_TxHeaderTypeDef TxHeader = {
            0x200, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, FDCAN_DLC_BYTES_8, FDCAN_ESI_ACTIVE,
            FDCAN_BRS_OFF,FDCAN_CLASSIC_CAN, FDCAN_NO_TX_EVENTS, 0
        };
        TxHeader.Identifier = 0x91;
        while (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &TxHeader, reinterpret_cast<const uint8_t *>(&transmit_data)) !=
               HAL_OK) {
            delay_us(100);
        }
        delay_ms(1);
    }
}

void StartCommunicateTask(void *argument) {
    FDCAN_Init();                                                                  // 开启FDCAN3
    HAL_UARTEx_ReceiveToIdle_DMA(&huart5, UART5_RxBuffer, sizeof(UART5_RxBuffer)); // 开启DBUS接收
    __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT);                                // 关闭DMA半传输中断

    delay_ms(1500);
    wheel_leg.set_status(WheelLeg::DISABLE);
    wheel_leg.enable();
    wheel_leg.set_status(WheelLeg::SHUTDOWN);
    delay_ms(100);


    constexpr osThreadAttr_t receiveTask_attributes{
        .name = "CommunicateTask",
        .stack_size = 256 * 4,
        .priority = (osPriority_t)osPriorityAboveNormal,
    };
    TransmitTaskHandle = osThreadNew(StartTransmitTask, NULL, &receiveTask_attributes);

    while (true) {
        while (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != pdPASS) {} // 等待接收遥控器数据
        static float speed;
        static float yaw_speed;
        static float gimbal_yaw_angle;
        static float leg_length;
        static float pitch_angle;
        static bool flag = true;
        if (ctrl_channel) {
            if (et08a.sa != 2 || et08a.sd != 2) {
                wheel_leg.set_status(WheelLeg::SHUTDOWN);
                flag = true;
            } else if (flag == true && wheel_leg.status == WheelLeg::SHUTDOWN) {
                wheel_leg.enable();
                wheel_leg.set_status(WheelLeg::STAND_UP);
                flag = false;
            }
            speed = et08a.ly / 300.0f;
            yaw_speed = -et08a.rx / 150.0f;
            gimbal_yaw_angle = 0;
            leg_length = 0.9f * leg_length + 0.1f * (et08a.ld / 400.0f + 0.5f);
            pitch_angle = 0.9f * pitch_angle + 0.1f * (et08a.rd / 200.0f / 5.0f);

            wheel_leg.ctrl(speed, yaw_speed, gimbal_yaw_angle, leg_length, pitch_angle);
        } else {
            if (!receive_data.robot_state) {
                wheel_leg.set_status(WheelLeg::SHUTDOWN);
                flag = true;
            } else if (flag == true && wheel_leg.status == WheelLeg::SHUTDOWN) {
                wheel_leg.set_status(WheelLeg::DISABLE);
                delay_ms(10);
                wheel_leg.enable();
                delay_ms(10);
                wheel_leg.set_status(WheelLeg::STAND_UP);
                flag = false;
            }
            speed = (receive_data.Vx - INT16_MAX) * 20.0f / INT16_MAX;
            yaw_speed = 0.5f * (receive_data.Vw_gimbal - INT16_MAX) * 20.0f / INT16_MAX;
            gimbal_yaw_angle = YawMotor.angle;
            leg_length = 0.9f * leg_length + 0.1f * (receive_data.target_l0 / 255.0f);
            pitch_angle = 0.017f;
            wheel_leg.gyroscope_mode = receive_data.gyro_state;
            wheel_leg.ctrl(speed, yaw_speed, gimbal_yaw_angle, leg_length, pitch_angle);
        }
    }
}

void FDCAN_Init() {
    FDCAN_FilterTypeDef sFilterConfig;
    /* Configure Rx filter */
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 2;
    sFilterConfig.FilterType = FDCAN_FILTER_RANGE;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
    sFilterConfig.FilterID1 = 0x00000000;
    sFilterConfig.FilterID2 = 0x000007FF;
    if (HAL_FDCAN_ConfigFilter(&hfdcan3, &sFilterConfig) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) !=
        HAL_OK) {
        Error_Handler();
    }
    if (HAL_FDCAN_Start(&hfdcan3) != HAL_OK) {
        Error_Handler();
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
            if (hfdcan == &hfdcan3) {
                if (RxHeader.Identifier == YawMotor.id) {
                    YawMotor.update(rx_data);
                } else if (RxHeader.Identifier == 0x78) {
                    std::memcpy(&receive_data, rx_data, 8);
                    if (!ctrl_channel) {
                        static BaseType_t xHigherPriorityTaskWoken;
                        vTaskNotifyGiveFromISR(static_cast<TaskHandle_t>(CommunicateTaskHandle),
                                               &xHigherPriorityTaskWoken);
                        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
                    }
                } else if (RxHeader.Identifier == super_cap.MasterID) {
                    super_cap.update(rx_data);
                }
            }
        }
    }
}


#include "bsp_uart.h"

extern uint8_t id;
extern UartInstance_s *uart_instance[UART_MAX_CNT];

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    if (huart->Instance == huart5.Instance) {
        if (Size == 25) {
            et08a.decode(UART5_RxBuffer);
            if (ctrl_channel) {
                static BaseType_t xHigherPriorityTaskWoken;
                vTaskNotifyGiveFromISR(static_cast<TaskHandle_t>(CommunicateTaskHandle), &xHigherPriorityTaskWoken);
                portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
            }
        }
        HAL_UARTEx_ReceiveToIdle_DMA(&huart5, UART5_RxBuffer, sizeof(UART5_RxBuffer));
        __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT); // 关闭DMA半传输中断
    }

    for (uint8_t i = 0; i < id; i++) {
        if (uart_instance[i]->uart_handle == huart) {
            uart_instance[i]->rx_size = Size;

            if (uart_instance[i]->mode == UART_IDLE_MODE &&
                uart_instance[i]->uart_module_callback != NULL) {
                uart_instance[i]->uart_module_callback(uart_instance[i]);

                uart_instance[i]->rx_cnt++;
                if (uart_instance[i]->rx_cnt >= 0xFFFF) {
                    uart_instance[i]->rx_cnt = 0;
                }
            }
            break;
        }
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart == &huart5) {
        __HAL_UNLOCK(huart);
        HAL_UARTEx_ReceiveToIdle_DMA(huart, UART5_RxBuffer, sizeof(UART5_RxBuffer));
        __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT); // 关闭DMA半传输中断
    }
    for (uint8_t i = 0; i < id; i++) {
        if (uart_instance[i]->uart_handle == huart) {
            if (uart_instance[i]->mode == UART_IDLE_MODE) {
                HAL_UARTEx_ReceiveToIdle_DMA(huart,
                                             uart_instance[i]->rx_buff,
                                             UART_RX_BUFF_LEN);
                __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
            } else if (uart_instance[i]->mode == UART_DMA_MODE) {
                HAL_UART_Receive_DMA(huart,
                                     uart_instance[i]->rx_buff,
                                     uart_instance[i]->rx_len);
            }
            break;
        }
    }
}
