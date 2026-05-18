#include "task_public.h"
#include "cmsis_os.h"
#include "ET08A.h"
#include "usart.h"
#include "WheelLeg.h"

__attribute__((section(".bss_D1"))) uint8_t UART5_RxBuffer[50];

ET08A et08a{};
extern WheelLeg wheel_leg;
DM_Motor YawMotor(&hfdcan1, 0x19, DM_Motor::ctrl_mode::mit_mode,false,std::numbers::pi);
static void FDCAN_Init();

void StartTransmitTask(void *argument) {
    FDCAN_Init();                                                                  // 开启FDCAN3
    HAL_UARTEx_ReceiveToIdle_DMA(&huart5, UART5_RxBuffer, sizeof(UART5_RxBuffer)); // 开启DBUS接收
    __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT);                                // 关闭DMA半传输中断

    osDelay(1500);
    wheel_leg.set_status(WheelLeg::DISABLE);
    wheel_leg.enable();
    wheel_leg.set_status(WheelLeg::SHUTDOWN);
    osDelay(100);

    while (true) {
        while (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != pdPASS) {} // 等待接收遥控器数据
        if (et08a.sa != 2 || et08a.sd != 2) {
            wheel_leg.set_status(WheelLeg::SHUTDOWN);
        } else if (wheel_leg.status == WheelLeg::SHUTDOWN) {
            wheel_leg.enable();
            wheel_leg.set_status(WheelLeg::STAND_UP);
        }

        static float speed = et08a.ly / 400.0f;
        static float yaw_speed = -et08a.rx / 150.0f;
        static float leg_length = et08a.ld / 400.0f + 0.5f;
        static float pitch_angle = et08a.rd / 200.0f / 5.0f;

        speed = et08a.ly / 300.0f;
        yaw_speed = -et08a.rx / 150.0f;
        leg_length = 0.9f * leg_length + 0.1f * (et08a.ld / 400.0f + 0.5f);
        pitch_angle = 0.9f * pitch_angle + 0.1f * (et08a.rd / 200.0f / 5.0f);

        wheel_leg.ctrl(speed, yaw_speed, leg_length, pitch_angle);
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

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    if (huart->Instance == huart5.Instance) {
        if (Size == 25) {
            et08a.decode(UART5_RxBuffer);
            static BaseType_t xHigherPriorityTaskWoken;
            vTaskNotifyGiveFromISR(static_cast<TaskHandle_t>(TransmitTaskHandle), &xHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }
        HAL_UARTEx_ReceiveToIdle_DMA(&huart5, UART5_RxBuffer, sizeof(UART5_RxBuffer));
        __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT); // 关闭DMA半传输中断
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart == &huart5) {
        __HAL_UNLOCK(huart);
        HAL_UARTEx_ReceiveToIdle_DMA(huart, UART5_RxBuffer, sizeof(UART5_RxBuffer));
        __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT); // 关闭DMA半传输中断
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
                }
                // static BaseType_t xHigherPriorityTaskWoken;
                // vTaskNotifyGiveFromISR(static_cast<TaskHandle_t>(TransmitTaskHandle), &xHigherPriorityTaskWoken);
                // portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
            }
        }
    }
}
