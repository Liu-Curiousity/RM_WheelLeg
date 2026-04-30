#include "task_public.h"
#include "cmsis_os.h"
#include "ET08A.h"
#include "usart.h"
#include "WheelLeg.h"

__attribute__((section(".bss_D1"))) uint8_t UART5_RxBuffer[50];

ET08A et08a{};
extern WheelLeg wheel_leg;

void StartTransmitTask(void *argument) {
    HAL_UARTEx_ReceiveToIdle_DMA(&huart5, UART5_RxBuffer, sizeof(UART5_RxBuffer)); // 开启DBUS接收
    __HAL_DMA_DISABLE_IT(huart5.hdmarx, DMA_IT_HT);                                // 关闭DMA半传输中断

    wheel_leg.set_status(WheelLeg::DISABLE);
    wheel_leg.enable();
    wheel_leg.set_status(WheelLeg::SHUTDOWN);
    osDelay(3000);

    while (true) {
        while (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != pdPASS) {} // 等待接收遥控器数据
        if (et08a.sa != 2 || et08a.sd != 2) {
            wheel_leg.set_status(WheelLeg::SHUTDOWN);
        } else if (wheel_leg.status == WheelLeg::SHUTDOWN) {
            wheel_leg.set_status(WheelLeg::STAND_UP);
            // wheel_leg.set_status(WheelLeg::STANDING);
        }
        wheel_leg.ctrl(et08a.ly / 400.0f, et08a.rx / 200'000.0f,
                       et08a.ld / 400.0f + 0.5f, et08a.rd / 200.0f / 10.0f);
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    if (huart->Instance == huart5.Instance) {
        if (Size == 25) et08a.decode(UART5_RxBuffer);
        static BaseType_t xHigherPriorityTaskWoken;
        vTaskNotifyGiveFromISR(static_cast<TaskHandle_t>(TransmitTaskHandle), &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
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
