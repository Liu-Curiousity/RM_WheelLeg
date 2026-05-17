#include <iterator>

#include "task_public.h"
#include "cmsis_os.h"
#include "ET08A.h"
#include "usart.h"
#include "WheelLeg.h"

#include "BMI088.h"
extern BMI088 bmi088;
extern ET08A et08a;
extern WheelLeg wheel_leg;
extern DM_Motor LegMotors[4];

__attribute__((section(".bss_D1")))
struct DebugData {
    float status;
    float speed;
    float yaw;
    float pitch;
    float roll;
    float theta;
    float omega;
    float omega_yaw;
    float displacement;
    float speed_;
    uint8_t eof[4]{0x00, 0x00, 0x80, 0x7f};
} debug_data;

void StartDebugTask(void *argument) {
    HAL_GPIO_WritePin(Power_5V_EN_GPIO_Port, Power_5V_EN_Pin, GPIO_PIN_SET); // 开启5V，给无线串口供电
    while (true) {
        TickType_t xLastWakeTime = xTaskGetTickCount();

        debug_data.status = wheel_leg.status;
        debug_data.speed = wheel_leg.speed;
        // 15.8为减速比,0.0575为轮子半径, unit: m/s;
        debug_data.yaw = wheel_leg.yaw;
        debug_data.pitch = wheel_leg.pitch;
        debug_data.roll = wheel_leg.roll;
        debug_data.theta = wheel_leg.theta;
        debug_data.omega = wheel_leg.omega;
        debug_data.omega_yaw = wheel_leg.omega_yaw;
        debug_data.displacement = wheel_leg.displacement;

        debug_data.speed_ = (wheel_leg.right_wheel.speed - wheel_leg.left_wheel.speed) / 2 / 15.8f * 0.0575f;

        if (HAL_UART_GetState(&huart10) == HAL_UART_STATE_READY) {
            HAL_UART_Transmit_DMA(&huart10, reinterpret_cast<const uint8_t *>(&debug_data), sizeof(debug_data));
        }
        vTaskDelayUntil(&xLastWakeTime, 1);
    }
}
