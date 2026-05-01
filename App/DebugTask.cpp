#include <iterator>

#include "task_public.h"
#include "cmsis_os.h"
#include "ET08A.h"
#include "usart.h"
#include "WheelLeg.h"

extern ET08A et08a;
extern WheelLeg wheel_leg;
extern DM_Motor LegMotors[4];

__attribute__((section(".bss_D1")))
struct DebugData {
    float status;
    float speed;
    float theta;
    float omega;
    float displacement;
    float Angle_l;
    float Angle_r;
    float F_l;
    float F_r;
    uint8_t eof[4]{0x00, 0x00, 0x80, 0x7f};
} debug_data;

void StartDebugTask(void *argument) {
    HAL_GPIO_WritePin(Power_5V_EN_GPIO_Port, Power_5V_EN_Pin, GPIO_PIN_SET); // 开启5V，给无线串口供电
    while (true) {
        TickType_t xLastWakeTime = xTaskGetTickCount();

        debug_data.status = wheel_leg.status;
        debug_data.speed = wheel_leg.speed;
        debug_data.theta = wheel_leg.theta;
        debug_data.omega = wheel_leg.omega;
        debug_data.displacement = wheel_leg.displacement;

        auto [length_l,angle_l] = wheel_leg.left_leg.getPosition();
        auto [length_r,angle_r] = wheel_leg.right_leg.getPosition();
        debug_data.Angle_l = angle_l;
        debug_data.Angle_r = angle_r;

        auto [force_l,torque_l] = wheel_leg.left_leg.getTorque();
        auto [force_r,torque_r] = wheel_leg.right_leg.getTorque();
        debug_data.F_l = force_l * cos(wheel_leg.theta) - torque_l * sin(wheel_leg.theta) / wheel_leg.left_leg.
                         getPosition().d;
        debug_data.F_r = force_r * cos(wheel_leg.theta) - torque_r * sin(wheel_leg.theta) / wheel_leg.right_leg.
                         getPosition().d;

        if (HAL_UART_GetState(&huart10) == HAL_UART_STATE_READY) {
            HAL_UART_Transmit_DMA(&huart10, reinterpret_cast<const uint8_t *>(&debug_data), sizeof(debug_data));
        }
        vTaskDelayUntil(&xLastWakeTime, 1);
    }
}
