#include "task_public.h"

#include "dev_referee_ui.h"
#include "infantry_ui.h"
#include "sys_public.h"

RefereeInstance_s *Referee = nullptr;
UI_t UI;

void StartUITask(void *argument) {
    constexpr RefereeInitConfig_s RefereeInitConfig{
        "RefereeSystem", // topic_name
        &huart1,
        UART_IT_MODE
    };
    Referee = Referee_Register(&RefereeInitConfig);


    UI_Register(&UI);
    for (int i=0; i<3; i++) {
        UI_Init(Referee);
    }
    for (;;){
        UI.pitch = 0;
        UI.yaw_now = 0;
        UI_Graphs_Refresh(Referee, UI);
        osDelay(33);

        UI.pitch = 0;
        UI_Number_Refresh(Referee, UI);
        osDelay(33);

        UI.chassis_state = Chassis_Disable;
        UI.shoot_state = Shoot_Off;
        UI.cap_state = Cap_Off;
        UI_String_Refresh(Referee, UI);
        osDelay(33);

        UI.left_wheel = Motor_Normal;
        UI.right_wheel = Motor_Normal;
        UI.left_front_joint = Motor_Normal;
        UI.left_back_joint = Motor_Normal;
        UI.right_front_joint = Motor_Normal;
        UI.right_back_joint = Motor_Normal;
        UI_MotorDown_Refresh(Referee, UI);
        osDelay(33);

        UI.supply = Motor_Normal;
        UI.yaw_motor = Motor_Normal;
        UI.pitch_motor = Motor_Normal;
        UI.friction = Motor_Normal;
        if (UI_Motor_Check(UI)) {
            UI_MotorUp_Refresh(Referee, UI);
            osDelay(33);
        }
    }
}
