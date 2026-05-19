#ifndef __INFANTRY_UI_H__
#define __INFANTRY_UI_H__

#include "dev_referee_ui.h"

#ifdef __cplusplus
extern "C" {
#endif

#define UI_LEG_LEN_MAX      0.4f
#define UI_LEG_LEN_MIN      0.2f

#define VP_ZERO             700

typedef enum {
    Motor_Error = 5,
    Motor_Waring = 1,
    Motor_Normal = 2,
}UI_Motor_e;

typedef enum {
    Chassis_Disable = 0,
    Chassis_Normal = 1,
    Chassis_Gyro = 2,
    Chassis_Follow = 3,
    Chassis_Jump = 4,
}UI_Chassis_e;

typedef enum {
    Shoot_Off = 0,
    Shoot_Car = 1,
    Shoot_Em = 2,
}UI_Shoot_e;

typedef enum {
    Cap_Off = 0,
    Cap_On = 1,
    Cap_Err = 2,
}UI_SuperCap_e;

typedef struct {
    bool find_bool;                // 0,未找到目标 1，找到目标
    uint8_t super_cap;             // 超电剩余电量0~100
    uint16_t yaw_zero;              // 正方向，0~360
    uint16_t yaw_now;               // 当前位置，0~360

    float leg_length;              // 腿长指针
    float vx;                      // 前进速度指针
    float vw;                      // 旋转速度指针
    float pitch;                    // 俯仰角,角度,-180~180

    float left_leg_length;         // 左腿长指针
    float right_leg_length;        // 右腿长指针
    float left_theta;              // 左腿角度指针
    float right_theta;             // 右腿角度指针
    UI_Motor_e left_wheel;          // 左轮毂
    UI_Motor_e right_wheel;         // 右轮毂
    UI_Motor_e left_front_joint;    // 左前关节
    UI_Motor_e left_back_joint;     // 左后关节
    UI_Motor_e right_front_joint;   // 右前关节
    UI_Motor_e right_back_joint;    // 右后关节
    UI_Motor_e supply;              // 拨弹盘
    UI_Motor_e yaw_motor;           // yaw 电机
    UI_Motor_e pitch_motor;         // pitch 电机
    UI_Motor_e friction;            // 摩擦轮电机,二合一

    UI_Chassis_e chassis_state;
    UI_Shoot_e shoot_state;
    UI_SuperCap_e cap_state;
}UI_t;

void UI_Register(UI_t *UI);

void UI_Init(RefereeInstance_s *ref_instance);
void UI_Graphs_Refresh(RefereeInstance_s *ref_instance, UI_t UI);
void UI_Number_Refresh(RefereeInstance_s *ref_instance, UI_t UI);
void UI_MotorDown_Refresh(RefereeInstance_s *ref_instance, UI_t UI);
void UI_MotorUp_Refresh(RefereeInstance_s *ref_instance, UI_t UI);
void UI_String_Refresh(RefereeInstance_s *ref_instance, UI_t UI);

uint8_t UI_Motor_Check(UI_t UI);

#ifdef __cplusplus
}
#endif

#endif
