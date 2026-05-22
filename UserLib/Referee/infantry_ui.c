#include "infantry_ui.h"
#include "retarget.h"

#include "cmsis_os.h"

// TODO: 行车线,空指针

#ifndef ANGLE_PROJECT
#define ANGLE_PROJECT(a)                           \
    do {                                          \
        while ((a) >= 360.0f) { (a) -= 360.0f; }  \
        while ((a) < 0.0f)  { (a) += 360.0f; }   \
    } while (0)
#endif

char chassis_str[5][10]={
    "Disable",
    "Normal",
    "Gyro",
    "Follow",
    "Jump"
};
char shoot_str[3][10]={
    "Shoot_Off",
    "Shoot_Car",
    "Shoot_Em"
};
char super_cap_str[3][10]={
    "Cap_Off",
    "Cap_On",
    "Cap_Err"
};


static void UI_Graphs_Init(RefereeInstance_s *ref_instance);
static void UI_Number_Init(RefereeInstance_s *ref_instance);
static void UI_MotorDown_Init(RefereeInstance_s *ref_instance);
static void UI_MotorUp_Init(RefereeInstance_s *ref_instance);
static void UI_String_Init(RefereeInstance_s *ref_instance);
static void UI_Static_Init(RefereeInstance_s *ref_instance);
static void UI_Body_Init(RefereeInstance_s *ref_instance);

static void UI_Find_Leg_To_Wheel(float leg_length, float theta, float hip_x, float hip_y, uint16_t *wheel_x, uint16_t *wheel_y, uint16_t *knee_x, uint16_t *knee_y);

/***********************************************初始化**********************************************************************/

void UI_Register(UI_t *UI)
{
    UI->find_bool = true;
    UI->super_cap = 30;
    UI->yaw_zero = 0;
    UI->yaw_now = 0;

    UI->leg_length = 0.2;
    UI->vx = 0;
    UI->vw = 0;
    UI->pitch = 0;

    UI->left_leg_length = 0.2;
    UI->right_leg_length = 0.2;
    UI->left_theta = 0;
    UI->right_theta = 0;

    UI->left_wheel = Motor_Normal;
    UI->right_wheel = Motor_Normal;
    UI->left_front_joint = Motor_Normal;
    UI->left_back_joint = Motor_Normal;
    UI->right_front_joint = Motor_Normal;
    UI->right_back_joint = Motor_Normal;

    UI->supply = Motor_Normal;
    UI->yaw_motor = Motor_Normal;
    UI->pitch_motor = Motor_Normal;
    UI->friction = Motor_Normal;

    UI->chassis_state = Chassis_Disable;
    UI->shoot_state = Shoot_Off;
    UI->cap_state = Cap_Off;
}

void UI_Init(RefereeInstance_s *ref_instance)
{
    UI_Graphs_Init(ref_instance);
    osDelay(35);
    UI_Number_Init(ref_instance);
    osDelay(35);
    UI_MotorDown_Init(ref_instance);
    osDelay(35);
    UI_MotorUp_Init(ref_instance);
    osDelay(35);
    UI_String_Init(ref_instance);
    osDelay(35);
    UI_Static_Init(ref_instance);
    osDelay(35);
    UI_Body_Init(ref_instance);
    osDelay(35);
}

// 动态
// 线条\框
static void UI_Graphs_Init(RefereeInstance_s *ref_instance)
{
    // 自瞄框
    Referee_UI_Draw_Rectangle(ref_instance,"AM1",UI_Graph_Add,1,UI_Color_Pink,5,760,640,1160,440);
    // 超电能量条
    Referee_UI_Draw_Arc(ref_instance,"SP1",UI_Graph_Add,1,UI_Color_Green,125,135,10,960,540,300,300);
    // 行车线left
    Referee_UI_Draw_Line(ref_instance,"CL1",UI_Graph_Add,1,UI_Color_Cyan,3,660,0,860,500);
    // 行车线right
    Referee_UI_Draw_Line(ref_instance,"CR1",UI_Graph_Add,1,UI_Color_Cyan,3,1260,0,1060,500);
    // 云台位置
    Referee_UI_Draw_Arc(ref_instance,"YT1",UI_Graph_Add,1,UI_Color_Yellow,345,15,10,960,540,250,250);
    
    // 推送数据
    Referee_UI_PushUp_Graphs(ref_instance);
}

// 动态
// 数字
static void UI_Number_Init(RefereeInstance_s *ref_instance)
{
    // 腿长
    Referee_UI_Draw_Float(ref_instance,"LG1",UI_Graph_Add,0,UI_Color_White,20,2,400,500,0.0f);
    // 前进速度
    Referee_UI_Draw_Float(ref_instance,"VX1",UI_Graph_Add,0,UI_Color_White,20,2,400,600,0.0f);
    // 旋转速度
    Referee_UI_Draw_Float(ref_instance,"VW1",UI_Graph_Add,0,UI_Color_White,20,2,400,700,0.0f);
    // 俯仰角
    Referee_UI_Draw_Float(ref_instance,"PT1",UI_Graph_Add,0,UI_Color_White,20,2,400,800,0.0f);
    // 超电能量百分比
    Referee_UI_Draw_Int(ref_instance,"PW1",UI_Graph_Add,0,UI_Color_White,20,2,400,900,0);

    // 推送数据
    Referee_UI_PushUp_Graphs(ref_instance);
}

// 动态
static void UI_MotorDown_Init(RefereeInstance_s *ref_instance)
{
    // 左腿轮毂
    Referee_UI_Draw_Circle(ref_instance,"WL1",UI_Graph_Add,8,UI_Color_Green,2,1720,500,15);
    // 左腿大腿
    Referee_UI_Draw_Line(ref_instance,"LT1",UI_Graph_Add,8,UI_Color_Cyan,3,1720,640,1670,570);
    // 左腿小腿
    Referee_UI_Draw_Line(ref_instance,"LC1",UI_Graph_Add,8,UI_Color_Cyan,3,1720,500,1670,570);
    // 右腿轮毂
    Referee_UI_Draw_Circle(ref_instance,"WR1",UI_Graph_Add,8,UI_Color_Green,2,1820,500,15);
    // 右腿大腿
    Referee_UI_Draw_Line(ref_instance,"RT1",UI_Graph_Add,8,UI_Color_Cyan,3,1820,640,1770,570);
    // 右腿小腿
    Referee_UI_Draw_Line(ref_instance,"RC1",UI_Graph_Add,8,UI_Color_Cyan,3,1820,500,1770,570);
    // 拨弹盘
    Referee_UI_Draw_Ellipse(ref_instance,"BD1",UI_Graph_Add,8,UI_Color_Green,2,1770,670,30,10);

    // 推送数据
    Referee_UI_PushUp_Graphs(ref_instance);
}

// 动态
static void UI_MotorUp_Init(RefereeInstance_s *ref_instance)
{
    // 左腿前侧关节
    Referee_UI_Draw_Circle(ref_instance,"LJ1",UI_Graph_Add,7,UI_Color_Pink,2,1730,640,10);
    // 左腿后侧关节
    Referee_UI_Draw_Circle(ref_instance,"LJ2",UI_Graph_Add,7,UI_Color_Pink,2,1710,640,10);
    // 右腿前侧关节
    Referee_UI_Draw_Circle(ref_instance,"RJ1",UI_Graph_Add,7,UI_Color_Pink,2,1830,640,10);
    // 右腿后侧关节
    Referee_UI_Draw_Circle(ref_instance,"RJ2",UI_Graph_Add,7,UI_Color_Pink,2,1810,640,10);
    // Yaw电机
    Referee_UI_Draw_Ellipse(ref_instance,"YW1",UI_Graph_Add,7,UI_Color_Pink,2,1770,710,20,10);
    // Pitch电机
    Referee_UI_Draw_Ellipse(ref_instance,"PM1",UI_Graph_Add,7,UI_Color_Pink,2,1720,745,10,10);
    // 摩擦轮电机
    Referee_UI_Draw_Ellipse(ref_instance,"FC1",UI_Graph_Add,7,UI_Color_Pink,2,1840,735,10,20);

    // 推送数据
    Referee_UI_PushUp_Graphs(ref_instance);
}

// 动态
// 底盘模式,自瞄模式,超电开关
static void UI_String_Init(RefereeInstance_s *ref_instance)
{
    char part1[10] = "Disable";
    char part2[10] = "Shoot_Off";
    char part3[10] = "Cap_Off";
    char StringData[30];

    snprintf(StringData, sizeof(StringData), "%-9.9s %-9.9s %-9.9s",
             part1, part2, part3);

    Referee_UI_Draw_String(ref_instance,"STR",UI_Graph_Add,0,UI_Color_White,30,30,3,600,50,StringData);

    // 推送数据
    Referee_UI_PushUp_String(ref_instance);
}

// 静态
// 超电框,瞄准线*4
static void UI_Static_Init(RefereeInstance_s *ref_instance)
{
    // 超电框
    Referee_UI_Draw_Arc(ref_instance,"SP2",UI_Graph_Add,3,UI_Color_White,40,140,10,960,540,300,300);
    // 瞄准线竖
    Referee_UI_Draw_Line(ref_instance,"MZ1",UI_Graph_Add,3,UI_Color_Pink,3,960,490,960,590);
    // 3m线
    Referee_UI_Draw_Line(ref_instance,"MZ2",UI_Graph_Add,3,UI_Color_Pink,3,930,500,990,500);
    // 5m线
    Referee_UI_Draw_Line(ref_instance,"MZ3",UI_Graph_Add,3,UI_Color_Pink,3,930,520,990,520);
    // 10m线
    Referee_UI_Draw_Line(ref_instance,"MZ4",UI_Graph_Add,3,UI_Color_Pink,3,930,540,990,540);

    // 推送数据
    Referee_UI_PushUp_Graphs(ref_instance);
}

// 静态
// 机体画*5
static void UI_Body_Init(RefereeInstance_s *ref_instance)
{
    // 机体轮廓
    Referee_UI_Draw_Rectangle(ref_instance,"BDY",UI_Graph_Add,9,UI_Color_Cyan,2,1680,630,1860,710);
    // 鹅颈
    Referee_UI_Draw_Rectangle(ref_instance,"NK1",UI_Graph_Add,9,UI_Color_Cyan,2,1760,710,1780,730);
    // 云台
    Referee_UI_Draw_Rectangle(ref_instance,"YT2",UI_Graph_Add,9,UI_Color_Cyan,2,1700,730,1840,760);
    // 枪管
    Referee_UI_Draw_Rectangle(ref_instance,"GN1",UI_Graph_Add,9,UI_Color_Cyan,2,1840,732,1900,740);
    // 枪口
    Referee_UI_Draw_Rectangle(ref_instance,"MU1",UI_Graph_Add,9,UI_Color_Cyan,2,1880,740,1900,750);

    // 推送数据
    Referee_UI_PushUp_Graphs(ref_instance);
}

/***********************************************刷新**********************************************************************/

void UI_Graphs_Refresh(RefereeInstance_s *ref_instance, UI_t UI)
{
    // 自瞄框
    if (UI.find_bool == true) {
        Referee_UI_Draw_Rectangle(ref_instance,"AM1",UI_Graph_Change,1,UI_Color_Green,5,760,640,1160,440);
    } else {
        Referee_UI_Draw_Rectangle(ref_instance,"AM1",UI_Graph_Change,1,UI_Color_Pink,5,760,640,1160,440);
    }
    // 超电能量条
    Referee_UI_Draw_Arc(ref_instance,"SP1",UI_Graph_Change,1,UI_Color_Green,(140-UI.super_cap),140,10,960,540,300,300);
    // 行车线
    int16_t vp_y = VP_ZERO + UI.pitch * 1;
    if (vp_y >= 500){
        // 远端宽度
        uint16_t width = (1260-660) * (vp_y - 500) / vp_y;
        Referee_UI_Draw_Line(ref_instance,"CL1",UI_Graph_Change,1,UI_Color_Cyan,3,660,0,(960-width/2),500);
        Referee_UI_Draw_Line(ref_instance,"CR1",UI_Graph_Change,1,UI_Color_Cyan,3,1260,0,(960+width/2),500);
    } else {
        Referee_UI_Draw_Line(ref_instance,"CL1",UI_Graph_Change,1,UI_Color_Cyan,3,660,0,960,vp_y);
        Referee_UI_Draw_Line(ref_instance,"CR1",UI_Graph_Change,1,UI_Color_Cyan,3,1260,0,960,vp_y);
    }
    // 云台位置
    int16_t start_angle, end_angle;
    start_angle = UI.yaw_now-UI.yaw_zero-10;
    end_angle = UI.yaw_now-UI.yaw_zero+10;
    ANGLE_PROJECT(start_angle);
    ANGLE_PROJECT(end_angle);
    Referee_UI_Draw_Arc(ref_instance,"YT1",UI_Graph_Change,1,UI_Color_Yellow,start_angle,end_angle,10,960,540,250,250);

    // 推送数据
    Referee_UI_PushUp_Graphs(ref_instance);
}

void UI_Number_Refresh(RefereeInstance_s *ref_instance, UI_t UI) {
    // 腿长
    Referee_UI_Draw_Float(ref_instance,"LG1",UI_Graph_Change,0,UI_Color_White,20,2,400,500,UI.leg_length);
    // 前进速度
    Referee_UI_Draw_Float(ref_instance,"VX1",UI_Graph_Change,0,UI_Color_White,20,2,400,600,UI.vx);
    // 旋转速度
    Referee_UI_Draw_Float(ref_instance,"VW1",UI_Graph_Change,0,UI_Color_White,20,2,400,700,UI.vw);
    // 俯仰角
    Referee_UI_Draw_Float(ref_instance,"PT1",UI_Graph_Change,0,UI_Color_White,20,2,400,800,UI.pitch);
    // 超电能量百分比
    Referee_UI_Draw_Int(ref_instance,"PW1",UI_Graph_Change,0,UI_Color_White,20,2,400,900,UI.super_cap);

    // 推送数据
    Referee_UI_PushUp_Graphs(ref_instance);

}

void UI_MotorDown_Refresh(RefereeInstance_s *ref_instance, UI_t UI)
{
    // 左腿
    uint16_t wheel_x,wheel_y,knee_x,knee_y;
    UI_Find_Leg_To_Wheel(UI.left_leg_length, UI.left_theta, 1720, 640, &wheel_x, &wheel_y, &knee_x, &knee_y);
    // 左腿轮毂
    Referee_UI_Draw_Circle(ref_instance,"WL1",UI_Graph_Change,8,UI.left_wheel,2,wheel_x,wheel_y,15);
    // 左腿大腿
    Referee_UI_Draw_Line(ref_instance,"LT1",UI_Graph_Change,8,UI_Color_Cyan,3,1720,640,knee_x,knee_y);
    // 左腿小腿
    Referee_UI_Draw_Line(ref_instance,"LC1",UI_Graph_Change,8,UI_Color_Cyan,3,wheel_x,wheel_y,knee_x,knee_y);
    // 右腿
    UI_Find_Leg_To_Wheel(UI.right_leg_length, UI.right_theta, 1820, 640, &wheel_x, &wheel_y, &knee_x, &knee_y);
    // 右腿轮毂
    Referee_UI_Draw_Circle(ref_instance,"WR1",UI_Graph_Change,8,UI.right_wheel,2,wheel_x,wheel_y,15);
    // 右腿大腿
    Referee_UI_Draw_Line(ref_instance,"RT1",UI_Graph_Change,8,UI_Color_Cyan,3,1820,640,knee_x,knee_y);
    // 右腿小腿
    Referee_UI_Draw_Line(ref_instance,"RC1",UI_Graph_Change,8,UI_Color_Cyan,3,wheel_x,wheel_y,knee_x,knee_y);
    // 拨弹盘
    Referee_UI_Draw_Ellipse(ref_instance,"BD1",UI_Graph_Change,8,UI.supply,2,1770,670,30,10);

    // 推送数据
    Referee_UI_PushUp_Graphs(ref_instance);
}

void UI_MotorUp_Refresh(RefereeInstance_s *ref_instance, UI_t UI)
{
    // 左腿前侧关节
    Referee_UI_Draw_Circle(ref_instance,"LJ1",UI_Graph_Change,7,UI.left_front_joint,2,1730,640,10);
    // 左腿后侧关节
    Referee_UI_Draw_Circle(ref_instance,"LJ2",UI_Graph_Change,7,UI.left_back_joint,2,1710,640,10);
    // 右腿前侧关节
    Referee_UI_Draw_Circle(ref_instance,"RJ1",UI_Graph_Change,7,UI.right_front_joint,2,1830,640,10);
    // 右腿后侧关节
    Referee_UI_Draw_Circle(ref_instance,"RJ2",UI_Graph_Change,7,UI.right_back_joint,2,1810,640,10);
    // Yaw电机
    Referee_UI_Draw_Ellipse(ref_instance,"YW1",UI_Graph_Change,7,UI.yaw_motor,2,1770,710,20,10);
    // Pitch电机
    Referee_UI_Draw_Ellipse(ref_instance,"PM1",UI_Graph_Change,7,UI.pitch_motor,2,1720,745,10,10);
    // 摩擦轮电机
    Referee_UI_Draw_Ellipse(ref_instance,"FC1",UI_Graph_Change,7,UI.friction,2,1840,735,10,20);

    // 推送数据
    Referee_UI_PushUp_Graphs(ref_instance);
}

void UI_String_Refresh(RefereeInstance_s *ref_instance, UI_t UI)
{
    char StringData[30];
    snprintf(StringData, sizeof(StringData), "%-9.9s %-9.9s %-9.9s",
             chassis_str[UI.chassis_state], shoot_str[UI.shoot_state], super_cap_str[UI.cap_state]);

    Referee_UI_Draw_String(ref_instance,"STR",UI_Graph_Change,0,UI_Color_White,30,30,3,600,50,StringData);

    // 推送数据
    Referee_UI_PushUp_String(ref_instance);
}

/***********************************************功能**********************************************************************/

static void UI_Find_Leg_To_Wheel(float leg_length, float theta, float hip_x, float hip_y, uint16_t *wheel_x, uint16_t *wheel_y, uint16_t *knee_x, uint16_t *knee_y)
{
    float wx, wy;
    float mx, my;
    float d;
    wx = hip_x - leg_length * 400.0f * cos(theta);
    wy = hip_y - leg_length * 400.0f * sin(theta);
    *wheel_x = (uint16_t)(wx + 0.5f);
    *wheel_y = (uint16_t)(wy + 0.5f);
    mx = (hip_x + wx) / 2.0f;
    my = (hip_y + wy) / 2.0f;
    d=sqrt((wx - hip_x) * (wx - hip_x) + (wy - hip_y) * (wy - hip_y));
    if (d < 0.001f) {   // 防止除以0
        *knee_x = (uint16_t)(mx + 0.5f);
        *knee_y = (uint16_t)(my + 0.5f);
        return;
    }
    *knee_x = (uint16_t)(mx + 50 * (hip_y - wy) / d + 0.5f);
    *knee_y = (uint16_t)(my + 50 * (wx - hip_x) / d + 0.5f);
}

uint8_t UI_Motor_Check(UI_t UI)
{
    static uint8_t init_flag = 0;
    static UI_Motor_e last_left_front_joint;
    static UI_Motor_e last_left_back_joint;
    static UI_Motor_e last_right_front_joint;
    static UI_Motor_e last_right_back_joint;
    static UI_Motor_e last_yaw_motor;
    static UI_Motor_e last_pitch_motor;
    static UI_Motor_e last_friction;
    uint8_t change_flag = 0;
    if (init_flag == 0) {
        last_left_front_joint  = UI.left_front_joint;
        last_left_back_joint    = UI.left_back_joint;
        last_right_front_joint = UI.right_front_joint;
        last_right_back_joint   = UI.right_back_joint;
        last_yaw_motor   = UI.yaw_motor;
        last_pitch_motor = UI.pitch_motor;
        last_friction    = UI.friction;

        init_flag = 1;
        return 1;
    }
    if ((last_left_front_joint  != UI.left_front_joint)  ||
        (last_left_back_joint   != UI.left_back_joint)   ||
        (last_right_front_joint != UI.right_front_joint) ||
        (last_right_back_joint  != UI.right_back_joint)  ||
        (last_yaw_motor         != UI.yaw_motor)         ||
        (last_pitch_motor       != UI.pitch_motor)       ||
        (last_friction          != UI.friction)) {
        change_flag = 1;
        }
    last_left_front_joint  = UI.left_front_joint;
    last_left_back_joint   = UI.left_back_joint;
    last_right_front_joint = UI.right_front_joint;
    last_right_back_joint  = UI.right_back_joint;
    last_yaw_motor         = UI.yaw_motor;
    last_pitch_motor       = UI.pitch_motor;
    last_friction          = UI.friction;
    return change_flag;
}
