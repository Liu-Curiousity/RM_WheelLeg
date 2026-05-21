/**
 * @brief 		WheelLeg.h库文件
 * @detail
 * @author 	    Haoqi Liu
 * @date        2026/1/25
 * @version 	V1.0.0
 * @note 		
 * @warning	    
 * @par 		历史版本
                V1.0.0创建于2026/1/25
 * */

#ifndef WHEELLEG_WHEELLEG_H
#define WHEELLEG_WHEELLEG_H

#include <cmath>
#include <numbers>

#include "PID/PID.h"
#include "DM_Motor.h"
#include "GM3508.h"

struct dqDomain {
    float d; // m, m/s, N
    float q; // rad, rad/s, N·m
};

class Leg {
public:
    Leg(DM_Motor& motor1, DM_Motor& motor2, const PID& PID_length, const PID& PID_angle) :
        LegMotor1(motor1), LegMotor2(motor2), PID_length(PID_length), PID_angle(PID_angle) {}

    static constexpr float LEG_LENGTH_1 = 0.195f;   // 上腿长度(m)
    static constexpr float LEG_LENGTH_2 = 0.225f;   // 下腿长度(m)
    constexpr static float min_leg_length = 0.250f; // 最短腿长, 关节到轮毂中心
    constexpr static float max_leg_length = 0.360f; // 最长腿长, 关节到轮毂中心
    constexpr static float offset_angle = 0.68f;    // 腿伸直后(电机0rad),两大臂夹角的一半,单位rad

    void enable() const;
    void disable() const;

    /**
     * @brief 获取腿部的位置
     * @return dqDomain d轴为腿部长度, q轴为腿部摆角,单位分别为 m 和 rad, 范围[-pi, pi]
     */
    [[nodiscard]] dqDomain getPosition() const;

    /**
     * @brief 获取腿部的速度
     * @return dqDomain d轴为腿部伸缩速度, q轴为腿部旋转速度,单位分别为 m/s 和 rad/s
     */
    [[nodiscard]] dqDomain getSpeed() const;

    /**
     * @brief 获取腿部的力矩
     * @return dqDomain d轴为腿部伸缩力, q轴为腿部旋转力矩,单位分别为 N 和 N·m
     */
    [[nodiscard]] dqDomain getTorque() const;

    /**
     * @brief 设置腿部的力
     * @param torque d轴为法向力, q轴为转矩,单位分别为 N 和 N·m
     */
    void setTorque(dqDomain torque) const;

    /**
     * @brief 设置腿部位置
     * @param position d轴为腿部长度, q轴为腿部摆角,单位分别为 m 和 rad
     * @param torque d轴为法向力前馈, q轴为转矩,单位分别为 N和 N·m
     * @param relu d轴单向pid
     */
    void setPosition(dqDomain position, dqDomain torque = {0, 0}, bool relu = false);

private:
    DM_Motor& LegMotor1;
    DM_Motor& LegMotor2;

    PID PID_length; // 腿部长度PID
    PID PID_angle;  // 腿部摆角PID

    static dqDomain DM_angle_fix(float leg_angle_1, float leg_angle_2);
};

class WheelLeg {
public:
    friend void StartDebugTask(void *argument);

    /**
     * @brief 构造函数
     * @param ctrl_frequency 控制频率
     * @param left_wheel 左轮电机
     * @param right_wheel 右轮电机
     * @param left_leg 左腿
     * @param right_leg 右腿
     * @param PID_wheel_speed 轮子PID
     */
    WheelLeg(const uint16_t ctrl_frequency,
             GM3508& left_wheel, GM3508& right_wheel,
             const Leg& left_leg, const Leg& right_leg,
             const PID& PID_wheel_speed) :
        ctrl_frequency(ctrl_frequency),
        left_leg(left_leg), right_leg(right_leg),
        left_wheel(left_wheel), right_wheel(right_wheel),
        PID_wheel_speed_l(PID_wheel_speed), PID_wheel_speed_r(PID_wheel_speed) {}

    ~WheelLeg() = default;

    enum Status:uint8_t {
        DISABLE,  // 所有电机发送0力矩
        SHUTDOWN, // 关节电机0力矩, 轮毂电机刹车
        STAND_UP, // 起立中
        STANDING, // 站立
        FLOATING, // 离地
        UP_STEP,  // 上台阶中
    };

    void enable();
    void disable();

    // 状态
    bool enabled{false};          // 类使能
    bool gyroscope_mode{false};   // 陀螺模式
    Status status{DISABLE};       // 机器人状态
    float yaw{}, roll{}, pitch{}; // IMU姿态, 单位rad
    float omega_yaw{};            // yaw轴角速度, 单位rad/s
    // LQR状态
    float displacement{}; // 底盘位移, 单位m,前方为正
    float speed{};        // 底盘速度, 单位m/s
    float theta{};        // 与垂直方向的夹角, 前倾为正, 单位rad
    float omega{};        // 角速度, 单位rad/s
    // 配置参数
    const uint16_t ctrl_frequency;                // 控制频率, 单位Hz
    constexpr static float weight = 22.0f;        // 整车质量, 单位kg
    float gyroscope_speed = 4 * std::numbers::pi; // 小陀螺转速, 单位rad/s
    float balance_angle_h = 0.03f;                // 腿最长时的平衡角, 单位rad
    float balance_angle_l = 0.08f;                // 腿最短时的平衡角, 单位rad
    float K[4]{1.0f, 0.24f, 2.4f, 0.26f};         // LQR控制器增益, 可以根据实际情况调整

    void set_status(Status status);

    /**
     * @brief 控制轮腿系统
     * @param target_speed 目标速度，单位m/s
     * @param target_yaw_speed 目标yaw速度，单位rad/s
     * @param gimbal_yaw_angle 云台yaw角度，单位rad
     * @param target_leg_length 目标腿长，范围0~1
     * @param target_pitch_angle 目标pitch角度(受到腿长约束)，单位rad
     */
    void ctrl(float target_speed, float target_yaw_speed, float gimbal_yaw_angle,
              float target_leg_length, float target_pitch_angle);

    /**
     * @brief 控制轮腿系统,在定时器中断中调用
     * @param yaw yaw轴弧度，单位：rad
     * @param roll roll轴弧度，单位：rad
     * @param pitch pitch轴弧度，单位：rad
     */
    void ctrl_isr(float yaw, float roll, float pitch);

private:
    float target_speed{};       // 目标速度, 单位m/s
    float target_yaw_speed{};   // 目标yaw速度, 单位rad/s
    float target_leg_length{};  // 目标腿长,单位m, 关节到轮毂中心
    float target_pitch_angle{}; // 目标pitch角度, 单位rad
    float gimbal_yaw_angle{};   // 云台yaw角度, 单位rad

    Leg left_leg, right_leg;
    GM3508 &left_wheel, &right_wheel;

    PID PID_wheel_speed_l; // 左轮速度PID
    PID PID_wheel_speed_r; // 右轮速度PID

    void update_attitude();
    void ctrl_isr_disable() const;
    void ctrl_isr_shutdown();
    void ctrl_isr_stand_up();
    void ctrl_isr_standing();
    void ctrl_isr_floating();
    void ctrl_isr_up_step();
};

#endif //WHEELLEG_WHEELLEG_H
