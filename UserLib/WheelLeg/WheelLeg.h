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

#include "DM_Motor.h"
#include "GM3508.h"

struct dqDomain {
    float d; // m, m/s, N
    float q; // rad, rad/s, N·m
};

class Leg {
public:
    Leg(DM_Motor& motor1, DM_Motor& motor2) : LegMotor1(motor1), LegMotor2(motor2) {};

    static constexpr float LEG_LENGTH_1 = 0.195f; // 上腿长度(m)
    static constexpr float LEG_LENGTH_2 = 0.225f; // 下腿长度(m)

    void enable() const;
    void disable() const;

    /**
     * @brief 获取腿部的位置
     * @return dqDomain d轴为腿长, q轴为大臂夹角,单位分别为 m 和 rad
     */
    [[nodiscard]] dqDomain getPosition() const;

    /**
     * @brief 获取腿部的速度
     * @return dqDomain d轴为腿部伸缩速度, q轴为腿部旋转速度,单位分别为 m/s和 rad/s
     */
    [[nodiscard]] dqDomain getSpeed() const;

    /**
     * @brief 设置腿部的力
     * @param torque d轴为法向力, q轴为转矩,单位分别为 N和 N·m
     */
    void setTorque(dqDomain torque) const;

private:
    DM_Motor& LegMotor1;
    DM_Motor& LegMotor2;
};

class WheelLeg {
public:
    WheelLeg(const uint16_t ctrl_frequency,
             GM3508& left_wheel, GM3508& right_wheel,
             const Leg left_leg, const Leg right_leg) :
        ctrl_frequency(ctrl_frequency),
        left_leg(left_leg), right_leg(right_leg),
        left_wheel(left_wheel), right_wheel(right_wheel) {}

    ~WheelLeg() = default;

    bool enabled;
    float speed;                   // 底盘速度,单位m/s
    float theta;                   // 与垂直方向的夹角,前倾为正,单位rad
    float alpha;                   // 角加速度,单位rad/s^2
    const uint16_t ctrl_frequency; // 控制频率,单位Hz
    float weight{7.0f};            // 整车质量,单位kg

    void enable();
    void disable();
    void ctrl_isr(float yaw, float roll, float pitch,
                  float target_speed, float target_yaw_speed, float target_leg_length);

    static float wrap(float value, float min, float max);

    // private:
    Leg left_leg, right_leg;
    GM3508 &left_wheel, &right_wheel;
};

#endif //WHEELLEG_WHEELLEG_H
