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

struct dqDomain {
    float d; // m, m/s, N
    float q; // rad, rad/s, N·m
};

class Leg {
public:
    Leg(DM_Motor& motor1, DM_Motor& motor2) : LegMotor1(motor1), LegMotor2(motor2) {};

    static constexpr float LEG_LENGTH_1 = 0.195f; // 上腿长度(m)
    static constexpr float LEG_LENGTH_2 = 0.225f; // 下腿长度(m)

    dqDomain getPosition() {
        float theta = (LegMotor2.angle - LegMotor1.angle) / 2;
        theta += 0.75f; // 调整零位,TODO: 需要改电机零点
        float sin_theta = sin(theta);
        float cos_theta = cos(theta);
        float leg_length = LEG_LENGTH_1 * cos_theta + sqrt(
                               LEG_LENGTH_2 * LEG_LENGTH_2 - LEG_LENGTH_1 * LEG_LENGTH_1 * sin_theta * sin_theta);
        return {leg_length, LegMotor1.angle + LegMotor2.angle};
    }

    dqDomain getSpeed() {
        float theta = (LegMotor2.angle - LegMotor1.angle) / 2;
        theta += 0.75f; // 调整零位,TODO: 需要改电机零点
        float sin_theta = sin(theta);
        float cos_theta = cos(theta);
        float leg_speed = (LegMotor1.speed - LegMotor2.speed) / 2 * -sin_theta *
                          (LEG_LENGTH_1 + LEG_LENGTH_1 * LEG_LENGTH_1 * cos_theta /
                           sqrt(LEG_LENGTH_2 * LEG_LENGTH_2 - LEG_LENGTH_1 * LEG_LENGTH_1 * sin_theta * sin_theta));
        return {leg_speed, LegMotor1.speed + LegMotor2.speed};
    }

    void setTorque(dqDomain torque) {
        float theta = (LegMotor1.angle - LegMotor2.angle) / 2;
        theta += 0.75f; // 调整零位,TODO: 需要改电机零点
        float _torque = torque.d / 2 / sin(theta) / LEG_LENGTH_1;
        LegMotor1.mit_ctrl(0, 0, 0, 0, torque.q + _torque);
        LegMotor2.mit_ctrl(0, 0, 0, 0, torque.q - _torque);
    }

private:
    DM_Motor& LegMotor1;
    DM_Motor& LegMotor2;
};

class WheelLeg {
public:
    WheelLeg();
    ~WheelLeg();

private:
};

#endif //WHEELLEG_WHEELLEG_H
