//
// Created by 26757 on 2026/1/25.
//

#include "WheelLeg.h"

void Leg::enable() const {
    LegMotor1.enable();
    LegMotor2.enable();
}

void Leg::disable() const {
    LegMotor1.disable();
    LegMotor2.disable();
}

dqDomain Leg::getPosition() const {
    float theta = (LegMotor2.angle - LegMotor1.angle) / 2;
    theta += 0.75f; // 腿伸直后(电机0rad),两大臂夹角,单位rad
    const float sin_theta = sin(theta);
    const float cos_theta = cos(theta);
    const float leg_length = LEG_LENGTH_1 * cos_theta + sqrt(
                                 LEG_LENGTH_2 * LEG_LENGTH_2 - LEG_LENGTH_1 * LEG_LENGTH_1 * sin_theta * sin_theta);
    return {leg_length, LegMotor1.angle + LegMotor2.angle};
}

dqDomain Leg::getSpeed() const {
    float theta = (LegMotor2.angle - LegMotor1.angle) / 2;
    theta += 0.75f; // 腿伸直后(电机0rad),两大臂夹角,单位rad
    const float sin_theta = sin(theta);
    const float cos_theta = cos(theta);
    const float leg_speed = (LegMotor1.speed - LegMotor2.speed) / 2 * -sin_theta *
                            (LEG_LENGTH_1 + LEG_LENGTH_1 * LEG_LENGTH_1 * cos_theta /
                             sqrt(LEG_LENGTH_2 * LEG_LENGTH_2 - LEG_LENGTH_1 * LEG_LENGTH_1 * sin_theta * sin_theta));
    return {leg_speed, LegMotor1.speed + LegMotor2.speed};
}

void Leg::setTorque(const dqDomain torque) const {
    float theta = (LegMotor1.angle - LegMotor2.angle) / 2;
    theta += 0.75f; // 腿伸直后(电机0rad),两大臂夹角,单位rad
    const float _torque = torque.d / 2 / sin(theta) * LEG_LENGTH_1;
    LegMotor1.mit_ctrl(0, 0, 0, 0, torque.q + _torque);
    LegMotor2.mit_ctrl(0, 0, 0, 0, torque.q - _torque);
}

void WheelLeg::enable() {
    left_leg.enable();
    right_leg.enable();
    left_wheel.enable();
    right_wheel.enable();
}

void WheelLeg::disable() {
    left_leg.disable();
    right_leg.disable();
    left_wheel.disable();
    right_wheel.disable();
}

