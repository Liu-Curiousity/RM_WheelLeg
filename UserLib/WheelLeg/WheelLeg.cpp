//
// Created by 26757 on 2026/1/25.
//

#include "WheelLeg.h"

float WheelLeg::wrap(float value, const float min, const float max) {
    value = std::fmod(value - min, max - min);
    return value < 0 ? value + max : value + min;
}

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
    const float leg_length = LEG_LENGTH_1 * cos_theta +
                             sqrt(LEG_LENGTH_2 * LEG_LENGTH_2 - LEG_LENGTH_1 * LEG_LENGTH_1 * sin_theta * sin_theta);
    return {leg_length, (LegMotor1.angle + LegMotor2.angle) / 2};
}

dqDomain Leg::getSpeed() const {
    float theta = (LegMotor2.angle - LegMotor1.angle) / 2;
    theta += 0.75f; // 腿伸直后(电机0rad),两大臂夹角,单位rad
    const float sin_theta = sin(theta);
    const float cos_theta = cos(theta);
    const float leg_speed = (LegMotor1.speed - LegMotor2.speed) / 2 * -sin_theta *
                            (LEG_LENGTH_1 + LEG_LENGTH_1 * LEG_LENGTH_1 * cos_theta /
                             sqrt(LEG_LENGTH_2 * LEG_LENGTH_2 - LEG_LENGTH_1 * LEG_LENGTH_1 * sin_theta * sin_theta));
    return {leg_speed, (LegMotor1.speed + LegMotor2.speed) / 2};
}

dqDomain Leg::getTorque() const {
    float theta = (LegMotor2.angle - LegMotor1.angle) / 2;
    theta += 0.75f; // 腿伸直后(电机0rad),两大臂夹角,单位rad
    const float leg_speed = (LegMotor1.torque - LegMotor2.torque) / LEG_LENGTH_1 * sin(theta);
    return {leg_speed, LegMotor1.torque + LegMotor2.torque};
}

void Leg::setTorque(const dqDomain torque) const {
    float theta = (LegMotor1.angle - LegMotor2.angle) / 2;
    theta += 0.75f; // 腿伸直后(电机0rad),两大臂夹角,单位rad
    const float _torque = torque.d / 2 / sin(theta) * LEG_LENGTH_1;
    LegMotor1.mit_ctrl(0, 0, 0, 0, torque.q / 2 + _torque);
    LegMotor2.mit_ctrl(0, 0, 0, 0, torque.q / 2 - _torque);
}

void WheelLeg::enable() {
    left_leg.enable();
    right_leg.enable();
    left_wheel.enable();
    right_wheel.enable();
    enabled = true;
}

void WheelLeg::disable() {
    left_leg.disable();
    right_leg.disable();
    left_wheel.disable();
    right_wheel.disable();
    enabled = false;
}

#include "PID/PID.h"

PID yaw_pid{
    PID::PID_type::position_type,
    0.2f, 0.0f, 18.0f,
    1000, -1000,
    0.3f, -0.3f
};

PID leg_position_pidL{
    PID::PID_type::position_type,
    140.0, 0.0f, 4000.0f,
    20.0f, -20.0f,
    60.0f, -60.0f
};
PID leg_position_pidR{
    PID::PID_type::position_type,
    140.0, 0.0f, 4000.0f,
    20.0f, -20.0f,
    60.0f, -60.0f
};

PID pitch_pid{
    PID::PID_type::position_type,
    1.0f, 0.1f, 4.0f,
    10, -10,
    std::numbers::pi_v<float> / 4, -std::numbers::pi_v<float> / 4
};

PID height_pidL{
    PID::PID_type::position_type,
    1300.0f, 0.0f, 38000.0f,
    0.05f, -0.05f,
    130.0f, -130.0f
};

PID height_pidR{
    PID::PID_type::position_type,
    1300.0f, 0.0f, 38000.0f,
    0.05f, -0.05f,
    130.0f, -130.0f
};

PID roll_pid{
    PID::PID_type::position_type,
    0.25f, 0.001f, 0.0f,
    10, -10,
    0.1f, -0.1f
};

/**
 * @brief 控制轮腿系统
 * @param target_speed 目标速度，单位m/s
 * @param target_yaw_speed 目标yaw速度，单位rad/s
 * @param target_leg_length 目标腿长，范围0~1
 */
void WheelLeg::ctrl(float target_speed, float target_yaw_speed, float target_leg_length) {
    this->target_speed = target_speed;
    this->target_yaw_speed = target_yaw_speed;
    this->target_leg_length = target_leg_length;
}

/**
 * @brief 控制轮腿系统,在定时器中断中调用
 * @param yaw yaw轴弧度，单位：rad
 * @param roll roll轴弧度，单位：rad
 * @param pitch pitch轴弧度，单位：rad
 */
void WheelLeg::ctrl_isr(const float yaw, const float roll, const float pitch) {
    if (!enabled) return; // 未使能，不控制

    this->yaw = yaw;
    this->roll = roll;
    this->pitch = pitch;

    // 更新状态
    theta = pitch + (left_leg.getPosition().q - right_leg.getPosition().q) / 2;    // unit: rad, 与垂直方向的夹角, 前倾为正
    speed = (right_wheel.speed - left_wheel.speed) / 2 / 15.8f * 0.0575f;          // unit: m/s, 15.8为减速比,0.0575为轮子半径
    displacement = std::clamp(displacement + speed / ctrl_frequency, -0.5f, 0.5f); // unit: m, 底盘位移, 前方为正

    // 判断是否离地
    static uint8_t count = 0;
    auto [force_l,torque_l] = left_leg.getTorque();
    auto [force_r,torque_r] = right_leg.getTorque();
    if (status == STANDING &&
        force_l * cos(theta) + torque_l * sin(theta) < 0.2f * weight * 10 / 2 &&
        force_r * cos(theta) + torque_r * sin(theta) < 0.2f * weight * 10 / 2
    ) {
        count++;
        if (count > 10) {
            status = FLOATING;
            count = 0;
        }
    } else if (status == FLOATING &&
               force_l * cos(theta) + torque_l * sin(theta) > 0.7f * weight * 10 / 2 &&
               force_r * cos(theta) + torque_r * sin(theta) > 0.7f * weight * 10 / 2
    ) {
        count++;
        if (count > 10) {
            status = STANDING;
            count = 0;
        }
    }

    switch (status) {
        case DISABLE:
            ctrl_isr_disable();
            break;
        case SHUTDOWN:
            ctrl_isr_shutdown();
            break;
        case STANDING:
            ctrl_isr_nomal();
            break;
        case FLOATING:
            ctrl_isr_floating();
            break;
        default:
            status = DISABLE;
            break;
    }
}

// 所有电机给0力矩
void WheelLeg::ctrl_isr_disable() const {
    left_leg.setTorque({0, 0});
    right_leg.setTorque({0, 0});
    left_wheel.setTorque(0);
    right_wheel.setTorque(0);
    GM3508::send_message();
}

// 关节电机给0力矩，轮毂电机刹车
void WheelLeg::ctrl_isr_shutdown() {
    left_leg.setTorque({0, 0});
    right_leg.setTorque({0, 0});
    left_wheel.setTorque(PID_wheel_speed_l.calc(left_wheel.speed));
    right_wheel.setTorque(PID_wheel_speed_r.calc(right_wheel.speed));
    GM3508::send_message();
}

// 正常模式
void WheelLeg::ctrl_isr_nomal() {
    /** 1.轮子控制 **/
    static float yaw_target = 0;
    constexpr float K[4]{0.0911f, 0.1821f, 0.7f, 0.09f};
    constexpr float balance_angle = 0.1f;

    static float last_theta = 0.0f;
    static float dtheta = 0.0f;

    yaw_target = wrap(yaw_target - target_yaw_speed, -std::numbers::pi_v<float>, std::numbers::pi_v<float>);
    dtheta = (theta - last_theta) * ctrl_frequency; // unit: rad/s, 倾角变化率
    last_theta = theta;

    const float torque =
        -(K[0] * displacement + K[1] * (speed - target_speed) + K[2] * (theta - balance_angle) + K[3] * dtheta);
    const float yaw_torque = yaw_pid.calc(wrap(yaw - yaw_target, -std::numbers::pi_v<float>,
                                               std::numbers::pi_v<float>));
    left_wheel.setTorque(torque + yaw_torque);
    right_wheel.setTorque(-torque + yaw_torque);
    GM3508::send_message();

    /** 2.腿部控制 **/
    static bool flag = true;
    // 分成500Hz错峰控制
    if (flag) {
        // roll轴平衡
        const auto leg_angle_diff = roll_pid.calc(roll);
        height_pidL.SetTarget(std::clamp(
            min_leg_length + (max_leg_length - min_leg_length) * target_leg_length - leg_angle_diff,
            min_leg_length, max_leg_length));
        height_pidR.SetTarget(std::clamp(
            min_leg_length + (max_leg_length - min_leg_length) * target_leg_length + leg_angle_diff,
            min_leg_length, max_leg_length));
        // pitch轴平衡
        auto leg_angle = pitch_pid.calc(pitch);
        leg_position_pidL.SetTarget(-leg_angle);
        leg_position_pidR.SetTarget(leg_angle);
    }
    if (flag) {
        auto [length,angle] = left_leg.getPosition();
        left_leg.setTorque({
            // TODO: PID的微分项,应从角度差分改成读电机转速做反馈
            0.8f * weight * 10 / 2 * cos(pitch + angle) + height_pidL.calc(length),
            -0.8f * weight * 10 / 2 * sin(pitch + angle) * length + leg_position_pidL.calc(angle)
        });
        // left_leg.setTorque({weight * 10 / 2 + height_pidL.calc(length), leg_position_pidL.calc(angle)});
    } else {
        auto [length,angle] = right_leg.getPosition();
        right_leg.setTorque({
            // TODO: PID的微分项,应从角度差分改成读电机转速做反馈
            0.8f * weight * 10 / 2 * cos(pitch - angle) + height_pidR.calc(length),
            0.8f * weight * 10 / 2 * sin(pitch - angle) * length + leg_position_pidR.calc(angle)
        });
        // right_leg.setTorque({weight * 10 / 2 + height_pidR.calc(length), leg_position_pidR.calc(angle)});
    }
    flag = !flag;
}

// 离地
void WheelLeg::ctrl_isr_floating() {
    /** 1.轮子控制 **/
    displacement = 0;
    left_wheel.setTorque(0);
    right_wheel.setTorque(0);
    GM3508::send_message();

    /** 2.腿部控制 **/
    static bool flag = true;
    // 分成500Hz错峰控制
    if (flag) {
        // roll轴平衡
        const auto leg_angle_diff = roll_pid.calc(roll);
        height_pidL.SetTarget(std::clamp(
            min_leg_length + (max_leg_length - min_leg_length) * target_leg_length - leg_angle_diff,
            min_leg_length, max_leg_length));
        height_pidR.SetTarget(std::clamp(
            min_leg_length + (max_leg_length - min_leg_length) * target_leg_length + leg_angle_diff,
            min_leg_length, max_leg_length));
        pitch_pid.set_sum_error(0); // 离地时pitch轴不平衡,将积分误差清零,避免落地时过度补偿
    }
    if (flag) {
        auto [length,angle] = left_leg.getPosition();
        auto [speed,theta] = left_leg.getSpeed();
        left_leg.setTorque({
            0.8f * weight * 10 / 2 * cos(std::clamp(pitch, -0.6f, 0.6f) + angle) + height_pidL.calc(length),
            -0.8f * weight * 10 / 2 * sin(std::clamp(pitch, -0.6f, 0.6f) + angle) * length - 1.5f * theta
        });
    } else {
        auto [length,angle] = right_leg.getPosition();
        auto [speed,theta] = right_leg.getSpeed();
        right_leg.setTorque({
            0.8f * weight * 10 / 2 * cos(std::clamp(pitch, -0.6f, 0.6f) - angle) + height_pidR.calc(length),
            0.8f * weight * 10 / 2 * sin(std::clamp(pitch, -0.6f, 0.6f) - angle) * length - 1.5f * theta
        });
    }
    flag = !flag;
}
