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
    const float leg_speed = (LegMotor2.speed - LegMotor1.speed) / 2 * -sin_theta *
                            (LEG_LENGTH_1 + LEG_LENGTH_1 * LEG_LENGTH_1 * cos_theta /
                             sqrt(LEG_LENGTH_2 * LEG_LENGTH_2 - LEG_LENGTH_1 * LEG_LENGTH_1 * sin_theta * sin_theta));
    return {leg_speed, LegMotor1.speed + LegMotor2.speed};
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

void Leg::setPosition(const dqDomain position, const dqDomain torque) {
    auto [length,angle] = getPosition();
    PID_length.SetTarget(position.d);
    PID_angle.SetTarget(position.q);
    setTorque({
        // TODO: PID的微分项,应从角度差分改成读电机转速做反馈
        torque.d + PID_length.calc(length),
        torque.q + PID_angle.calc(angle)
    });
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

PID pitch_pid{
    PID::PID_type::position_type,
    1.0f, 0.1f, 4.0f,
    10, -10,
    std::numbers::pi_v<float> / 4, -std::numbers::pi_v<float> / 4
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
    this->target_leg_length = min_leg_length + (max_leg_length - min_leg_length) * target_leg_length;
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
    static float previous_theta = 0.0f;
    theta = pitch + (left_leg.getPosition().q + right_leg.getPosition().q) / 2;    // unit: rad, 与垂直方向的夹角, 前倾为正
    speed = (right_wheel.speed - left_wheel.speed) / 2 / 15.8f * 0.0575f;          // unit: m/s, 15.8为减速比,0.0575为轮子半径
    displacement = std::clamp(displacement + speed / ctrl_frequency, -0.5f, 0.5f); // unit: m, 底盘位移, 前方为正
    omega = (theta - previous_theta) * ctrl_frequency;                             // unit: rad/s, 角速度
    previous_theta = theta;

    // 判断是否离地
    static uint8_t count = 0;
    auto [force_l,torque_l] = left_leg.getTorque();
    auto [force_r,torque_r] = right_leg.getTorque();
    // TODO: 左右腿解算支持力用的角度应该分别计算
    // TODO: 目前左右腿q轴角度相反的情况下, 此处的sin应该也要取反, 车况不好, 先不改
    if (status == STANDING &&
        force_l * cos(theta) - torque_l * sin(theta) / left_leg.getPosition().d < 0.2f * weight * 10 / 2 &&
        force_r * cos(theta) - torque_r * sin(theta) / right_leg.getPosition().d < 0.2f * weight * 10 / 2
    ) {
        count++;
        if (count > 10) {
            status = FLOATING;
            count = 0;
        }
    } else if (status == FLOATING &&
               force_l * cos(theta) - torque_l * sin(theta) / left_leg.getPosition().d > 0.6f * weight * 10 / 2 &&
               force_r * cos(theta) - torque_r * sin(theta) / right_leg.getPosition().d > 0.6f * weight * 10 / 2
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
        case STAND_UP:
            ctrl_isr_stand_up();
            break;
        case STANDING:
            ctrl_isr_standing();
            break;
        case FLOATING:
            displacement = 0;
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

// 起立模式
void WheelLeg::ctrl_isr_stand_up() {
    left_wheel.setTorque(0);
    right_wheel.setTorque(0);
    GM3508::send_message();

    static bool flag = true;
    // 分成500Hz错峰控制
    static float percentage = 0;
    if (percentage < 1) percentage += 0.01f;
    if (flag) {
        auto [length,angle] = left_leg.getPosition();
        static auto begin_length = length;
        left_leg.setPosition({begin_length + percentage * (max_leg_length - begin_length), angle});
    } else {
        auto [length,angle] = right_leg.getPosition();
        static auto begin_length = length;
        right_leg.setPosition({begin_length + percentage * (max_leg_length - begin_length), angle});
    }
    flag = !flag;
}

// 站立模式
void WheelLeg::ctrl_isr_standing() {
    /** 1.轮子控制 **/
    static float yaw_target = 0;
    constexpr float K[4]{0.0911f, 0.1821f, 0.7f, 0.09f};
    constexpr float balance_angle = 0.1f;

    yaw_target = wrap(yaw_target - target_yaw_speed, -std::numbers::pi_v<float>, std::numbers::pi_v<float>);

    const float torque =
        -(K[0] * displacement + K[1] * (speed - target_speed) + K[2] * (theta - balance_angle) + K[3] * omega);
    const float yaw_torque = yaw_pid.calc(wrap(yaw - yaw_target, -std::numbers::pi_v<float>,
                                               std::numbers::pi_v<float>));
    left_wheel.setTorque(torque + yaw_torque);
    right_wheel.setTorque(-torque + yaw_torque);
    GM3508::send_message();

    /** 2.腿部控制 **/
    static bool flag = true;
    static float leg_angle_diff = 0;
    static float leg_angle = 0;
    // 分成500Hz错峰控制
    if (flag) {
        // roll轴平衡
        leg_angle_diff = roll_pid.calc(roll);
        // pitch轴平衡
        leg_angle = pitch_pid.calc(pitch);
    }
    if (flag) {
        auto [length,angle] = left_leg.getPosition();
        left_leg.setPosition(
            {std::clamp(target_leg_length - leg_angle_diff, min_leg_length, max_leg_length), -leg_angle},
            {0.8f * weight * 10 / 2 * cos(pitch + angle), -0.8f * weight * 10 / 2 * sin(pitch + angle) * length}
        );
    } else {
        auto [length,angle] = right_leg.getPosition();
        right_leg.setPosition(
            {std::clamp(target_leg_length + leg_angle_diff, min_leg_length, max_leg_length), -leg_angle},
            {0.8f * weight * 10 / 2 * cos(pitch + angle), -0.8f * weight * 10 / 2 * sin(pitch + angle) * length}
        );
    }
    flag = !flag;
}

// 离地
void WheelLeg::ctrl_isr_floating() {
    /** 1.轮子控制 **/
    left_wheel.setTorque(0);
    right_wheel.setTorque(0);
    GM3508::send_message();

    /** 2.腿部控制 **/
    static bool flag = true;
    static float leg_angle_diff = 0;
    // 分成500Hz错峰控制
    if (flag) {
        // roll轴平衡
        leg_angle_diff = roll_pid.calc(roll);
        pitch_pid.set_sum_error(0); // 离地时pitch轴不平衡,将积分误差清零,避免落地时过度补偿
    }
    if (flag) {
        auto [length,angle] = left_leg.getPosition();
        auto [speed,omega] = left_leg.getSpeed();
        left_leg.setPosition(
            {std::clamp(target_leg_length - leg_angle_diff, min_leg_length, max_leg_length), angle},
            {
                0.8f * weight * 10 / 2 * cos(std::clamp(pitch, -0.6f, 0.6f) + angle),
                -0.8f * weight * 10 / 2 * sin(std::clamp(pitch, -0.6f, 0.6f) + angle) * length - 0.75f * omega
            }
        );
    } else {
        auto [length,angle] = right_leg.getPosition();
        auto [speed,omega] = right_leg.getSpeed();
        right_leg.setPosition(
            {std::clamp(target_leg_length + leg_angle_diff, min_leg_length, max_leg_length), angle},
            {
                0.8f * weight * 10 / 2 * cos(std::clamp(pitch, -0.6f, 0.6f) + angle),
                -0.8f * weight * 10 / 2 * sin(std::clamp(pitch, -0.6f, 0.6f) + angle) * length - 0.75f * omega
            }
        );
    }
    flag = !flag;
}
