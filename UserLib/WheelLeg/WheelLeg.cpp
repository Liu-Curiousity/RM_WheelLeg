//
// Created by 26757 on 2026/1/25.
//

#include "WheelLeg.h"

#include "cmsis_os2.h"
// #include "sys_public.h"

static float wrap(float value, const float min = -std::numbers::pi_v<float>,
                  const float max = std::numbers::pi_v<float>) {
    value = std::fmod(value - min, max - min);
    return value < 0 ? value + max : value + min;
}

void Leg::enable() const {
    while (LegMotor1.state != 1) {
        LegMotor1.clear_error();
        osDelay(1);
        LegMotor1.enable();
        osDelay(1);
    }
    while (LegMotor2.state != 1) {
        LegMotor2.clear_error();
        osDelay(1);
        LegMotor2.enable();
        osDelay(1);
    }
}

void Leg::disable() const {
    LegMotor1.disable();
    osDelay(1);
    LegMotor2.disable();
    osDelay(1);
}

dqDomain Leg::DM_angle_fix(float leg_angle_1, float leg_angle_2) {
    if (abs(wrap(leg_angle_1 - leg_angle_2, -std::numbers::pi_v<float> * 2, std::numbers::pi_v<float> * 2))
        > std::numbers::pi_v<float>) {
        // 说明两个关节差了2pi
        leg_angle_1 = wrap(leg_angle_1 + 2 * std::numbers::pi_v<float>, -std::numbers::pi_v<float> * 2,
                           std::numbers::pi_v<float> * 2);
    }
    return {leg_angle_1, leg_angle_2};
}

dqDomain Leg::getPosition() const {
    auto [leg_angle_1,leg_angle_2] = DM_angle_fix(LegMotor1.angle, LegMotor2.angle);
    const float theta = (leg_angle_2 - leg_angle_1) / 2 + offset_angle;
    const float sin_theta = sin(theta);
    const float cos_theta = cos(theta);
    const float leg_length = LEG_LENGTH_1 * cos_theta +
                             sqrt(LEG_LENGTH_2 * LEG_LENGTH_2 - LEG_LENGTH_1 * LEG_LENGTH_1 * sin_theta * sin_theta);
    return {
        leg_length, wrap((leg_angle_1 + leg_angle_2) / 2)
    };
}

dqDomain Leg::getSpeed() const {
    auto [leg_angle_1,leg_angle_2] = DM_angle_fix(LegMotor1.angle, LegMotor2.angle);
    const float theta = (leg_angle_2 - leg_angle_1) / 2 + offset_angle;
    const float sin_theta = sin(theta);
    const float cos_theta = cos(theta);
    const float leg_speed = (LegMotor2.speed - LegMotor1.speed) / 2 * -sin_theta *
                            (LEG_LENGTH_1 + LEG_LENGTH_1 * LEG_LENGTH_1 * cos_theta /
                             sqrt(LEG_LENGTH_2 * LEG_LENGTH_2 - LEG_LENGTH_1 * LEG_LENGTH_1 * sin_theta * sin_theta));
    return {leg_speed, (LegMotor1.speed + LegMotor2.speed) / 2};
}

dqDomain Leg::getTorque() const {
    auto [leg_angle_1,leg_angle_2] = DM_angle_fix(LegMotor1.angle, LegMotor2.angle);
    float theta = (leg_angle_2 - leg_angle_1) / 2 + offset_angle;
    const float leg_speed = (LegMotor1.torque - LegMotor2.torque) / LEG_LENGTH_1 * sin(theta);
    return {leg_speed, LegMotor1.torque + LegMotor2.torque};
}

void Leg::setTorque(const dqDomain torque) const {
    auto [leg_angle_1,leg_angle_2] = DM_angle_fix(LegMotor1.angle, LegMotor2.angle);
    float theta = (leg_angle_2 - leg_angle_1) / 2 + offset_angle;
    const float _torque = torque.d / 2 / sin(theta) * LEG_LENGTH_1;
    LegMotor1.mit_ctrl(0, 0, 0, 0, torque.q / 2 + _torque);
    LegMotor2.mit_ctrl(0, 0, 0, 0, torque.q / 2 - _torque);
}

void Leg::setPosition(dqDomain position, const dqDomain torque, const bool relu) {
    auto [length,angle] = getPosition();
    auto [speed,omega] = getSpeed(); // warning:过零时omega会突变
    PID_length.SetTarget(std::clamp(position.d, min_leg_length, max_leg_length));
    position.q = wrap(position.q);
    if (position.q - angle > std::numbers::pi_v<float>)
        PID_angle.SetTarget(position.q - 2 * std::numbers::pi_v<float>);
    else if (position.q - angle < -std::numbers::pi_v<float>)
        PID_angle.SetTarget(position.q + 2 * std::numbers::pi_v<float>);
    else
        PID_angle.SetTarget(position.q);
    const auto torque_d = PID_length.calc(length, speed);
    setTorque({
        torque.d + (relu ? (torque_d > 0 ? torque_d : 0) : torque_d),
        torque.q + PID_angle.calc(angle, omega) / max_leg_length * length
    });
}

void WheelLeg::enable() {
    left_leg.enable();
    osDelay(5);
    right_leg.enable();
    osDelay(5);
    left_wheel.enable();
    osDelay(5);
    right_wheel.enable();
    osDelay(5);
    enabled = true;
}

void WheelLeg::disable() {
    left_leg.disable();
    osDelay(10);
    right_leg.disable();
    osDelay(10);
    left_wheel.disable();
    osDelay(10);
    right_wheel.disable();
    osDelay(10);
    enabled = false;
}

#include "BMI088.h"
extern BMI088 bmi088;

#include "Kalman.h"
Kalman kalman_speed{0.001f, 1.0f, 0.001f, 0.01f}; // 速度卡尔曼滤波器, 参数根据实际情况调整

void WheelLeg::update_attitude() {
    /** 1.更新theta **/
    float leg_angle = (left_leg.getPosition().q + right_leg.getPosition().q) / 2; // 腿部夹角(相对于车身), [-pi,pi], unit: rad
    if (std::abs(left_leg.getPosition().q - right_leg.getPosition().q) > std::numbers::pi_v<float>)
        leg_angle = wrap(leg_angle + std::numbers::pi_v<float>); // 取劣角
    theta = wrap(pitch + leg_angle);                             // 与垂直方向的夹角, 前倾为正, [-pi,pi], unit: rad

    /** 2.更新omega_yaw **/
    static float previous_yaw = 0.0f;
    const float omega_yaw = wrap(yaw - previous_yaw); // unit:rad/ms
    previous_yaw = yaw;
    if (std::abs(omega_yaw) < std::numbers::pi_v<float> / 10) // 大于18°/ms认为是异常值
        this->omega_yaw = omega_yaw * ctrl_frequency;         // unit: rad/s

    /** 3.更新omega **/
    static float previous_pitch = 0.0f;
    float omega = wrap(pitch - previous_pitch) * ctrl_frequency; // unit:rad/s
    previous_pitch = pitch;
    omega += left_leg.getSpeed().q / 2 + right_leg.getSpeed().q / 2;       // 加上腿部摆动引起的角速度
    if (std::abs(omega) < std::numbers::pi_v<float> * ctrl_frequency / 10) // 大于18°/ms认为是异常值
        this->omega = omega;                                               // unit: rad/s, 角速度

    /** 4.更新speed和displacement **/
    // 卡尔曼滤波后的速度, 15.8为减速比,0.0575为轮子半径, unit: m/s
    speed = kalman_speed.calc((right_wheel.speed - left_wheel.speed) / 2 / 15.8f * 0.0575f,
                              bmi088.accel[1] * cos(pitch) + bmi088.accel[2] * sin(pitch)
                              + this->omega_yaw * this->omega_yaw * 0.2f);
    displacement = std::clamp(displacement + speed / ctrl_frequency, -0.04f, 0.04f); // 底盘位移, 前方为正, unit: m
}

#include "PID/PID.h"

constexpr float ctrl_frequency = 1000.0f; // 控制频率

PID yaw_pid{
    PID::PID_type::position_type,
    0.05f, 0.2f, 0.0002f, 1 / ctrl_frequency,
    0.05, -0.05,
    0.5f, -0.5f
};

PID yaw_angle_pid{
    PID::PID_type::position_type,
    -3.0f, 0, 0, 1 / ctrl_frequency,
    0.05, -0.05,
    6, -6
};

PID pitch_pid{
    PID::PID_type::position_type,
    1.0f, 50.0f, 0.008f, 1 / ctrl_frequency,
    0.02, -0.02,
    std::numbers::pi_v<float> / 6, -std::numbers::pi_v<float> / 5
};

PID roll_pid{
    PID::PID_type::position_type,
    0.9f, 0.1f, 0.0f, 1 / ctrl_frequency,
    0.16f, -0.16f,
    Leg::max_leg_length - Leg::min_leg_length,
    Leg::min_leg_length - Leg::max_leg_length
};

static enum StandUpPhase {
    INIT,         // 初始化
    EXTEND_LEG,   // 伸腿
    ADJUST_ANGLE, // 调整角度
    RETRACT_LEG,  // 收腿
    STAND,        // 起立
} stand_up_phase{INIT};

void WheelLeg::set_status(const Status status) {
    this->status = status;
    switch (status) {
        case DISABLE:
            break;
        case SHUTDOWN:
            break;
        case STAND_UP:
            stand_up_phase = INIT;
            break;
        case STANDING:
            displacement = 0;  // 站立时重置位移, 避免离地时过度补偿
            pitch_pid.reset(); // 离地时pitch轴不平衡,将积分误差清零,避免落地时过度补偿
            roll_pid.reset();  // 同上
            break;
        case FLOATING:
            break;
        case UP_STEP:
            break;
        default:
            this->status = DISABLE;
            break;
    }
}

void WheelLeg::ctrl(float target_speed, float target_yaw_speed, float gimbal_yaw_angle,
                    float target_leg_length, float target_pitch_angle) {
    this->target_speed = target_speed;
    this->target_yaw_speed = target_yaw_speed;
    this->gimbal_yaw_angle = gimbal_yaw_angle;
    this->target_leg_length = Leg::min_leg_length + (Leg::max_leg_length - Leg::min_leg_length) * target_leg_length;
    // TODO: 与腿长关联
    this->target_pitch_angle = std::clamp(target_pitch_angle, -0.2f, 0.2f);
}

void WheelLeg::ctrl_isr(const float yaw, const float roll, const float pitch) {
    if (!enabled) return; // 未使能，不控制

    this->yaw = yaw;
    this->roll = roll;
    this->pitch = pitch;
    update_attitude();

    auto is_leg_floating = [*this](const Leg& leg) {
        const auto [force_l,torque_l] = leg.getTorque();
        const auto leg_length = leg.getPosition().d;
        // TODO: 应单独计算每条腿的角度
        const float F_N = force_l * cos(theta) - torque_l * sin(theta) / leg_length; // 支持力
        float threshold = 0;
        if (status == STANDING) threshold = leg_length > Leg::max_leg_length - 0.01f ? 0.4f : 0.2f;
        else if (status == FLOATING) threshold = leg_length > Leg::max_leg_length - 0.01f ? 0.65f : 0.6f;
        else return false;
        if (F_N < threshold * weight * 10 / 2) return true;
        else return false;
    };

    auto torque_step = [*this](const Leg& leg) {
        constexpr float g = 9.8f;                   // 重力加速度, 单位m/s^2
        constexpr float K_g = 1.0f;                 // 重力补偿系数, 1.0f是经验值, 可以根据实际情况调整
        constexpr float F_g = K_g * weight * g / 2; // 每条腿分担的重力, 单位N
        auto [length,angle] = leg.getPosition();
        return left_leg.getTorque().q + F_g * sin(this->pitch + angle) * length;
    };

    // 判断上台阶
    static uint8_t count_ = 0;
    if (status == STANDING && abs(omega_yaw) < 1.0f &&
        (left_leg.getPosition().d + right_leg.getPosition().d) / 2 >= Leg::max_leg_length - 0.04f &&
        torque_step(left_leg) > 26 && torque_step(right_leg) > 26) {
        count_++;
        if (count_ > 10) {
            set_status(UP_STEP);
            count_ = 0;
        }
    } else count_ = 0;

    // 判断翻到
    static uint8_t count__ = 0;
    if (status != STAND_UP && abs(theta) > std::numbers::pi_v<float> / 4) {
        count__++;
    }
    if (count__ > 20) {
        set_status(SHUTDOWN);
        count__ = 0;
    } else count__ = 0;

    // 判断是否离地
    static uint8_t count = 0;
    if (status == STANDING && is_leg_floating(left_leg) && is_leg_floating(right_leg)) {
        count++;
        if (count > 10) {
            set_status(FLOATING);
            count = 0;
        }
    } else if (status == FLOATING && !is_leg_floating(left_leg) && !is_leg_floating(right_leg)) {
        count++;
        if (count > 10) {
            set_status(STANDING);
            count = 0;
        }
    } else count = 0;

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
            ctrl_isr_floating();
            break;
        case UP_STEP:
            ctrl_isr_up_step();
            break;
        default:
            set_status(DISABLE);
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

    constexpr float LEG_EXTEND_SPEED = 0.0003f;                                    // 伸腿速度,单位m/Hz,即1kHz下0.3m/s
    constexpr float LEG_RETRACT_SPEED = 0.0007f;                                   // 伸腿速度,单位m/Hz,即1kHz下0.7m/s
    constexpr float LEG_ADJUST_ANGLE_SPEED = 2 * std::numbers::pi_v<float> / 3000; // 调整角度速度,单位rad/Hz,即1kHz下20rpm
    constexpr float LEG_ADJUST_ANGLE = 1.4f;                                       // 自起角度
    constexpr float LEG_STAND_ANGLE = 0.4f;                                        // 自起角度

    // 500Hz频率控制
    static float length_l, angle_l;
    static float length_r, angle_r;
    static float leg_speed_l, leg_speed_r;
    static bool upside_down; // false: 自起, true: 翻到自起
    static uint16_t count = 0;

    auto adjust_leg = [](float& current, const float target, const float speed) {
        if ((speed > 0 && current < target) || (speed < 0 && current > target)) {
            current += speed;
            return false;
        }
        return true;
    };

    if (stand_up_phase == INIT) {
        length_l = left_leg.getPosition().d;
        angle_l = left_leg.getPosition().q;
        length_r = right_leg.getPosition().d;
        angle_r = right_leg.getPosition().q;
        upside_down = abs(pitch) > std::numbers::pi_v<float> / 2;
        count = 0;
        stand_up_phase = EXTEND_LEG;
    } else if (stand_up_phase == EXTEND_LEG) {
        bool flag_l, flag_r;
        if (upside_down) {
            flag_l = adjust_leg(length_l, Leg::max_leg_length, LEG_EXTEND_SPEED);
            flag_r = adjust_leg(length_r, Leg::max_leg_length, LEG_EXTEND_SPEED);
        } else {
            flag_l = adjust_leg(length_l, Leg::min_leg_length, -LEG_EXTEND_SPEED);
            flag_r = adjust_leg(length_r, Leg::min_leg_length, -LEG_EXTEND_SPEED);
        }
        if (flag_l && flag_r) {
            if (upside_down) {
                angle_l += 2 * std::numbers::pi_v<float>;
                angle_r += 2 * std::numbers::pi_v<float>;
            } else {
                if (angle_l < 0) angle_l += 2 * std::numbers::pi_v<float>;
                if (angle_r < 0) angle_r += 2 * std::numbers::pi_v<float>;
            }
            const auto distance_l = wrap(angle_l - LEG_ADJUST_ANGLE, 0, 2 * std::numbers::pi_v<float>);
            const auto distance_r = wrap(angle_r - LEG_ADJUST_ANGLE, 0, 2 * std::numbers::pi_v<float>);
            float move_time = std::max(distance_l, distance_r) / LEG_ADJUST_ANGLE_SPEED; // 单位ms
            if (!upside_down) move_time /= 1.7f;
            leg_speed_l = distance_l / move_time;
            leg_speed_r = distance_r / move_time;
            stand_up_phase = ADJUST_ANGLE;
        }
    } else if (stand_up_phase == ADJUST_ANGLE) {
        const auto flag_l = adjust_leg(angle_l, LEG_ADJUST_ANGLE, -leg_speed_l);
        const auto flag_r = adjust_leg(angle_r, LEG_ADJUST_ANGLE, -leg_speed_r);
        if (flag_l && flag_r) {
            stand_up_phase = RETRACT_LEG;
        }
    } else if (stand_up_phase == RETRACT_LEG) {
        auto flag_angle_l = adjust_leg(angle_l, LEG_STAND_ANGLE, -LEG_ADJUST_ANGLE_SPEED);
        auto flag_angle_r = adjust_leg(angle_r, LEG_STAND_ANGLE, -LEG_ADJUST_ANGLE_SPEED);
        auto flag_length_l = adjust_leg(length_l, Leg::min_leg_length, -LEG_RETRACT_SPEED);
        auto flag_length_r = adjust_leg(length_r, Leg::min_leg_length, -LEG_RETRACT_SPEED);
        if (flag_length_l && flag_length_r && flag_angle_l && flag_angle_r) { count++; } else { count = 0; }
        if (count == 20) {
            stand_up_phase = STAND;
            displacement = 0;  // 站立时重置位移, 避免离地时过度补偿
            pitch_pid.reset(); // 离地时pitch轴不平衡,将积分误差清零,避免落地时过度补偿
            roll_pid.reset();  // 同上
        }
    } else if (stand_up_phase == STAND) {
        const float balance_angle = balance_angle_l + (target_leg_length - Leg::min_leg_length) /
                                    (Leg::max_leg_length - Leg::min_leg_length) * (balance_angle_h - balance_angle_l);
        if (std::abs(theta - balance_angle) < 0.12f && std::abs(omega) < 0.55f && std::abs(speed) < 0.4f) {
            count++;
        } else {
            count = 0;
        }
        // 站立100ms后,如果姿态稳定,则切换到STANDING状态
        if (count > 100) {
            set_status(STANDING);
        }

        target_pitch_angle = pitch; // 即禁用pitch稳定
        ctrl_isr_standing();
        return;
    }

    static bool flag = true;
    if (flag) left_leg.setPosition({length_l, angle_l});
    else right_leg.setPosition({length_r, angle_r});
    flag = !flag;
}

// 站立模式
void WheelLeg::ctrl_isr_standing() {
    /** 1.轮子控制 **/
    if (gyroscope_mode) {
        yaw_pid.SetTarget(gyroscope_speed);
    } else {
        yaw_pid.SetTarget(yaw_angle_pid.calc(gimbal_yaw_angle) + target_yaw_speed);
    }
    float yaw_torque = yaw_pid.calc(omega_yaw);

    const float balance_angle = balance_angle_l + (target_leg_length - Leg::min_leg_length) /
                                (Leg::max_leg_length - Leg::min_leg_length) * (balance_angle_h - balance_angle_l);
    // TODO: 移动方向需要补偿
    float target_speed = gyroscope_mode ? this->target_speed * cos(gimbal_yaw_angle) : this->target_speed;
    const float torque =
        -(K[0] * displacement + K[1] * (speed - target_speed) + K[2] * (theta - balance_angle) + K[3] * omega);
    left_wheel.setTorque(torque + yaw_torque);
    right_wheel.setTorque(-torque + yaw_torque);
    GM3508::send_message();

    /** 2.腿部控制 **/
    // 带重力补偿前馈的腿部位置控制
    auto leg_control = [*this](Leg& leg, const dqDomain target_position, const dqDomain torque_ = {0, 0}) {
        constexpr float g = 9.8f;                   // 重力加速度, 单位m/s^2
        constexpr float K_g = 1.0f;                 // 重力补偿系数, 1.0f是经验值, 可以根据实际情况调整
        constexpr float F_g = K_g * weight * g / 2; // 每条腿分担的重力, 单位N
        auto [length,angle] = leg.getPosition();
        leg.setPosition(
            target_position,
            {torque_.d + F_g * cos(pitch + angle), torque_.q - F_g * sin(pitch + angle) * length}
        );
    };

    pitch_pid.SetTarget(target_pitch_angle);
    const float leg_length_diff = roll_pid.calc(roll); // roll轴平衡
    const float leg_angle = pitch_pid.calc(pitch);     // pitch轴平衡

    // 分成500Hz错峰控制
    static bool flag = true;
    if (flag) leg_control(left_leg, {target_leg_length - leg_length_diff, -leg_angle});
    else leg_control(right_leg, {target_leg_length + leg_length_diff, -leg_angle});
    flag = !flag;
}

// 离地
void WheelLeg::ctrl_isr_floating() {
    /** 1.轮子控制 **/
    left_wheel.setTorque(0);
    right_wheel.setTorque(0);
    GM3508::send_message();

    /** 2.腿部控制 **/
    // 带重力补偿前馈的腿部位置控制
    auto leg_control = [*this](Leg& leg, const float target_length) {
        constexpr float g = 9.8f;   // 重力加速度, 单位m/s^2
        constexpr float K_g = 0.1f; // 重力补偿系数, 0.8f是经验值, 可以根据实际情况调整
        auto [length,angle] = leg.getPosition();
        auto [speed,omega] = leg.getSpeed();
        // 每条腿分担的重力, 单位N
        const float F_g = weight * g / 2 *
                          (K_g + (1 - K_g) * (Leg::max_leg_length - length) /
                           (Leg::max_leg_length - Leg::min_leg_length));
        leg.setPosition(
            {target_length, angle},
            {
                F_g * cos(std::clamp(pitch, -0.6f, 0.6f) + angle),
                -F_g * sin(std::clamp(pitch, -0.6f, 0.6f) + angle) * length - 1.5f * omega
            },
            true
        );
    };

    // 分成500Hz错峰控制
    static bool flag = true;
    if (flag) leg_control(left_leg, target_leg_length);
    else leg_control(right_leg, target_leg_length);
    flag = !flag;
}

void WheelLeg::ctrl_isr_up_step() {
    static uint32_t count = 0;
    static float length = 0, angle = 0;
    constexpr uint16_t total_tick = 1000;

    left_wheel.setTorque(PID_wheel_speed_l.calc(left_wheel.speed));
    right_wheel.setTorque(PID_wheel_speed_r.calc(right_wheel.speed));
    GM3508::send_message();

    count++;
    if (count < total_tick * 0.1f) {
        length = Leg::max_leg_length;
        angle = 0.6f + 0.65f * count / (total_tick / 10); // 0.6->1.25
    } else if (count < total_tick * 0.5f) {
        length = Leg::max_leg_length - (Leg::max_leg_length - Leg::min_leg_length) *
                 (count - total_tick * 0.1f) / (total_tick * 0.4f);
        if (count > total_tick * 0.3)
            angle = 1.25f - 0.85f * (count - total_tick * 0.3f) / (total_tick * 0.2f); // 1.25->0.4 // 0.9刚好触地
    } else if (count < total_tick / 2 + 5) {
        displacement = 0;  // 站立时重置位移, 避免离地时过度补偿
        pitch_pid.reset(); // 离地时pitch轴不平衡,将积分误差清零,避免落地时过度补偿
        roll_pid.reset();  // 同上
    } else if (count < total_tick) {
        target_pitch_angle = pitch; // 即禁用pitch稳定
        target_leg_length = Leg::min_leg_length;
        ctrl_isr_standing();
        return;
    } else {
        count = 0;
        set_status(STANDING);
    }

    static bool flag = true;
    if (flag) left_leg.setPosition({length, angle});
    else right_leg.setPosition({length, angle});
    flag = !flag;
}
