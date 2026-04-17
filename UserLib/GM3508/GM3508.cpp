//
// Created by 26757 on 2025/12/30.
//

#include "GM3508.h"
#include <cmath>

void GM3508::enable() {
    enabled = true;
}

void GM3508::disable() {
    enabled = false;
}

void GM3508::update(const uint8_t *rx_data) {
    // Expecting exactly 8 bytes: DATA[0]..DATA[7]
    // DATA[0]: angle high 8 bits
    // DATA[1]: angle low 8 bits
    // DATA[2]: speed high 8 bits
    // DATA[3]: speed low 8 bits
    // DATA[4]: actual torque current high 8 bits
    // DATA[5]: actual torque current low 8 bits
    // DATA[6]: motor temperature (°C)
    // DATA[7]: reserved / null

    if (!rx_data) return;

    // Assemble big-endian 16-bit words
    uint16_t angle_u = (static_cast<uint16_t>(rx_data[0]) << 8) | static_cast<uint16_t>(rx_data[1]);
    uint16_t speed_u = (static_cast<uint16_t>(rx_data[2]) << 8) | static_cast<uint16_t>(rx_data[3]);
    uint16_t current_u = (static_cast<uint16_t>(rx_data[4]) << 8) | static_cast<uint16_t>(rx_data[5]);
    uint8_t temperature = rx_data[6];
    (void)temperature; // temperature not stored in this class; kept for reference

    // Convert angle: device range 0..8191 => 0..360 degrees => 0..2*pi radians
    // Use 8191 as the maximum value per the device doc (0..8191 inclusive)
    constexpr float PI = 3.14159265358979323846f;
    angle = (static_cast<float>(angle_u) * 2.0f * PI) / 8191.0f;

    // Convert speed: signed int16 in RPM -> rad/s
    int16_t speed_s = static_cast<int16_t>(speed_u);
    speed = static_cast<float>(speed_s) * 2.0f * PI / 60.0f;

    // Convert current: signed int16. The CAN field is "actual torque current" (raw units from motor controller).
    // There is no motor torque constant defined here, so we store a scaled value as a placeholder.
    // By convention we convert raw to amps assuming the raw value is in milliamps (this may need to be adjusted
    // depending on the motor firmware). If you want torque (N·m), multiply by the motor torque constant Kt.
    int16_t cur_s = static_cast<int16_t>(current_u);
    constexpr float RAW_TO_AMP = 0.001f;             // assume raw unit = mA -> A (adjust if different)
    torque = static_cast<float>(cur_s) * RAW_TO_AMP; // currently represents current in A; to get N·m apply Kt
}
