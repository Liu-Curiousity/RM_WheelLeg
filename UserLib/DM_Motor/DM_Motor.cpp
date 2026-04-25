//
// Created by 26757 on 2025/12/27.
//

#include "DM_Motor.h"
#include <algorithm>

/**
 ************************************************************************
 * @brief:      	float_to_uint: 浮点数转换为无符号整数函数
 * @param[in]:      x_float:	待转换的浮点数
 * @param[in]:      x_min:		范围最小值
 * @param[in]:      x_max:		范围最大值
 * @param[in]:      bits: 		目标无符号整数的位数
 * @retval:     	无符号整数结果
 * @details:    	将给定的浮点数 x 在指定范围 [x_min, x_max] 内进行线性映射，映射结果为一个指定位数的无符号整数
 ************************************************************************
 **/
int DM_Motor::float_to_uint(const float x_float, const float x_min, const float x_max, const int bits) {
    /* Converts a float to an unsigned int, given range and number of bits */
    const float span = x_max - x_min;
    const float offset = x_min;
    return (int)((x_float - offset) * ((float)((1 << bits) - 1)) / span);
}

/**
 ************************************************************************
 * @brief:      	uint_to_float: 无符号整数转换为浮点数函数
 * @param[in]:      x_int: 待转换的无符号整数
 * @param[in]:      x_min: 范围最小值
 * @param[in]:      x_max: 范围最大值
 * @param[in]:      bits:  无符号整数的位数
 * @retval:     	浮点数结果
 * @details:    	将给定的无符号整数 x_int 在指定范围 [x_min, x_max] 内进行线性映射，映射结果为一个浮点数
 ************************************************************************
 **/
float DM_Motor::uint_to_float(const int x_int, const float x_min, const float x_max, const int bits) {
    /* converts unsigned int to float, given range and number of bits */
    const float span = x_max - x_min;
    const float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

void DM_Motor::enable() {
    TxBuffer[0] = 0xFF;
    TxBuffer[1] = 0xFF;
    TxBuffer[2] = 0xFF;
    TxBuffer[3] = 0xFF;
    TxBuffer[4] = 0xFF;
    TxBuffer[5] = 0xFF;
    TxBuffer[6] = 0xFF;
    TxBuffer[7] = 0xFC;
    canx_send_data();
    enabled = true;
}

void DM_Motor::disable() {
    TxBuffer[0] = 0xFF;
    TxBuffer[1] = 0xFF;
    TxBuffer[2] = 0xFF;
    TxBuffer[3] = 0xFF;
    TxBuffer[4] = 0xFF;
    TxBuffer[5] = 0xFF;
    TxBuffer[6] = 0xFF;
    TxBuffer[7] = 0xFD;
    canx_send_data();
    enabled = false;
}

void DM_Motor::clear_error() const {
    TxBuffer[0] = 0xFF;
    TxBuffer[1] = 0xFF;
    TxBuffer[2] = 0xFF;
    TxBuffer[3] = 0xFF;
    TxBuffer[4] = 0xFF;
    TxBuffer[5] = 0xFF;
    TxBuffer[6] = 0xFF;
    TxBuffer[7] = 0xFB;
    canx_send_data();
}

void DM_Motor::set_pos_zero() const {
    TxBuffer[0] = 0xFF;
    TxBuffer[1] = 0xFF;
    TxBuffer[2] = 0xFF;
    TxBuffer[3] = 0xFF;
    TxBuffer[4] = 0xFF;
    TxBuffer[5] = 0xFF;
    TxBuffer[6] = 0xFF;
    TxBuffer[7] = 0xFE;
    canx_send_data();
}

void DM_Motor::mit_ctrl(const float pos, const float vel, const float kp, const float kd, const float tor) const {
    const uint16_t pos_tmp = float_to_uint(std::clamp(mirror * pos, -PMAX, PMAX), -PMAX, PMAX, 16);
    const uint16_t vel_tmp = float_to_uint(std::clamp(mirror * vel, -VMAX, VMAX), -VMAX, VMAX, 12);
    const uint16_t tor_tmp = float_to_uint(std::clamp(mirror * tor, -TMAX, TMAX), -TMAX, TMAX, 12);
    const uint16_t kp_tmp = float_to_uint(std::clamp(kp, KP_MIN, KP_MAX), KP_MIN, KP_MAX, 12);
    const uint16_t kd_tmp = float_to_uint(std::clamp(kd, KD_MIN, KD_MAX), KD_MIN, KD_MAX, 12);

    TxBuffer[0] = (pos_tmp >> 8);
    TxBuffer[1] = pos_tmp;
    TxBuffer[2] = (vel_tmp >> 4);
    TxBuffer[3] = ((vel_tmp & 0xF) << 4) | (kp_tmp >> 8);
    TxBuffer[4] = kp_tmp;
    TxBuffer[5] = (kd_tmp >> 4);
    TxBuffer[6] = ((kd_tmp & 0xF) << 4) | (tor_tmp >> 8);
    TxBuffer[7] = tor_tmp;
    canx_send_data();
}

void DM_Motor::update(const uint8_t *rx_data) {
    if ((id & 0x0F) != (rx_data[0] & 0x0F)) {
        return;
    }
    state = (rx_data[0]) >> 4;
    const int p_int = (rx_data[1] << 8) | rx_data[2];
    const int v_int = (rx_data[3] << 4) | (rx_data[4] >> 4);
    const int t_int = ((rx_data[4] & 0xF) << 8) | rx_data[5];
    angle = mirror * uint_to_float(p_int, -PMAX, PMAX, 16);               // (-12.5,12.5)
    speed = mirror * uint_to_float(v_int, -VMAX, VMAX, 12) + VMAX / 4096; // (-45.0,45.0), VMAX / 4096为实测补偿值
    torque = mirror * uint_to_float(t_int, -TMAX, TMAX, 12);              // (-54.0,54.0)
    // Tmos = (float)(rx_data[6]);  // MOS温度
    // Tcoil = (float)(rx_data[7]); // 电机线圈温度
}
