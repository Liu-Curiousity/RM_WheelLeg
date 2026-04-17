/**
 * @brief 		GM3508.h库文件
 * @detail
 * @author 	    Haoqi Liu
 * @date        2025/12/30
 * @version 	V1.0.0
 * @note 		
 * @warning	    
 * @par 		历史版本
                V1.0.0创建于2025/12/30
 * */

#ifndef WHEELLEG_GM3508_H
#define WHEELLEG_GM3508_H

#include <algorithm>
#include <stdint.h>
#include "fdcan.h"

class GM3508 {
public:
    GM3508(FDCAN_HandleTypeDef *hcan, const uint8_t id) :
        id(id), hcan(hcan) {}

    const uint8_t id;
    float angle{0.0f};  // 位置,单位:rad
    float speed{0.0f};  // 速度,单位:rad/s
    float torque{0.0f}; // 力矩,单位:N·m
    bool enabled{false};

    int16_t current_to_ctrl{0};

    void enable();
    void disable();
    /**
     * @brief GM3508电机转矩控制函数
     * @param tor 转矩给定值,单位:N·m
     */
    void ctrl(const float tor) {
        if (enabled) {
            constexpr float k = 0.0202; // 转矩常数,单位:N·m/A,根据电机规格书填写
            // 转换为控制值,最大电流为20A,对应16384的控制值
            current_to_ctrl = std::ranges::clamp(tor / k / 20 * 16384, -16384.0f, 16384.0f);
        } else {
            current_to_ctrl = 0;
        }
    };

    void update(const uint8_t *rx_data);

private:
    FDCAN_HandleTypeDef *hcan{};
};
#endif //WHEELLEG_GM3508_H
