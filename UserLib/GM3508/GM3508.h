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
     * @param torque 转矩给定值,单位:N·m
     */
    void setTorque(float torque);

    /**
     * @brief GM3508电机状态更新函数,在CAN接收中断中调用
     * @param rx_data 接收的原始数据
     */
    void update(const uint8_t *rx_data);

    /**
     * @brief 发送控制指令到GM3508
     */
    static void send_message();

private:
    FDCAN_HandleTypeDef *hcan{};
};
#endif //WHEELLEG_GM3508_H
