/**
 * @brief 		DM_Motor.h库文件
 * @detail
 * @author 	    Haoqi Liu
 * @date        2025/12/27
 * @version 	V1.0.0
 * @note 		
 * @warning	    
 * @par 		历史版本
                V1.0.0创建于2025/12/27
 * */

#ifndef WHEELLEG_DM_MOTOR_H
#define WHEELLEG_DM_MOTOR_H

#include "fdcan.h"

class DM_Motor {
public:
    enum ctrl_mode:uint16_t {
        mit_mode = 0x000,
        pos_mode = 0x100,
        spd_mode = 0x200
    };

    constexpr static float PMAX = 6.283185f; // 位置最大值(rad)
    constexpr static float VMAX = 45.0f;     // 速度最大值(rad/s)
    constexpr static float TMAX = 54.0f;     // 力矩最大
    constexpr static float KP_MIN = 0.0f;    // 力矩最大
    constexpr static float KP_MAX = 500.0f;  // 力矩最大
    constexpr static float KD_MIN = 0.0f;    // 力矩最大
    constexpr static float KD_MAX = 5.0f;    // 力矩最大

    DM_Motor(FDCAN_HandleTypeDef *hcan, const uint8_t id, const ctrl_mode mode, const bool mirror = false) :
        id(id), mirror(mirror ? -1 : 1), mode(mode), hcan(hcan) {}

    const uint8_t id;
    const float mirror; // 1为正常,-1为镜像
    const ctrl_mode mode;
    uint8_t state{0};
    float angle{0.0f};  // 位置,单位:rad
    float speed{0.0f};  // 速度,单位:rad/s
    float torque{0.0f}; // 力矩,单位:N·m
    bool enabled{false};

    void enable();
    void disable();
    void clear_error() const;
    void set_pos_zero() const;

    /**
     * @brief MIT模式下的电机控制函数
     * @param pos 位置给定,单位:rad
     * @param vel 速度给定,单位:rad/s
     * @param kp 位置比例系数
     * @param kd 位置微分系数
     * @param tor 转矩给定值,单位:N·m
     */
    void mit_ctrl(float pos, float vel, float kp, float kd, float tor) const;

    void update(const uint8_t *rx_data);

private:
    FDCAN_HandleTypeDef *hcan{};

    inline static uint8_t TxBuffer[8]{};

    void canx_send_data() const {
        /*定义CAN数据包头*/
        static FDCAN_TxHeaderTypeDef TxHeader = {
            0x200, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, FDCAN_DLC_BYTES_8, FDCAN_ESI_ACTIVE,
            FDCAN_BRS_OFF,FDCAN_CLASSIC_CAN, FDCAN_NO_TX_EVENTS, 0
        };
        TxHeader.Identifier = id + mode;
        while (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxBuffer) != HAL_OK) {}
    }

    inline static int float_to_uint(float x_float, float x_min, float x_max, int bits);
    inline static float uint_to_float(int x_int, float x_min, float x_max, int bits);
};

#endif //WHEELLEG_DM_MOTOR_H
