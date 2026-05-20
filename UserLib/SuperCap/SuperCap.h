/**
 * @brief 		SuperCap.h库文件
 * @detail
 * @author 	    Haoqi Liu
 * @date        2026/5/20
 * @version 	V1.0.0
 * @note 		
 * @warning	    
 * @par 		历史版本
                V1.0.0创建于2026/5/20
 * */

#ifndef WHEELLEG_SUPERCAP_H
#define WHEELLEG_SUPERCAP_H

#include <cstdint>
#include "fdcan.h"

class SuperCap {
public:
    SuperCap(FDCAN_HandleTypeDef *hcan, const uint32_t MasterID, const uint32_t SlaveID) :
        MasterID(MasterID), SlaveID(SlaveID), hcan{hcan} {};

    const uint32_t MasterID;
    const uint32_t SlaveID;
    bool enabled{false};
    bool alive{false};
    uint8_t capacity{0}; // 剩余电量[0,100]
    float power{0};      // 功率, 单位:W

    bool enable() {
        tx_buffer[0] = true;
        return send_command();
    }

    bool disable() {
        tx_buffer[0] = false;
        return send_command();
    }

    /**
     * @brief 设置功率
     * @param target_power 目标功率, 单位W
     * @return 是否成功设置功率
     */
    bool ctrl(const float target_power) {
        *reinterpret_cast<float *>(tx_buffer + 1) = target_power;
        return send_command();
    }

    void update(const uint8_t data[8]) {
        enabled = data[0] & 0x01;
        alive = data[0] & 0x02;
        capacity = data[1];
        power = *reinterpret_cast<const int16_t *>(data + 2) / 100.0f;
    }

private:
    FDCAN_HandleTypeDef *hcan;

    uint8_t tx_buffer[5]{};

    [[nodiscard]] bool send_command() const {
        const FDCAN_TxHeaderTypeDef TxHeader = {
            SlaveID, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, FDCAN_DLC_BYTES_8, FDCAN_ESI_ACTIVE,
            FDCAN_BRS_OFF,FDCAN_CLASSIC_CAN, FDCAN_NO_TX_EVENTS, 0
        };
        return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &TxHeader, tx_buffer) == HAL_OK;
    }
};

#endif //WHEELLEG_SUPERCAP_H
