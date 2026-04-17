/**
 * @brief 		ET08A.h库文件
 * @detail
 * @author 	    Haoqi Liu
 * @date        2026/1/28
 * @version 	V1.0.0
 * @note 		
 * @warning	    
 * @par 		历史版本
                V1.0.0创建于2026/1/28
 * */

#ifndef WHEELLEG_ET08A_H
#define WHEELLEG_ET08A_H

#include <stdint.h>

class ET08A {
public:
    ET08A() = default;

    // 摇杆
    int16_t lx{};
    int16_t ly{};
    int16_t rx{};
    int16_t ry{};
    // 拨杆开关
    int8_t sa{};
    int8_t sb{};
    int8_t sc{};
    int8_t sd{};
    // 其他
    int16_t ld{};
    int16_t rd{};
    int16_t t2{};
    int16_t t3{};

    void decode(uint8_t rx_buff[12]);
};

#endif //WHEELLEG_ET08A_H
