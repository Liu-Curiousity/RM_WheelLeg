/**
 * @brief 		Kalman.h库文件
 * @detail
 * @author 	    Haoqi Liu
 * @date        2026/5/14
 * @version 	V1.0.0
 * @note 		
 * @warning	    
 * @par 		历史版本
                V1.0.0创建于2026/5/14
 * */

#ifndef WHEELLEG_KALMAN_H
#define WHEELLEG_KALMAN_H

class Kalman {
public:
    Kalman(const float dt, const float sigma2_q, const float sigma2_v, const float sigma2_a) :
        dt(dt), sigma2_q(sigma2_q), sigma2_v(sigma2_v), sigma2_a(sigma2_a) {}

    float calc(float v_meas, float a_meas);

private:
    float dt;        // 采样时间
    float a_prior{}; // 先验加速度
    float v_prior{}; // 先验速度

    float p_prior[2][2]{{0, 0}, {0, 0}}; // 先验误差协方差矩阵
    float p[2][2]{{1, 0}, {0, 1}};       // 误差协方差矩阵

    float v{}; // 估计速度
    float a{}; // 估计加速度

    float sigma2_q; // 过程噪声方差
    float sigma2_v; // IMU噪声
    float sigma2_a; // IMU噪声

    float k_k[2][2]{}; // 卡尔曼增益
};

#endif //WHEELLEG_KALMAN_H
