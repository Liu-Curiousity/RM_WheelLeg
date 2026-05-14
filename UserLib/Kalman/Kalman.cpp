//
// Created by 26757 on 2026/5/14.
//

#include "Kalman.h"

float Kalman::calc(float v_meas, float a_meas) {
    float sigma2_v_backup = sigma2_v;

    // 求先验的值
    v_prior = v + a * dt;
    a_prior = a;
    // 先验协方差矩阵更新
    float dt2 = dt * dt;
    float dt3 = dt2 * dt;
    float dt4 = dt3 * dt;
    p_prior[0][0] = p[0][0] + dt * p[1][0] + (dt4 * sigma2_q) / 4.0f + dt * (p[0][1] + dt * p[1][1]);
    p_prior[0][1] = (sigma2_q * dt3) / 2 + p[1][1] * dt + p[0][1];
    p_prior[1][0] = (sigma2_q * dt3) / 2 + p[1][1] * dt + p[1][0];
    p_prior[1][1] = sigma2_q * dt2 + p[1][1];
    // 计算卡尔曼增益
    float s = p_prior[0][0] * p_prior[1][1] - p_prior[0][1] * p_prior[1][0] + p_prior[0][0] * sigma2_a + p_prior[1][1] *
              sigma2_v + sigma2_a * sigma2_v;
    k_k[0][0] = (p_prior[0][0] * p_prior[1][1] - p_prior[0][1] * p_prior[1][0] + p_prior[0][0] * sigma2_a) / s;
    k_k[0][1] = (p_prior[0][1] * sigma2_v) / s;
    k_k[1][0] = (p_prior[1][0] * sigma2_a) / s;
    k_k[1][1] = (p_prior[0][0] * p_prior[1][1] - p_prior[0][1] * p_prior[1][0] + p_prior[1][1] * sigma2_v) / s;
    // 后验估计
    v = v_prior + k_k[0][0] * (v_meas - v_prior) + k_k[0][1] * (a_meas - a_prior);
    a = a_prior + k_k[1][0] * (v_meas - v_prior) + k_k[1][1] * (a_meas - a_prior);
    // 后验协方差矩阵更新
    p[0][0] = (p_prior[0][0] - k_k[0][0] * p_prior[0][0]) - k_k[0][1] * p_prior[1][0];
    p[0][1] = (p_prior[0][1] - k_k[0][0] * p_prior[0][1]) - k_k[0][1] * p_prior[1][1];
    p[1][0] = (p_prior[1][0] - k_k[1][0] * p_prior[0][0]) - k_k[1][1] * p_prior[1][0];
    p[1][1] = (p_prior[1][1] - k_k[1][0] * p_prior[0][1]) - k_k[1][1] * p_prior[1][1];
    sigma2_v = sigma2_v_backup;
    return v;
}
