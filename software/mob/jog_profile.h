#ifndef JOG_PROFILE_H
#define JOG_PROFILE_H
#include <math.h>

// JOGFWD/JOGBACK の目標位置を、一定の加速度でなめらかに動かす台形速度プロファイル。
// 目標速度が 0 から最高速へ跳ぶと、速度FBの遅れ(約80ms)と合わさって機体がガクつくため。
struct JogProfile {
    float goal_m = 0.0f;   // 移動量(正=前進)
    float pos_m = 0.0f;    // 現在の目標位置(開始点から)
    float vel_mps = 0.0f;  // 現在の目標速度(符号付き、機体前後)

    void start(float delta_m) { goal_m = delta_m; pos_m = 0.0f; vel_mps = 0.0f; }
    bool done() const { return pos_m == goal_m; }

    void step(float dt_s, float v_max_mps, float accel_mps2) {
        const float dir = goal_m >= 0.0f ? 1.0f : -1.0f;
        const float remaining = fabsf(goal_m - pos_m);
        float v = fabsf(vel_mps) + accel_mps2 * dt_s;
        const float v_stop = sqrtf(2.0f * accel_mps2 * remaining);  // 残り距離で止まれる速度
        if (v > v_stop) v = v_stop;
        if (v > v_max_mps) v = v_max_mps;
        if (remaining <= v * dt_s || remaining < 1e-5f) {
            pos_m = goal_m;
            vel_mps = 0.0f;
            return;
        }
        vel_mps = dir * v;
        pos_m += vel_mps * dt_s;
    }
};
#endif
