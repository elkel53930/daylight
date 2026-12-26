#ifndef WALL_FUSION_H
#define WALL_FUSION_H

#include <math.h>

// 横壁センサ(ls/rs)から通路中央に対する横位置を求め、オドメトリの横位置を補正する
// (2026-12-26)。heading へ直接バイアスを足す旧方式(path_wall_kp)と違い、内部の
// 推定位置そのものを直すので、中央へ戻す制御(path_ky)と競合せず、次のカーブも
// 正しい位置から始められる。Arduino 非依存(tests/test_wall_fusion.cpp で検証)。
//
// 横位置は「左が正」[mm]、yaw は通路方向に対する向き「左(CCW)が正」[rad]。
struct WallFusionConfig {
    float ls0, rs0;          // 通路中央・正対時のセンサ値
    float ls_mm, rs_mm;      // 1mm あたりの変化量(左へ動くと ls 増・rs 減)
    float ls_rad, rs_rad;    // 1rad あたりの変化量(左を向くと ls 増・rs 減)
    float present;           // 両方がこれ以上で「両側に壁あり」
    float disagree_mm;       // 左右それぞれの推定がこれ以上食い違えば棄却
    float tau_s;             // 補正の時定数。0以下で無効
};

class WallFusion {
public:
    static constexpr float MAX_YAW_RAD = 0.12f;    // ≈7°。これ以上斜めなら使わない
    // これより外は線形でない(壁に張り付くと ls≈840)。どちら側に寄っているかは確かなので、
    // 捨てずにこの値へ丸めて使う(2026-12-26: 捨てていたため壁に擦ったまま走った)。
    static constexpr float MAX_LAT_MM = 32.0f;
    static constexpr float NEAR_MM = 20.0f;        // 近い側の壁までこれだけ寄っていれば「寄りすぎ」
    static constexpr float MAX_FRONT = 400.0f;     // 前壁が近いと横センサが過大になる
    static constexpr float SETTLE_S = 0.02f;       // 条件がこの時間続いてから使う
    static constexpr float MAX_RATE_MMPS = 200.0f; // 推定位置を動かす速さの上限

    // 片側だけに壁があるとき。壁の色のばらつきや切れ目の影響を受けやすいので、値が
    // 安定しているときだけ、ゆっくり補正する。
    static constexpr float SINGLE_SETTLE_S = 0.04f;
    static constexpr float SINGLE_TAU_SCALE = 1.5f;
    static constexpr float SINGLE_MAX_RATE_MMPS = 100.0f;
    static constexpr float SINGLE_STEADY_MM = 3.0f;  // 10ms平均からこれ以上離れたら棄却
    static constexpr float SINGLE_LPF_S = 0.01f;

    enum Mode { NONE = 0, BOTH = 1, LEFT = 2, RIGHT = 3 };

    void reset() { mode_ = NONE; valid_s_ = 0.0f; lat_mm_ = 0.0f; }

    // 推定横位置 lat_odo_mm に加えるべき補正量[mm](この tick 分)。使えないときは 0。
    float update(const WallFusionConfig& c, float ls, float rs, float front,
                 float yaw_rad, float lat_odo_mm, float dt_s) {
        float lat = 0.0f;
        const Mode m = measure(c, ls, rs, front, yaw_rad, lat);
        if (m != mode_) {
            mode_ = m;
            valid_s_ = 0.0f;
            lpf_mm_ = lat;
        }
        if (m == NONE) return 0.0f;
        lat_mm_ = lat;
        const bool single = (m != BOTH);
        lpf_mm_ += (lat - lpf_mm_) * dt_s / SINGLE_LPF_S;
        if (single && fabsf(lat - lpf_mm_) > SINGLE_STEADY_MM) {
            valid_s_ = 0.0f;  // 急変中(壁の切れ目・始まり)
            return 0.0f;
        }
        valid_s_ += dt_s;
        if (!active()) return 0.0f;
        const float tau = single ? c.tau_s * SINGLE_TAU_SCALE : c.tau_s;
        const float lim = (single ? SINGLE_MAX_RATE_MMPS : MAX_RATE_MMPS) * dt_s;
        float step = (lat - lat_odo_mm) * dt_s / tau;
        if (step > lim) step = lim;
        if (step < -lim) step = -lim;
        return step;
    }

    bool active() const {
        return mode_ != NONE && valid_s_ >= (mode_ == BOTH ? SETTLE_S : SINGLE_SETTLE_S);
    }
    float lat_mm() const { return lat_mm_; }
    Mode mode() const { return mode_; }

private:
    Mode measure(const WallFusionConfig& c, float ls, float rs, float front, float yaw,
                 float& lat) const {
        if (c.tau_s <= 0.0f || fabsf(yaw) > MAX_YAW_RAD || front > MAX_FRONT) return NONE;
        const bool has_l = ls >= c.present;
        const bool has_r = rs >= c.present;
        const float l = (ls - c.ls0 - c.ls_rad * yaw) / c.ls_mm;
        const float r = (c.rs0 - rs - c.rs_rad * yaw) / c.rs_mm;
        Mode m = NONE;
        // 片側へ大きく寄っている: 近い側が大きく、反対側の値はしきい値を割りうる。
        if (has_l && l > NEAR_MM && l > -r) {
            lat = l > MAX_LAT_MM ? MAX_LAT_MM : l;
            return LEFT;
        }
        if (has_r && r < -NEAR_MM) {
            lat = r < -MAX_LAT_MM ? -MAX_LAT_MM : r;
            return RIGHT;
        }
        if (has_l && has_r) {
            if (fabsf(l - r) > c.disagree_mm) return NONE;  // どちらが正しいか不明
            lat = 0.5f * (l + r);
            m = BOTH;
        } else if (has_l) {
            lat = l;
            m = LEFT;
        } else if (has_r) {
            lat = r;
            m = RIGHT;
        }
        return fabsf(lat) > MAX_LAT_MM ? NONE : m;
    }

    Mode mode_ = NONE;
    float valid_s_ = 0.0f;
    float lat_mm_ = 0.0f;
    float lpf_mm_ = 0.0f;
};

#endif
