#ifndef WALL_EDGE_H
#define WALL_EDGE_H

#include <math.h>

// 壁切れ補正(2026-12-26): 直進中に横壁センサが壁を見失った瞬間(壁の端)から、進行方向の
// 推定位置のずれを求める。壁の端は必ずマスの境界(柱)にあるので、境界に対してどこで
// 見失ったかを基準値と比べればよい。地図は使わない。左右のずれは WallFusion が直す。
//
// センサは少し前向きなので、機体中心が境界の lead_mm 手前にあるとき見失う。横位置と向きで
// 光の当たる点が前後するぶんは SIDE_* で補正する(実走14組の左右同時検出から。残差2.3mm)。
// along は進行方向の推定位置、lat は通路中央から左が正[mm]、yaw は左が正[rad]。
// Arduino 非依存(tests/test_wall_edge.cpp)。
class WallEdge {
public:
    static constexpr float HIGH_LEVEL = 200.0f;   // これを超えたら「壁あり」
    static constexpr float LOW_LEVEL = 100.0f;    // これを下回ったら「壁なし」
    static constexpr float MAX_YAW_RAD = 0.10f;   // ≈6°。これ以上斜めなら使わない
    static constexpr float MAX_FRONT = 400.0f;    // 前壁が近いと横センサが過大になる
    static constexpr float MIN_ALIGNED_MM = 15.0f; // まっすぐ走った距離。カーブ中の見え方を除く
    static constexpr float MAX_SHIFT_MM = 50.0f;  // これより大きいずれは誤検出とみなす
    static constexpr float CELL_MM = 180.0f;
    static constexpr float SIDE_LAT = 1.43f;      // [mm/mm]
    static constexpr float SIDE_YAW = 171.0f;     // [mm/rad] (2.99mm/deg)
    static constexpr float SIDE_BIAS = 3.8f;      // [mm]

    void reset() {
        l_ = r_ = false;
        aligned_mm_ = 0.0f;
        last_boundary_ = -1.0e9f;
        last_side_ = 0;
    }

    // 推定位置 along に加えるべき補正量[mm]。検出が無ければ 0。usable=false の間も
    // 壁の有無は追い続ける。boundary0 は境界の1つの along 座標(他は CELL_MM ごと)。
    float update(float ls, float rs, float front, float yaw, float lat, float along,
                 float boundary0, float moved_mm, bool usable, float lead_mm) {
        side_ = 0;
        const bool fall_l = l_ && ls < LOW_LEVEL;
        const bool fall_r = r_ && rs < LOW_LEVEL;
        l_ = l_ ? !fall_l : ls > HIGH_LEVEL;
        r_ = r_ ? !fall_r : rs > HIGH_LEVEL;
        if (!usable || fabsf(yaw) > MAX_YAW_RAD) {
            aligned_mm_ = 0.0f;
            return 0.0f;
        }
        aligned_mm_ += fabsf(moved_mm);
        if (aligned_mm_ < MIN_ALIGNED_MM || front > MAX_FRONT) return 0.0f;
        float shift = 0.0f;
        if (fall_l) shift += one(+1, lat, yaw, along, boundary0, lead_mm);
        if (fall_r) shift += one(-1, lat, yaw, along + shift, boundary0, lead_mm);
        return shift;
    }

    // 直前の update() で補正に使った側(+1=左, -1=右, 0=なし)
    int side() const { return side_; }

private:
    float one(int side, float lat, float yaw, float along, float boundary0, float lead) {
        const float offset = -lead + side * (SIDE_LAT * lat + SIDE_YAW * yaw + SIDE_BIAS);
        const float b = boundary0 +
            CELL_MM * roundf((along - offset - boundary0) / CELL_MM);
        float shift = b + offset - along;
        if (fabsf(shift) > MAX_SHIFT_MM) return 0.0f;
        // 同じ境界で反対側も切れたら、2回の測定の平均にする
        if (fabsf(b - last_boundary_) < 1.0f && last_side_ == -side) shift *= 0.5f;
        last_boundary_ = b;
        last_side_ = side;
        side_ = side;
        return shift;
    }

    bool l_ = false, r_ = false;
    float aligned_mm_ = 0.0f;
    float last_boundary_ = -1.0e9f;
    int last_side_ = 0;
    int side_ = 0;
};

#endif
