// g++ -std=c++17 -Wall -o /tmp/t tests/test_wall_edge.cpp && /tmp/t
#include "../wall_edge.h"
#include <assert.h>
#include <stdio.h>
// 真の位置 = 推定位置 + err で直進し、境界 270mm に壁の端がある通路を走る。最後の補正合計を返す。
struct Opt { float err = 0, yaw = 0, lat = 0, front = 0; bool l = true, r = false; float turn_until = -1; };
static float run(Opt o) {
    WallEdge e; e.reset();
    float along = 120, total = 0;
    for (int i = 0; i < 400; i++) {
        along += 0.4f;
        const float truth = along - total + o.err;
        const float side = 1.43f * o.lat + 171.0f * o.yaw + 3.8f;
        const float ls = o.l && truth < 270 - 51 + side ? 330 : 15;
        const float rs = o.r && truth < 270 - 51 - side ? 270 : 15;
        const float yaw = along < o.turn_until ? 0.3f : o.yaw;
        const float s = e.update(ls, rs, o.front, yaw, o.lat, along, 90, 0.4f, true, 51);
        along += s; total += s;
    }
    return total;
}
#define NEAR(a, b) do { float v_ = (a); if (fabsf(v_ - (b)) > 1.0f) { printf("line %d: %.1f != %.1f\n", __LINE__, v_, (float)(b)); return 1; } } while (0)
int main() {
    NEAR(run({}), 0);
    // 実際より30mm進んだと思っている(2026-12-26 の衝突)→ 30mm 戻す。逆向きも
    { Opt o; o.err = -30; NEAR(run(o), -30); o.err = 25; NEAR(run(o), 25); }
    // 右だけ・両側・横ずれや傾きがあっても同じ
    { Opt o; o.err = -30; o.l = false; o.r = true; NEAR(run(o), -30); }
    { Opt o; o.err = -30; o.r = true; o.lat = 6; o.yaw = -0.03f; NEAR(run(o), -30); }
    // 使わない場面: 斜め、前壁が近い、壁の端が無い、大きすぎるずれは別の境界と取り違えない
    { Opt o; o.err = -30; o.yaw = 0.2f; NEAR(run(o), 0); }
    { Opt o; o.err = -30; o.front = 800; NEAR(run(o), 0); }
    { Opt o; o.err = -30; o.l = false; NEAR(run(o), 0); }
    { Opt o; o.err = -70; NEAR(run(o), 0); }
    // カーブ中に見えていた壁が、向きが揃った直後に切れても使わない
    { Opt o; o.err = 30; o.turn_until = 185; NEAR(run(o), 0); }
    puts("OK");
}
