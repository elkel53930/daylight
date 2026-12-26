// g++ -std=c++17 -Wall -o /tmp/t tests/test_wall_fusion.cpp && /tmp/t
#include "../wall_fusion.h"
#include <assert.h>
#include <stdio.h>
static const WallFusionConfig C{328, 273, 6.25f, 5.0f, 530, 515, 150, 15, 0.1f};
static float settle(float ls, float rs, float yaw, float front = 0, float odo = 0) {
    WallFusion w; float o = odo;
    for (int i = 0; i < 1000; i++) o += w.update(C, ls, rs, front, yaw, o, 0.001f);
    return o;
}
int main() {
    const float D = 0.0174533f;
    // 2026-12-26 の実測値(横位置は JOG 量)
    struct { float ls, rs, yaw, lat; } m[] = {
        {329.5f, 266.0f, -0.09f, 0}, {412.1f, 216.9f, -0.09f, 12}, {262.1f, 337.1f, -0.09f, -12},
        {305.2f, 282.7f, -0.66f, 0}, {339.2f, 251.1f, 2.77f, 0}, {270.3f, 318.0f, -4.67f, 0}};
    for (auto& x : m) {
        float e = settle(x.ls, x.rs, x.yaw * D);
        printf("true=%+5.1f est=%+5.1f\n", x.lat, e);
        assert(fabsf(e - x.lat) < 4.0f);
    }
    // 使ってはいけない状況では推定位置を変えない
    assert(settle(20, 20, 0, 0, 7) == 7);         // 壁なし
    assert(settle(330, 170, 0, 0, 7) == 7);       // 壁の切れ目(左右が食い違う)
    assert(settle(330, 270, 0.2f, 0, 7) == 7);    // 斜め
    assert(settle(330, 270, 0, 800, 7) == 7);     // 前壁が近い
    // 壁に張り付いた状態(実測 ls≈840, rs≈110)でも補正を切らない。右側も同様
    assert(fabsf(settle(840, 110, 0) - WallFusion::MAX_LAT_MM) < 0.5f);
    assert(fabsf(settle(840, 20, 0) - WallFusion::MAX_LAT_MM) < 0.5f);
    assert(fabsf(settle(130, 800, 0) + WallFusion::MAX_LAT_MM) < 0.5f);
    // 片側だけの壁でも、その壁から求めた横位置へ寄る
    assert(fabsf(settle(328 + 62.5f, 20, 0) - 10) < 0.5f);
    assert(fabsf(settle(20, 273 - 50, 0) - 10) < 0.5f);
    // 片側の壁が 25mm(700mm/s で約35ms)かけて切れても、推定をほとんど動かさない
    {
        WallFusion w; float o = 0, worst = 0;
        for (int i = 0; i < 400; i++) {
            float ls = i < 200 ? 328.0f : fmaxf(5, 328 - 323.0f * (i - 200) / 35);
            o += w.update(C, ls, 5, 0, 0, o, 0.001f);
            if (fabsf(o) > worst) worst = fabsf(o);
        }
        printf("wall end: worst=%.2fmm\n", worst);
        assert(worst < 2);
    }
    // 走行の簡易モデル: 真の横位置15mm・推定0mmから、中央へ収束し振動しない
    WallFusion w; float y = 15, o = 0, th = 0, lo = 0;
    for (int i = 0; i < 1300; i++) {               // 700mm/s で約900mm
        float ls = 328 + 6.25f * y + 530 * th, rs = 273 - 5 * y - 515 * th;
        o += w.update(C, ls, rs, 0, th, o, 0.001f);
        th += (-0.004f * o - th) * 0.001f / 0.05f;
        y += 700 * sinf(th) * 0.001f; o += 700 * sinf(th) * 0.001f;
        if (y < lo) lo = y;
        if (i % 250 == 0) printf("x=%4.0f true=%+5.1f est=%+5.1f yaw=%+.1fdeg\n", 0.7 * i, y, o, th / D);
    }
    printf("end true=%+.1f min=%+.1f\n", y, lo);
    assert(fabsf(y) < 3 && lo > -3);
    puts("OK");
}
