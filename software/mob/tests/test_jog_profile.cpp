// g++ -std=c++17 -Wall -o /tmp/t tests/test_jog_profile.cpp && /tmp/t
#include "../jog_profile.h"
#include <stdio.h>
#include <initializer_list>
#define CHECK(c) do { if (!(c)) { printf("line %d: %s\n", __LINE__, #c); return 1; } } while (0)
int main() {
    for (float mm : {0.0f, 1.0f, 2.0f, 8.0f, 40.0f, 178.0f, -40.0f, -178.0f}) {
        JogProfile p;
        p.start(mm / 1000);
        float t = 0, prev = 0;
        while (!p.done() && t < 5) {
            const float before = p.pos_m;
            p.step(0.01f, 0.14f, 0.5f);
            t += 0.01f;
            CHECK(fabsf(p.vel_mps) <= 0.1401f);
            CHECK((p.pos_m - before) * mm >= 0);                  // 逆戻りしない
            CHECK(fabsf(p.pos_m) <= fabsf(p.goal_m) + 1e-6f);     // 行き過ぎない
            CHECK(fabsf(p.vel_mps) - fabsf(prev) <= 0.0051f);     // 加速は一定以下
            CHECK(p.done() || fabsf(prev) - fabsf(p.vel_mps) <= 0.012f);
            prev = p.vel_mps;
        }
        CHECK(p.done() && p.vel_mps == 0);
        if (fabsf(mm) == 178) CHECK(t > 1.4f && t < 1.7f);
    }
    printf("OK\n");
}
