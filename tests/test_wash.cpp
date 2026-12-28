// The drone's own wash (docs/DECISIONS.md, D106), without the library: a
// hovering drone's air against planes.
// SPDX-License-Identifier: GPL-3.0-or-later
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "world/wash.h"

using namespace fpv;

namespace {

int g_failures = 0;

#define CHECK(cond, ...)                                        \
    do {                                                        \
        if (!(cond)) {                                          \
            std::printf("FAIL %s:%d: ", __FILE__, __LINE__);    \
            std::printf(__VA_ARGS__);                           \
            std::printf("\n");                                  \
            g_failures++;                                       \
        }                                                       \
    } while (0)

struct Plane {
    Vec3 normal;
    float offset;  // dot(normal, p) on it
};

WashField::Raycast against(std::vector<Plane> planes) {
    return [planes](Vec3 origin, Vec3 dir, float maxDist, float &t, Vec3 &normal, uint32_t &material) {
        bool hit = false;
        t = maxDist;
        for (size_t i = 0; i < planes.size(); i++) {
            float slope = dot(planes[i].normal, dir);
            if (slope > -1e-6f) continue;
            float at = (planes[i].offset - dot(planes[i].normal, origin)) / slope;
            if (at < 0 || at >= t) continue;
            t = at;
            normal = planes[i].normal;
            material = (uint32_t)i + 1;
            hit = true;
        }
        return hit;
    };
}

// a 5" quad of 0.67 kg hovering at `height`
WashField::Rotors hovering(float height) {
    WashField::Rotors r;
    r.centre = {0, height, 0};
    r.up = {0, 1, 0};
    r.thrust = 6.6f;
    r.discArea = 4 * kPi * 0.0648f * 0.0648f;
    return r;
}

struct Felt {
    float speed = 0, unsteady = 0;
};

// what the drone feels at its centre, on average, once the air has come round
Felt feel(const WashField::Rotors &r, const WashField::Raycast &ray, WashField &w) {
    Felt f;
    int n = 0;
    for (int i = 0; i < 16000; i++) {
        w.advance(0.001f, r, {}, ray);
        if (i < 6000) continue;
        WashAir a = w.sample(r.centre);
        f.speed += length(a.velocity);
        f.unsteady += a.unsteady;
        n++;
    }
    f.speed /= (float)n;
    f.unsteady /= (float)n;
    return f;
}

const Plane kFloor{{0, 1, 0}, 0};

void testOpenAir() {
    WashField w;
    Felt f = feel(hovering(1), against({kFloor}), w);
    CHECK(f.speed < 0.02f && f.unsteady < 0.02f, "over open ground the wash runs off: %.3f, %.3f m/s", f.speed, f.unsteady);
    int met = 0, outwards = 0;
    for (const WashParcel &p : w.parcels()) {
        if (p.id == 0) continue;
        CHECK(p.pos.y > 0, "parcel %u is above the floor: %.2f", p.id, p.pos.y);
        CHECK(p.age <= kWashLife && p.radius > 0 && std::isfinite(length(p.vel)), "parcel %u is sane", p.id);
        if (p.bounces == 0) continue;
        met++;
        CHECK(p.material == 1 && p.surfaceNormal.y > 0.99f && std::fabs(p.surfacePoint.y) < 0.01f, "it met the floor");
        outwards += dot(p.vel, Vec3{p.pos.x, 0, p.pos.z}) > 0;
    }
    CHECK(met > 80, "most of the air has met the floor: %d", met);
    CHECK(outwards == met, "and runs outwards there: %d of %d", outwards, met);
}

void testRoom() {
    std::vector<Plane> room{kFloor, {{-1, 0, 0}, -1.5f}, {{1, 0, 0}, -1.5f}, {{0, 0, -1}, -1.5f}, {{0, 0, 1}, -1.5f}};
    WashField narrow, wide;
    Felt tight = feel(hovering(1), against(room), narrow);
    for (size_t i = 1; i < room.size(); i++) room[i].offset = -5;
    Felt hall = feel(hovering(1), against(room), wide);
    std::printf("    felt between walls: 3 m apart %.2f m/s (unsteady %.2f), 10 m apart %.2f (%.2f)\n", tight.speed,
                tight.unsteady, hall.speed, hall.unsteady);
    CHECK(tight.unsteady > 0.1f, "in a small room the wash comes back: %.3f", tight.unsteady);
    CHECK(tight.unsteady > 1.5f * hall.unsteady, "more than in a hall: %.3f, %.3f", tight.unsteady, hall.unsteady);
    CHECK(tight.speed < 3, "but it does not throw the quad about: %.2f m/s", tight.speed);
}

// The air stays where it was blown, and the wind takes it along.
void testStaysAndFades() {
    for (float wind : {0.0f, 2.0f}) {
        WashField w;
        WashField::Rotors r = hovering(20);
        auto none = against({});
        for (int i = 0; i < 1500; i++) w.advance(0.001f, r, {wind, 0, 0}, none);
        r.centre = {0, 20, 60};  // gone
        r.thrust = 0;
        for (int i = 0; i < 500; i++) w.advance(0.001f, r, {wind, 0, 0}, none);
        WashParcel last;
        for (const WashParcel &p : w.parcels())
            if (p.id > last.id) last = p;
        CHECK(std::fabs(last.pos.z) < 0.01f && last.pos.y < 20 && std::fabs(last.pos.x - 0.5f * wind) < 0.1f * wind + 0.01f,
              "wind %.0f: it stayed where it was blown, but for the wind: %.2f %.2f %.2f", wind, last.pos.x, last.pos.y, last.pos.z);
        WashAir a = w.sample(last.pos);
        CHECK(a.velocity.y < -0.5f && a.unsteady > 0.1f, "wind %.0f: and still falls: %.2f m/s", wind, a.velocity.y);
        CHECK(length(w.sample(r.centre).velocity) == 0.0f, "none of it is where the drone is now");
        for (int i = 0; i < (int)(1000 * kWashLife) + 100; i++) w.advance(0.001f, r, {wind, 0, 0}, none);
        CHECK(w.empty(), "it is gone after %.0f s", kWashLife);
    }
    WashField w;
    w.advance(0.1f, hovering(1), {}, against({kFloor}));
    w.advance(0.1f, hovering(1), {}, against({kFloor}));
    CHECK(!w.empty(), "shed");
    w.clear();
    CHECK(w.empty() && w.sample({0, 0.5f, 0}).unsteady == 0.0f, "clear() leaves still air");
}

}  // namespace

int main() {
    testOpenAir();
    testRoom();
    testStaysAndFades();
    std::printf(g_failures ? "%d checks failed\n" : "wash tests passed\n", g_failures);
    return g_failures ? 1 : 0;
}
