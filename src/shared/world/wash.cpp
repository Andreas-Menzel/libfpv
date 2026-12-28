// libfpv - the drone's own wash (see wash.h and docs/DECISIONS.md D106).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "world/wash.h"

#include <algorithm>
#include <cmath>

namespace fpv {

namespace {

constexpr float kAirDensity = 1.2f;       // kg/m^3
constexpr float kSpread = 0.107f;         // a round turbulent jet's 1/e radius grows by this per metre
constexpr float kFade = 4.0f;             // s, the room's other air motion takes the parcel apart
constexpr float kStill = 0.25f;           // m/s, a parcel this slow is over
constexpr float kMinThrust = 0.05f;       // N
constexpr float kOwnFrom = 0.1f, kOwnTo = 0.2f;  // s: younger air is the rotors' own outflow, which the thrust has in it
constexpr float kTurbulence = 0.3f;       // of the speed, as in a jet
constexpr float kProbeInterval = 0.1f;    // s between a parcel's rays
constexpr float kWallLoss = 0.8f;         // of the speed left along a surface
constexpr float kLift = 0.2f;             // along a surface the air rolls up and leaves it
constexpr float kInflowHeight = 0.3f;     // m above the discs, where the props draw their air from
constexpr float kMaxLink = 2.5f;          // m, parcels farther apart are not one wake
constexpr float kGoldenAngle = 2.39996323f;

Vec3 closestOnSegment(Vec3 a, Vec3 b, Vec3 p, float &t) {
    Vec3 d = b - a;
    float l2 = length2(d);
    t = l2 > 1e-8f ? std::clamp(dot(p - a, d) / l2, 0.0f, 1.0f) : 0.0f;
    return a + d * t;
}

}  // namespace

void WashField::clear() {
    m_parcels.fill(WashParcel{});
    m_next = m_alive = 0;
    m_sinceShed = 0;
}

// The centre speed from the momentum the parcel carries. In a jet of a
// hovering drone every metre of the wake holds thrust / speed of momentum:
// speed ~ 1 / radius. Shed from a moving drone the same momentum is spread
// along its way, and the speed falls with 1 / radius^2.
float WashField::speedOf(const WashParcel &p) {
    float k = 2.0f * p.momentum / (kPi * p.radius * p.radius);
    float v2 = p.shedSpeed * p.shedSpeed;
    // u * sqrt(u^2 + v^2) = k; written without the difference of large numbers
    float u2 = 2.0f * k * k / (std::sqrt(v2 * v2 + 4.0f * k * k) + v2);
    return std::min(std::sqrt(u2), p.peak) * std::exp(-p.age / kFade);
}

void WashField::shed(const Rotors &r, const Raycast &ray) {
    if (r.thrust < kMinThrust || !(r.discArea > 0)) return;
    WashParcel p;
    float discRadius = std::sqrt(r.discArea / kPi);
    p.momentum = r.thrust / kAirDensity;
    p.shedSpeed = length(r.velocity);
    // far below the disc the wake has twice the induced speed, in 0.71 of its radius
    p.peak = 2.0f * std::sqrt(r.thrust / (2.0f * kAirDensity * r.discArea));
    p.radius = 0.71f * discRadius;
    // just below the discs, but above a floor the drone stands or hovers on
    float t, below = discRadius;
    Vec3 n;
    uint32_t material;
    if (ray(r.centre, r.up * -1.0f, 2.0f * discRadius, t, n, material)) below = std::min(below, 0.5f * t);
    p.pos = r.centre - r.up * below;
    p.id = ++m_id == 0 ? ++m_id : m_id;
    p.vel = r.up * -speedOf(p);
    m_parcels[m_next] = p;
    m_next = (m_next + 1) % kWashParcels;
}

// Air that meets a surface runs on along it. A jet straight down spreads to
// all sides: each parcel takes the next direction round (golden angle), so a
// few of them make the ring.
void WashField::meetSurface(WashParcel &p, const Raycast &ray) {
    float speed = length(p.vel);
    if (speed < kStill) return;
    Vec3 dir = p.vel / speed;
    float t;
    Vec3 n;
    uint32_t material = 0;
    if (!ray(p.pos, dir, speed * kProbeInterval + 0.5f * p.radius, t, n, material)) return;
    if (dot(n, dir) > 0) n = n * -1.0f;
    float into = -dot(n, dir);
    Vec3 along = dir + n * into;
    Vec3 side = normalize(cross(n, std::fabs(n.x) < 0.7f ? Vec3{1, 0, 0} : Vec3{0, 0, 1}));
    Vec3 other = cross(n, side);
    float a = kGoldenAngle * (float)(p.id % 1000u);
    Vec3 out = normalize(along + (side * std::cos(a) + other * std::sin(a)) * into + n * kLift, n);
    p.surfacePoint = p.pos + dir * t;
    p.surfaceNormal = n;
    p.material = material;
    p.pos = p.surfacePoint + n * std::min(0.5f * p.radius, std::max(t, 0.02f));
    p.peak = std::min(p.peak, speed * std::exp(p.age / kFade) * kWallLoss);
    p.vel = out * (speed * kWallLoss);
    p.bounces++;
}

void WashField::advance(float dt, const Rotors &rotors, Vec3 wind, const Raycast &ray) {
    if (!(dt > 0)) return;
    m_alive = 0;
    for (WashParcel &p : m_parcels) {
        if (p.id == 0) continue;
        float before = p.age;
        p.age += dt;
        p.radius += kSpread * length(p.vel) * dt;
        float speed = speedOf(p);
        if (speed < kStill || p.age > kWashLife) {
            p = WashParcel{};
            continue;
        }
        p.vel = normalize(p.vel) * speed;
        m_alive++;
        // Between walls the air has nowhere to go: what ran along the floor and
        // up a wall comes back over the props, which pull it in from above.
        if (p.bounces >= 2) {
            Vec3 back = rotors.centre + rotors.up * kInflowHeight - p.pos;
            float away = length(back);
            if (away < kInflowHeight) {  // through the props: it is new wake now
                p = WashParcel{};
                m_alive--;
                continue;
            }
            float turn = std::min(1.0f, 2.0f * speed * dt / away);
            p.vel = normalize(p.vel * (1.0f / speed) + back * (turn / away), rotors.up) * speed;
        }
        // each parcel looks ahead on its own steps, not all on the same
        float phase = (float)(p.id % 10u) * 0.1f * kProbeInterval;
        if (before == 0.0f || std::floor((before + phase) / kProbeInterval) != std::floor((p.age + phase) / kProbeInterval))
            meetSurface(p, ray);
        p.pos += (p.vel + wind) * dt;
    }
    m_sinceShed += dt;
    if (m_sinceShed >= kWashShedInterval) {
        m_sinceShed = std::fmod(m_sinceShed, kWashShedInterval);
        shed(rotors, ray);
    }
}

WashAir WashField::sample(Vec3 at) const {
    WashAir out;
    if (m_alive == 0) return out;
    float weights = 0, speeds = 0;
    for (int i = 0; i < kWashParcels; i++) {
        const WashParcel &p = m_parcels[i];
        if (p.id == 0 || p.age < kOwnFrom) continue;
        Vec3 centre = p.pos, vel = p.vel;
        float radius = p.radius;
        // the wake between this parcel and the one shed after it
        const WashParcel &q = m_parcels[(i + 1) % kWashParcels];
        if (q.id == p.id + 1 && p.bounces == 0 && q.bounces == 0 && length2(q.pos - p.pos) < kMaxLink * kMaxLink) {
            float t;
            centre = closestOnSegment(p.pos, q.pos, at, t);
            vel = lerp(p.vel, q.vel, t);
            radius += (q.radius - p.radius) * t;
        }
        float rel2 = length2(at - centre) / (radius * radius);
        if (rel2 > 6.0f) continue;
        float w = std::exp(-rel2) * std::min(1.0f, (p.age - kOwnFrom) / (kOwnTo - kOwnFrom));
        out.velocity += vel * w;
        speeds += length(vel) * w;
        weights += w;
    }
    // parcels that overlap are the same air, not twice as much of it
    float share = 1.0f / std::max(1.0f, weights);
    out.velocity = out.velocity * share;
    out.unsteady = kTurbulence * speeds * share;
    return out;
}

}  // namespace fpv
