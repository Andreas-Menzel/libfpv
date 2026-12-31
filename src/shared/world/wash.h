// libfpv - the drone's own wash: the air its props blew stays in the world,
// slows down, meets the ground and the walls and comes back, and the drone
// flies through it (docs/DECISIONS.md, D106). Internal frame: X right, Y up,
// Z forward, metres, m/s.
//
// The wake is a chain of parcels, one shed every kWashShedInterval. A parcel
// is a piece of a turbulent jet: it carries the thrust's momentum, so it
// slows down as it grows. Simulation thread only.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <array>
#include <cstdint>
#include <functional>

#include "fpv_math.h"

namespace fpv {

constexpr int kWashParcels = 120;
constexpr float kWashShedInterval = 0.05f;  // s
constexpr float kWashLife = kWashShedInterval * kWashParcels;  // s

// Plain data: libfpv-server sends it as it is.
struct WashParcel {
    Vec3 pos;
    Vec3 vel;                // through the air around it
    float radius = 0;        // where the speed has fallen to 1/e of the centre's
    float age = 0;           // s
    float momentum = 0;      // thrust / air density, m^4/s^2
    float shedSpeed = 0;     // the drone's airspeed when it was shed, m/s
    float peak = 0;          // the speed it was shed with, m/s
    Vec3 surfacePoint, surfaceNormal;  // the last surface it met; normal zero: none yet
    uint32_t material = 0;   // of that surface
    uint32_t id = 0;         // counts up, 0 = no parcel
    uint32_t bounces = 0;
};

using WashParcels = std::array<WashParcel, kWashParcels>;

// What a rotor feels of the wash at its hub.
struct WashAir {
    Vec3 velocity;      // mean
    float unsteady = 0; // standard deviation of the turbulence in it, m/s
};

class WashField {
public:
    // A ray against the world: true on a hit.
    using Raycast = std::function<bool(Vec3 origin, Vec3 dir, float maxDist, float &t, Vec3 &normal, uint32_t &material)>;

    struct Rotors {
        Vec3 centre, up;     // of the discs, unit thrust axis
        Vec3 velocity;       // of the drone through the air
        float thrust = 0;    // of all rotors, N
        float discArea = 0;  // of all rotors, m^2
    };

    void clear();
    // Moves the parcels with their own speed and the wind, turns them at
    // surfaces and sheds new ones.
    void advance(float dt, const Rotors &rotors, Vec3 wind, const Raycast &ray);
    WashAir sample(Vec3 p) const;

    const WashParcels &parcels() const { return m_parcels; }
    bool empty() const { return m_alive == 0; }

private:
    static float speedOf(const WashParcel &p);
    void shed(const Rotors &rotors, const Raycast &ray);
    void meetSurface(WashParcel &p, const Raycast &ray);

    WashParcels m_parcels{};  // a ring, m_next is the oldest
    int m_next = 0, m_alive = 0;
    uint32_t m_id = 0;
    float m_sinceShed = 0;
};

}  // namespace fpv
