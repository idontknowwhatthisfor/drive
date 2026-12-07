// the chassis: what engine_sim's 1-D drivetrain does not model. engine_sim owns the speed along the
// car's heading (drive.v: clutch, gears, wheels, rolling and air resistance, grade); this adds what is
// sideways and where the car is:
//
// - steering from a smoothed input, the lock reduced with speed so full lock is about the grip limit;
// - a bicycle model: kinematic at walking pace (the wheels roll where they point), dynamic above
//   ~6 m/s (sideslip and yaw rate from the two axles' tyre forces), blended between;
// - tyres: a simple magic-formula curve, linear at small slip, peaking at the surface's grip
//   (asphalt, gravel shoulder, grass) and falling off past it;
// - the cost of cornering and soft ground, returned as a force for drive.extraResist;
// - ground contact: height, pitch, bank and grade from the road where on it and the land beyond.
//
// Axes as in mathx.hpp: yaw 0 faces -z and grows turning left. Lateral quantities here are positive
// to the LEFT (v, the steer angle, tyre forces), like the yaw rate.
#pragma once
#include "mathx.hpp"
#include "road.hpp"

enum class surface { asphalt, gravel, grass };

struct chassisParams {
    double a = 1.35, b = 1.35;       // m from the centre of mass to the front and rear axles
    double track = 1.72;             // m between the wheels' centres, across
    double cgHeight = 0.50;          // m, for the visual body roll and pitch only
    double cornerStiffness = 16.0;   // tyre cornering stiffness per axle, N/rad per N of load
    double shapeC = 1.35;            // magic formula shape: how much it falls off past the peak
    double steerLock = 0.60;         // rad at the front wheels, standing still
    double lockSpeed2 = 60.0;        // (m/s)^2: lock = steerLock / (1 + u^2 / lockSpeed2)
    double steerRate = 2.5, steerReturn = 4.0;  // input travel per s towards a key, back to centre
    double kinematicBelow = 3.0, dynamicAbove = 6.0;  // m/s: the blend between the two models
    static double grip(surface s) { return s == surface::asphalt ? 1.0 : s == surface::gravel ? 0.70 : 0.55; }
    static double rolling(surface s) { return s == surface::asphalt ? 0.0 : s == surface::gravel ? 0.02 : 0.07; }  // extra crr
};

class chassis {
public:
    chassisParams P;

    // world state
    double x = 0.0, z = 0.0;  // the centre of mass on the ground plane
    double yaw = 0.0;
    double vLat = 0.0;        // m/s sideways, to the left
    double yawRate = 0.0;     // rad/s, > 0 turning left
    double steerIn = 0.0;     // smoothed input, -1 (right) .. 1 (left)
    double steer = 0.0;       // front wheel angle, rad, > 0 left
    double s = 0.0;           // where along the road (closest point), m
    double lateral = 0.0;     // m right of the road's centre line
    surface ground = surface::asphalt;
    double frontForce = 0.0, rearForce = 0.0, latAccel = 0.0;  // N, N, m/s^2 to the left (for the body roll)

    // place the car on the road at s, `offset` m right of the centre line, heading along it, still
    void placeOnRoad(const road &rd, double sAt, double offset) {
        roadSample c = rd.at(sAt);
        x = c.x + offset * std::cos(c.heading);
        z = c.z - offset * std::sin(c.heading);
        yaw = c.heading;
        vLat = yawRate = steerIn = steer = 0.0;
        s = sAt;
        lateral = offset;
    }

    // one step. u: speed along the heading (drive.v); mass in kg; input -1..1. Returns the force (N)
    // against the motion that cornering and the ground cost, for drive.extraResist
    double step(double dt, double u, double mass, double input, const road &rd) {
        const double g = 9.81, L = P.a + P.b;
        const double au = std::fabs(u);

        // where we are, and on what
        roadPoint here = rd.closest(x, z, s, 8.0);  // a step moves well under a metre
        s = here.s;
        lateral = here.lateral;
        double off = std::fabs(lateral);
        ground = off <= road::LANE ? surface::asphalt : off <= road::LANE + road::SHOULDER ? surface::gravel : surface::grass;
        const double mu = chassisParams::grip(ground);

        // steering: the input eases towards the key (or back to centre), the lock shrinks with speed
        double rate = std::fabs(input) > std::fabs(steerIn) || input * steerIn < 0.0 ? P.steerRate : P.steerReturn;
        steerIn += std::clamp(input - steerIn, -rate * dt, rate * dt);
        steer = steerIn * P.steerLock / (1.0 + u * u / P.lockSpeed2);

        // kinematic: the rear wheels roll straight, the front where they point
        double rKin = u * std::tan(steer) / L;
        double vKin = rKin * P.b;

        // dynamic bicycle: slip angles, tyre forces, sideslip and yaw rate
        const double Iz = mass * P.a * P.b;
        const double fzF = mass * g * P.b / L, fzR = mass * g * P.a / L;
        double uSafe = std::max(au, 1.0);
        double alphaF = steer - std::atan2(vLat + P.a * yawRate, uSafe);
        double alphaR = -std::atan2(vLat - P.b * yawRate, uSafe);
        frontForce = tyre(alphaF, fzF, mu);
        rearForce = tyre(alphaR, fzR, mu);
        double vDot = (frontForce * std::cos(steer) + rearForce) / mass - u * yawRate;
        double rDot = (P.a * frontForce * std::cos(steer) - P.b * rearForce) / Iz;
        double vDyn = vLat + vDot * dt, rDyn = yawRate + rDot * dt;

        // blend: kinematic at walking pace and in reverse, dynamic above
        double w = u <= 0.0 ? 0.0 : std::clamp((au - P.kinematicBelow) / (P.dynamicAbove - P.kinematicBelow), 0.0, 1.0);
        vLat = vKin + (vDyn - vKin) * w;
        yawRate = rKin + (rDyn - rKin) * w;
        latAccel = u * yawRate;  // the steady-state part: smooth enough for the body roll

        // move
        yaw += yawRate * dt;
        double fx = -std::sin(yaw), fz = -std::cos(yaw);  // forward
        double lx = -std::cos(yaw), lz = std::sin(yaw);   // left
        x += (fx * u + lx * vLat) * dt;
        z += (fz * u + lz * vLat) * dt;

        // what it costs: the front tyres' force has a component against the motion when steered, and
        // the sideslip turns some of the speed into sideways motion (m v r); plus soft ground
        double drag = w * (frontForce * std::sin(steer) - mass * vLat * yawRate);
        drag = std::max(drag, 0.0);
        drag += chassisParams::rolling(ground) * mass * g;
        return drag;
    }

    // the ground's height under a point of the car (offsets in m: right, forward), on the road or the land
    double groundAt(const road &rd, double right, double forward) const {
        double px = x + right * std::cos(yaw) - forward * std::sin(yaw);
        double pz = z - right * std::sin(yaw) - forward * std::cos(yaw);
        return rd.closest(px, pz, s, 6.0).y;  // the point is within a few m of the car's own
    }

private:
    // lateral force (N, same sign as the slip angle) of an axle with load fz on a surface of grip mu
    double tyre(double alpha, double fz, double mu) const {
        double D = mu * fz, C = P.shapeC;
        double B = P.cornerStiffness * fz / (C * D);
        return D * std::sin(C * std::atan(B * alpha));
    }
};
