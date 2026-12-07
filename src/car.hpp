// the chassis: what engine_sim's 1-D drivetrain does not model. engine_sim owns the speed along the
// car's heading (drive.v: clutch, gears, wheels, rolling and air resistance, grade); this adds what is
// sideways and where the car is:
//
// - steering from a smoothed input, the lock reduced with speed so full lock is about the grip limit,
//   with more allowed countersteering a slide;
// - a bicycle model at every speed: sideslip and yaw rate from the two axles' tyre forces;
// - tyres: a simple magic-formula curve, linear at small slip, peaking at the surface's grip
//   (asphalt, gravel shoulder, grass) and falling off past it;
// - relaxation: each axle's slip angle is state the tyre carries, catching up with the one its motion
//   asks for over RELAX m of rolling (as a tyre's carcass deflects), so it is well behaved down to a
//   standstill (no division by a vanishing speed) and a slide lasts until friction ends it; below a
//   few m/s a damper on the contact's sideways motion settles a crawling or parked car;
// - a friction circle per axle: the driven tyres' push and the brakes use up grip the cornering then
//   cannot have (power oversteer with the drive at the back, understeer with it at the front), and
//   what cornering leaves is the most the driven tyres can push (engine_sim's tractionPeak, where
//   the wheels spin); the load moves back accelerating and forward braking;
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
    double cgHeight = 0.50;          // m: the load transfer between the axles
    double gripScale = 1.0;          // the tyres' grip relative to an ordinary road tyre
    double downforce = 0.0;          // N per (m/s)^2 of aerodynamic load, shared by the axles as the weight
    double driveFront = 0.0;         // share of the drive at the front axle: 0 rear-, 1 front-wheel drive
    double brakeFront = 0.70;        // share of the braking at the front
    double absShare = 0.80;          // ABS: an axle brakes with at most this share of its grip
    double slipStiffness = 25.0;     // the driven tyres' longitudinal stiffness, N per unit slip per N of load
                                     // (the push peaks near 11 % slip and falls to ~70 % spinning freely)
    double cornerStiffness = 16.0;   // tyre cornering stiffness per axle, N/rad per N of (static) load
    double rearStiffness = 1.25;     // the rear's, relative: a stable understeer, as road cars are set up
    double shapeC = 1.35;            // magic formula shape: how much it falls off past the peak
    double steerLock = 0.60;         // rad at the front wheels, standing still
    double lockSpeed2 = 60.0;        // (m/s)^2: lock = steerLock / (1 + u^2 / lockSpeed2)
    double steerRate = 5.0, steerReturn = 7.0;  // input travel per s towards a key, back to centre
    double steerReverse = 10.0;      // ... and from one side to the other (quick enough to catch a slide)
    double relax = 0.5;              // m: the tyres' relaxation length
    double settleBelow = 3.0;        // m/s: the low-speed damper fades out by this speed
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
    double tractionPeak = 1e9, tractionStiffness = 2e5;  // for engine_sim's drivetrain (tyreSlip)
    double brakeApplied = 0.0;  // N the brakes really pass to the road (what the tyres leave them)
    double slipFront = 0.0, slipRear = 0.0;  // rad, the axles' (relaxed) slip angles
    double alongChange = 0.0;  // m/s the last step adds to the speed along the heading (for the host to apply)

    // place the car on the road at s, `offset` m right of the centre line, heading along it, still
    void placeOnRoad(const road &rd, double sAt, double offset) {
        roadSample c = rd.at(sAt);
        x = c.x + offset * std::cos(c.heading);
        z = c.z - offset * std::sin(c.heading);
        yaw = c.heading;
        vLat = yawRate = steerIn = steer = slipFront = slipRear = 0.0;
        s = sAt;
        lateral = offset;
    }

    // one step. u: speed along the heading (drive.v); mass in kg; input -1..1; ax: the car's
    // acceleration along its heading (m/s^2, for the load transfer); driveForce: what the driven tyres
    // push with (drive.tyreForce, N); brakeForce: what the brakes take (N); slipRatio: the driven
    // wheels' (drive.slipRatio()). Returns the force (N) against the motion that soft ground costs, for
    // drive.extraResist; the sideways dynamics' change to the speed along the heading is in alongChange
    double step(double dt, double u, double mass, double input, const road &rd, double ax = 0.0, double driveForce = 0.0,
                double brakeForce = 0.0, double slipRatio = 0.0) {
        const double g = 9.81, L = P.a + P.b;

        // where we are, and on what
        roadPoint here = rd.closest(x, z, s, 8.0);  // a step moves well under a metre
        s = here.s;
        lateral = here.lateral;
        double off = std::fabs(lateral);
        ground = off <= road::LANE ? surface::asphalt : off <= road::LANE + road::SHOULDER ? surface::gravel : surface::grass;
        const double mu = chassisParams::grip(ground) * P.gripScale;

        // steering: the input eases towards the key (fastest when it changes sides), back to centre
        // when let go; the lock shrinks with speed. Countersteering (towards the way the front of the
        // car is sliding) it may go further, as far as that slide's angle (and the full lock), so the
        // front wheels can be pointed where the car is going and a slide caught
        double rate = input * steerIn < 0.0 ? P.steerReverse : std::fabs(input) > std::fabs(steerIn) ? P.steerRate : P.steerReturn;
        steerIn += std::clamp(input - steerIn, -rate * dt, rate * dt);
        const double frontTravel = std::atan2(vLat + P.a * yawRate, std::max(std::fabs(u), 1.0));  // > 0: moving to the left
        double lock = lockAt(u);
        if (steerIn * frontTravel > 0.0) lock = std::min(P.steerLock, lock + std::fabs(frontTravel));
        steer = steerIn * lock;

        // the bicycle: slip angles, tyre forces, sideslip and yaw rate
        const double Iz = mass * P.a * P.b;
        const double transfer = std::clamp(mass * ax * P.cgHeight / L, -0.4 * mass * g, 0.4 * mass * g);
        const double aero = P.downforce * u * u;  // more grip with speed (it adds load, not stiffness)
        const double fzF = (mass * g + aero) * P.b / L - transfer, fzR = (mass * g + aero) * P.a / L + transfer;
        // the axles' longitudinal forces (drive, brakes), which take their share of the grip
        // (the brakes as with ABS that minds the cornering: no axle is braked past most of the grip its
        // cornering, as of the last step, leaves it, so they never lock and never spin the car)
        auto spare = [&](double fz, double fy) { return P.absShare * std::sqrt(std::max(mu * mu * fz * fz - fy * fy, 0.0)); };
        const double bF = std::min(brakeForce * P.brakeFront, spare(fzF, frontForce));
        const double bR = std::min(brakeForce * (1.0 - P.brakeFront), spare(fzR, rearForce));
        brakeApplied = bF + bR;
        const double fxF = driveForce * P.driveFront - bF;
        const double fxR = driveForce * (1.0 - P.driveFront) - bR;
        // each contact's motion in its wheel's frame (the front's turned by the steer): along it and
        // across it (to the left)
        const double vyF = vLat + P.a * yawRate, vyR = vLat - P.b * yawRate;
        const double cs = std::cos(steer), sn = std::sin(steer);
        const double uF = u * cs + vyF * sn, sideF = -u * sn + vyF * cs;
        const double uR = u, sideR = vyR;
        // relaxation: d(alpha)/dt = (-side - k alpha) / RELAX with k = |along| (+ 0.25 m/s, so a tyre
        // that is not rolling lets go of a slide's deflection within a couple of seconds instead of
        // creeping the stopped car round), solved exactly over the step
        auto relaxTo = [&](double alpha, double along, double side) {
            const double k = std::fabs(along) + 0.25;
            const double target = -side / k;
            return std::clamp(target + (alpha - target) * std::exp(-k * dt / P.relax), -1.4, 1.4);
        };
        slipFront = relaxTo(slipFront, uF, sideF);
        slipRear = relaxTo(slipRear, uR, sideR);
        const double alphaF = slipFront, alphaR = slipRear;
        // (the cornering stiffness from the static loads: a real tyre's barely grows with load, while
        // its grip does; scaling both with the moving load makes a car that brakes oversteer)
        const double fzF0 = mass * g * P.b / L, fzR0 = mass * g * P.a / L;
        const double kF = P.cornerStiffness * fzF0, kR = P.cornerStiffness * P.rearStiffness * fzR0;
        frontForce = tyre(alphaF, fzF, mu, fxF, kF);
        rearForce = tyre(alphaR, fzR, mu, fxR, kR);
        // the driven axles, by combined slip: the tyre's one force grows with its whole slip (the
        // wheels' slip ratio and the slip angle, each against where it alone would peak) and points
        // along it. So a wheel spinning away loses its cornering grip too (power oversteer with the
        // drive at the back, understeer at the front), and cornering hard leaves less to push with.
        // Each axle's longitudinal share becomes engine_sim's tractionPeak (its curve in the slip
        // ratio is kept, so the peak slip stays put). Braking: the friction circle above instead
        const double df = P.driveFront;
        double dxF = mu * fzF, dxR = mu * fzR;
        if (brakeForce <= 0.0) {
            auto axle = [&](double alpha, double fz, double k, double &fy, double &dx) {
                const double D = mu * fz, Cy = P.shapeC, Ky = std::tan(PI / (2.0 * Cy)), Cx = 1.6, Kx = std::tan(PI / (2.0 * Cx));
                const double kappaPeak = Kx * Cx * mu / P.slipStiffness;  // where engine_sim's curve peaks
                const double alphaPeak = Ky * Cy * D / k;                  // where the lateral one does
                const double sx = std::fabs(slipRatio) / kappaPeak, sy = std::fabs(alpha) / alphaPeak;
                const double sAll = std::max(std::hypot(sx, sy), 1e-6);
                const double F = D * std::sin(Cy * std::atan(Ky * sAll));
                fy = std::copysign(F * std::fabs(alpha) / alphaPeak / sAll, alpha);
                // engine_sim's push is dx * sin(Cx atan(Kx sx)): make it F sx / s
                const double shapeX = std::sin(Cx * std::atan(Kx * sx));
                dx = sx > 1e-3 ? F * sx / sAll / shapeX : D * std::sin(Cy * std::atan(Ky * sAll)) / sAll / (Cx * Kx);
                dx = std::clamp(dx, 0.02 * D, D);
            };
            if (df > 0.001) axle(alphaF, fzF, kF, frontForce, dxF);
            if (df < 0.999) axle(alphaR, fzR, kR, rearForce, dxR);
        }
        if (df >= 0.999) tractionPeak = dxF;
        else if (df <= 0.001) tractionPeak = dxR;
        else tractionPeak = std::min(dxF / df, dxR / (1.0 - df));
        // the stiffness scaled with the peak, so engine_sim's curve keeps its shape (its peak slip)
        const double fzDriven = fzF * df + fzR * (1.0 - df);
        tractionStiffness = P.slipStiffness * fzDriven * tractionPeak / std::max(mu * fzDriven, 1.0);
        // at a crawl and standing still: a damper on each contact's sideways motion (critically damping
        // the tyre's spring against the axle's mass), fading out by settleBelow, within the grip
        auto settle = [&](double force, double side, double fz, double k, double along) {
            const double fade = std::clamp(1.0 - std::fabs(along) / P.settleBelow, 0.0, 1.0);
            const double c = 2.0 * std::sqrt(k * (fz / g) / P.relax);
            const double D = mu * fz;
            return std::clamp(force - c * side * fade, -D, D);
        };
        frontForce = settle(frontForce, sideF, fzF, kF, uF);
        rearForce = settle(rearForce, sideR, fzR, kR, uR);

        vLat += ((frontForce * cs + rearForce) / mass - u * yawRate) * dt;
        yawRate += ((P.a * frontForce * cs - P.b * rearForce) / Iz) * dt;
        latAccel = u * yawRate;  // the steady-state part: smooth enough for the body roll

        // move
        yaw += yawRate * dt;
        double fx = -std::sin(yaw), fz = -std::cos(yaw);  // forward
        double lx = -std::cos(yaw), lz = std::sin(yaw);   // left
        x += (fx * u + lx * vLat) * dt;
        z += (fz * u + lz * vLat) * dt;

        // along the car (engine_sim's speed, which the host changes by alongChange): the steered front
        // tyres' force has a component along it, and a rotating car's sideways motion turns into motion
        // along it (+ v r: spun 90 degrees while sliding sideways, it is moving nose or tail first).
        // Both signed, so a car sliding sideways at no speed along its nose keeps its momentum
        alongChange = (-frontForce * sn / mass + vLat * yawRate) * dt;
        // what it costs besides: soft ground
        return chassisParams::rolling(ground) * mass * g;
    }

    // the understeer gradient (rad of steer per g of cornering), from the axles' stiffnesses
    double understeer() const { return (1.0 - 1.0 / P.rearStiffness) / P.cornerStiffness; }
    // full lock at speed u: the kinematic part shrinks with speed, plus what the understeer asks for at
    // the grip limit, so full lock stays about the limit at any speed
    double lockAt(double u) const { return P.steerLock / (1.0 + u * u / P.lockSpeed2) + understeer() * P.gripScale; }

    // the ground's height under a point of the car (offsets in m: right, forward), on the road or the land
    double groundAt(const road &rd, double right, double forward) const {
        double px = x + right * std::cos(yaw) - forward * std::sin(yaw);
        double pz = z - right * std::sin(yaw) - forward * std::cos(yaw);
        return rd.closest(px, pz, s, 6.0).y;  // the point is within a few m of the car's own
    }

private:
    // lateral force (N, same sign as the slip angle) of an axle with load fz on a surface of grip mu,
    // while it also passes fx (N) along: the friction circle leaves less to corner with (at least 15 %).
    // stiffness: N/rad at small slip
    double tyre(double alpha, double fz, double mu, double fx, double stiffness) const {
        double full = mu * fz, C = P.shapeC;
        double D = std::sqrt(std::max(full * full - fx * fx, 0.0225 * full * full));
        double B = stiffness / (C * D);  // the same stiffness at small slip
        return D * std::sin(C * std::atan(B * alpha));
    }
};
