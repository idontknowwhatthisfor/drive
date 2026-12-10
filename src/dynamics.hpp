// The car's dynamics as drive.cpp sees them: eng_game's handling (src/handling.hpp) tied to
// engine_sim. Each chassis step it steps the handling and sets engine_sim's hooks (extraResist,
// tyreSlip's tractionPeak and tractionStiffness, brakeDecel, hostTrim, grade), then copies what
// drive.cpp reads into the fields below, in drive's conventions (yaw 0 faces -z and grows turning
// left, lateral quantities + left).
#pragma once
#include "handling.hpp"

struct carLayout {  // what the car is, from its body (carShape) and its engine
    double wheelbase = 2.7, weightFront = 0.55, driveFront = 0.0, grip = 1.0, downforce = 0.0;
    double cogH = 0.5, slipPeak = 0.12;  // eng_game's, per engine (chassisFor)
    double brakeFront = 0.65, rearGrip = 1.25, fullLock = 0.6;
    bool bike = false;
    double wheelieLift = 0.0;  // engine_sim's wheelieAccel
};

// eng_game's centre-of-mass heights and tyre peaks per engine (chassisFor in its game/models.hpp);
// tuned versions share the base's
inline void engGameChassis(const std::string &id, carLayout &c) {
    auto is = [&](const char *p) { return id.rfind(p, 0) == 0; };
    c.slipPeak = 0.12;
    if (c.bike) {
        c.cogH = 0.70; c.slipPeak = 0.15; c.brakeFront = 0.7; c.rearGrip = 1.1; c.fullLock = 0.45;
        return;
    }
    if (is("inline4")) c.cogH = 0.55;
    else if (is("rs3")) c.cogH = 0.50;
    else if (is("rb26")) c.cogH = 0.48;
    else if (is("mustang")) c.cogH = 0.52;
    else if (is("lfa")) c.cogH = 0.45;
    else if (is("agera") || is("laferrari")) c.cogH = 0.40;
    else if (is("ca2006")) { c.cogH = 0.30; c.slipPeak = 0.08; }
    else c.cogH = 0.50;
}

class vehicle {
public:
    handling eng;
    bool tractionControl = true;

    // what drive.cpp reads (drive's conventions), refreshed after each step and placement
    double x = 0.0, z = 0.0, yaw = 0.0;
    double pathYaw = 0.0;       // the direction the car moves in
    double s = 0.0, lateral = 0.0;
    surface ground = surface::asphalt;
    double steer = 0.0;         // front wheels, rad, + left
    double slipFront = 0.0, slipRear = 0.0;
    double latAccel = 0.0, yawRate = 0.0;
    double vLat = 0.0;          // m/s across the body, + left
    double sideslip = 0.0;      // rad: the motion's angle off the nose, + left
    double groundSpeed = 0.0;   // m/s over the ground
    double tcGain = 1.0;        // the share of the fuel traction control lets burn
    double lean = 0.0, wheelie = 0.0;  // a bike's (drawn): rad, + left; the front's lift, rad
    bool loopedOut = false;     // a bike went over this frame (set by step, cleared by the host)

    void fit(const carLayout &c) {
        eng.P.wheelbase = c.wheelbase;
        eng.P.frontW = c.weightFront;
        eng.P.driveFront = c.driveFront;
        eng.P.gripScale = c.grip;
        eng.P.downforce = c.downforce;
        eng.P.cogH = c.cogH;
        eng.P.slipPeak = c.slipPeak;
        eng.P.brakeFront = c.brakeFront;
        eng.P.rearGrip = c.rearGrip;
        eng.P.fullLock = c.fullLock;
        eng.P.bike = c.bike;
        eng.P.wheelieLift = c.wheelieLift;
    }
    bool bike() const { return eng.P.bike; }
    double bikeTurnMax(double sp) const { return eng.bikeTurnMax(sp); }

    void placeOnRoad(const road &rd, double sAt, double offset) {
        eng.placeOnRoad(rd, sAt, offset);
        sync(0.0);
    }
    // a change of engine: the car stopped where it is
    void stop() {
        eng.stop();
        tcGain = tcIntegral = 1.0;
        sync(0.0);
    }

    double wheelbase() const { return eng.P.wheelbase; }
    double gripScale() const { return eng.P.gripScale; }
    double understeer() const { return eng.understeer(); }
    double lockAt(double u) const { return eng.steerLock(u); }
    bool tcActing() const { return tcGain < 0.95; }
    bool escActing() const { return eng.escActive; }
    double groundAt(const road &rd, double right, double forward) const { return eng.groundAt(rd, right, forward); }

    // one chassis step: the handling, then engine_sim's hooks. fullBrakeDecel: engine_sim's own figure
    void step(double cdt, engineSim &sim, double input, const road &rd, double fullBrakeDecel) {
        eng.step(cdt, sim.drive.v, sim.drive.mass(), input, rd, sim.drive.accel, sim.drive.tyreForce, sim.drive.slipRatio(),
                 sim.drive.brake, fullBrakeDecel);
        if (eng.looped) {
            // looped a wheelie over: back on both wheels with most of the speed gone (eng_game's Free Ride)
            sim.drive.v *= 0.35;
            sim.drive.vWheel *= 0.35;
            loopedOut = true;
        }
        sim.drive.extraResist = eng.resist;
        sim.drive.tractionPeak = eng.tractionPeak;
        sim.drive.tractionStiffness = eng.tractionStiffness;
        sim.drive.P.brakeDecel = eng.brakeDecel;
        // traction control, bikes too (eng_game's bikes had none, but they could not spin: with
        // engine_sim's wheelspin a bike without it spins up from a standstill and its tyre, pushing less
        // than the front needs to lift, never wheelies)
        double cornering = std::min(1.0, std::fabs(eng.aLat) / (9.81 * eng.P.gripScale));
        tractionControlStep(cdt, sim, cornering, std::fabs(eng.bodySlip()) * 180.0 / PI, eng.tailOut);
        // the grade along the heading, over the wheelbase, loads the engine
        const double a = eng.P.wheelbase * (1.0 - eng.P.frontW), b = eng.P.wheelbase * eng.P.frontW;
        double front = groundAt(rd, 0.0, a), rear = groundAt(rd, 0.0, -b);
        sim.drive.grade = (front - rear) / (a + b);
        sync(sim.drive.v);
    }

private:
    double tcIntegral = 1.0;

    // traction control: it holds the driven wheels' slip near 8 % (about where the tyres push hardest)
    // by trimming the fuel, as a real one cuts torque; the pedal (and so the gearbox's idea of how hard
    // you are pushing) stays yours. Its share moves at a rate from how far the slip is from its target
    // (proportional and integral; the fuel acts a combustion late). cornering: 0..1 of the grip;
    // betaDeg: the sideslip; tailOut: the rear stepping out under power, as eng_game cut hard for
    void tractionControlStep(double cdt, engineSim &sim, double cornering, double betaDeg, bool tailOut) {
        if (tractionControl) {
            // (the slip it watches is over at least 3 m/s: at walking pace the ratio jumps about)
            double seen = (sim.drive.vWheel - sim.drive.v) / std::max({std::fabs(sim.drive.v), std::fabs(sim.drive.vWheel), 3.0});
            // the slip it allows: 8 % going straight, less the harder the car corners (the
            // tyres' grip is shared: what spins away the cornering cannot have), and less
            // again once the car slides (sideslip past 2 degrees), as stability control does
            double target = 0.08 * (1.0 - 0.7 * cornering) * (1.0 - std::clamp((betaDeg - 2.0) / 4.0, 0.0, 0.8));
            if (tailOut) target *= 0.3;
            double err = std::clamp((target - seen) / target, -3.0, 1.0);
            tcIntegral = std::clamp(tcIntegral + cdt * (err > 0.0 ? 4.0 : 2.0) * err, 0.0, 1.0);
            tcGain = std::clamp(tcIntegral + 0.25 * err, 0.0, 1.0);
        } else {
            tcGain = tcIntegral = 1.0;
        }
        sim.hostTrim = tcGain;
    }

    void sync(double v) {
        x = eng.x; z = eng.z; yaw = eng.driveYaw(); s = eng.s; lateral = eng.lateral; ground = eng.ground;
        steer = eng.driveSteer(); slipFront = -eng.slipF; slipRear = -eng.slipR;
        latAccel = eng.driveLatAccel(); yawRate = eng.driveYawRate();
        sideslip = eng.sideslip();
        vLat = v * std::sin(sideslip);
        pathYaw = eng.drivePath();
        groundSpeed = std::fabs(v);
        lean = eng.lean;
        wheelie = eng.wheelie;
    }
};
