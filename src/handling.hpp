// eng_game's handling (../eng_game/game/game.hpp: game::handling and carTurn; the layouts from
// chassisFor in game/models.hpp), copied and fitted to drive. A two-axle (single-track) model: the
// body has a heading (yaw) and a rotation rate, its path a direction (psi) that engine_sim's speed
// (drive.v) runs along; the difference is the body's slip angle. Each axle's tyres see their own slip
// angle (the front's less the steering) and push sideways along a curve that peaks at slipPeak and
// falls off a little past it, up to what that axle can grip: mu times its load (the static split,
// shifted forward under braking and back under power), less the force it already passes along the
// road (drive on the driven wheels, braking by the bias). The
// sideways forces turn the path; their moment about the centre of mass turns the body. So a front
// that runs out first understeers, a rear that runs out first (lifting or braking mid-turn, too much
// power) lets the tail come round, and opposite lock catches it. Below a walking pace
// the car follows its wheels. The steering is assisted (full keys ask for the grip that is left) or
// manual (full lock at any speed). Stability control brakes single wheels for a yaw moment.
//
// Bikes (eng_game's bikeTurn and wheelies): arcade riding, not the tyre model. The keys turn the bike
// at a rate (holding one keeps turning it; let go and it keeps pointing where it got to), on the bars'
// own curve up to a sideways pull of 1.1 g or the grip (half with the front wheel up); the nose
// follows the path and the lean is only drawn, so nothing slides. Wheelies: the bike and rider pivot
// about the rear tyre's contact patch, the drive lifting the front through the centre of mass's
// height and gravity holding it down, balanced so the front lifts at the acceleration engine_sim's
// wheelie control holds the bike to; past ~95 degrees it loops over (in drive that costs most of the
// speed, as in eng_game's Free Ride; the host applies it).
//
// What is drive's, not eng_game's:
// - the grip: mu is drive's surface (asphalt, gravel shoulder, grass) times the body's grip, the
//   axles also carry the body's downforce, and soft ground costs its rolling resistance;
// - engine_sim's hooks as drive already uses them, in place of eng_game's knocks on the speed:
//   wheelspin is engine_sim's own (tyreSlip: tractionPeak is the driven axles' grip, and a wheel
//   spinning past the curve's peak leaves its axle no cornering grip); traction control trims the fuel
//   (hostTrim, drive's slip controller, in src/dynamics.hpp) instead of cutting the pedal; the cornering drag, stability control's braked
//   wheel and the push lost to a slide are forces in drive.extraResist (eng_game gave them to the
//   grade or took them off the speed); the brakes are drive.P.brakeDecel, capped by the grip;
// - one step per chassis step (1 kHz) instead of eng_game's 8 sub-steps of a frame;
// - standing still (under 0.3 m/s) the tyres push nothing and the path is the nose's (eng_game
//   always rolls; drive parks).
//
// Conventions: eng_game's, inside: angles grow turning RIGHT and lateral quantities are + to the
// right (hE = -yaw of drive). drive's (yaw 0 faces -z and grows turning left, + left) are only at
// the boundary: the readouts below.
#pragma once
#include "mathx.hpp"
#include "road.hpp"

// what the tyres are on (drive's): its grip, and the extra rolling resistance of soft ground
enum class surface { asphalt, gravel, grass };
inline double surfaceGrip(surface s) { return s == surface::asphalt ? 1.0 : s == surface::gravel ? 0.70 : 0.55; }
inline double surfaceRolling(surface s) { return s == surface::asphalt ? 0.0 : s == surface::gravel ? 0.02 : 0.07; }

struct handlingParams {
    double wheelbase = 2.7;
    double frontW = 0.55;      // share of the weight on the front axle, at rest
    double cogH = 0.5;         // m above the road
    double slipPeak = 0.12;    // rad: the tyres' peak (more is a slide)
    double driveFront = 0.0;   // share of the drive on the front axle (eng_game: fwd 1, rwd 0, awd 1 - awdRear)
    double brakeFront = 0.65;  // share of the braking on the front axle
    double rearGrip = 1.25;    // the rear tyres' sideways grip against the front's (understeer at the limit)
    double gripScale = 1.0;    // the body's tyres (drive's)
    double downforce = 0.0;    // N per (m/s)^2 (drive's)
    double fullLock = 0.6;     // rad at the road wheel
    bool bike = false;         // eng_game's arcade bike instead of the two axles
    double wheelieLift = 0.0;  // m/s^2: where the front lifts (engine_sim's wheelieAccel; 0: eng_game's 1.05 g)
    double slipStiffness = 25.0;  // engine_sim's curve: N per unit slip ratio per N of the peak / mu (drive's;
                                  // the push peaks near 10 % slip and falls to ~70 % spinning freely)
    static constexpr double ESC_POWER = 2.0;  // stability control's yaw moment against its usual one-wheel braking
};

class handling {
public:
    handlingParams P;
    // settings
    bool manualSteer = false, stabilityControl = true;

    // state (eng_game's convention: + right)
    double x = 0.0, z = 0.0;       // centre of mass on the ground plane (drive's world)
    double psi = 0.0, yaw = 0.0;   // path and body headings, + turning right (= -drive yaw)
    double yawRate = 0.0;
    double steerIn = 0.0, steerAng = 0.0;
    double slipF = 0.0, slipR = 0.0;
    double aLong = 0.0, aLat = 0.0;  // m/s^2: along (filtered) and across the path (+ right)
    double keyGrip = -1.0;
    double gripUse = 0.0, slide = 0.0, mu = 1.0;
    double rearUse = 0.0, frontUse = 0.0;
    double gripUsed = 0.0;  // the driven axles' grip used, along and across (1: all of it)
    bool sliding = false, drifting = false, wheelspin = false, escActive = false, tailOut = false;
    // a bike: the lean (drawn only, rad, + left: drive's sign, as eng_game's), the wheelie (the front's
    // lift about the rear patch, rad) and its rate; looped: it went over this step (for the host)
    double lean = 0.0, wheelie = 0.0, wheelieRate = 0.0;
    bool looped = false;
    double aMeas = 0.0, vPrev = 0.0;  // the acceleration along the path, measured from the speed (eng_game's)
    double s = 0.0, lateral = 0.0;
    surface ground = surface::asphalt;
    // for engine_sim, after each step
    double resist = 0.0;           // N for drive.extraResist
    double tractionPeak = 1e9, tractionStiffness = 2e5;
    double brakeDecel = 8.0;       // m/s^2 for drive.P.brakeDecel

    void placeOnRoad(const road &rd, double sAt, double offset) {
        roadSample c = rd.at(sAt);
        x = c.x + offset * std::cos(c.heading);
        z = c.z - offset * std::sin(c.heading);
        yaw = psi = -c.heading;
        yawRate = steerIn = steerAng = slipF = slipR = aLat = 0.0;
        sliding = drifting = wheelspin = false;
        lean = wheelie = wheelieRate = 0.0;
        keyGrip = -1.0;
        s = sAt;
        lateral = offset;
    }
    void stop() { yawRate = aLat = lean = wheelie = wheelieRate = 0.0; psi = yaw; }

    float wheelbase() const { return static_cast<float>(P.wheelbase); }
    // the body's angle off its path (+: the nose to the right of where it is going)
    double bodySlip() const { return std::atan2(std::sin(yaw - psi), std::cos(yaw - psi)); }
    // the sideways grip the tyres have left: the friction circle, mu * g, less what braking or
    // accelerating uses (less again while sliding)
    double availGrip() const {
        double muG = mu * 9.81;
        double avail = std::sqrt(std::max(muG * muG - aLong * aLong, 0.0));
        if (sliding) avail *= 0.85;
        return std::max(avail, 0.2 * muG);  // some steering is always left
    }
    // the most front-wheel angle the keys give at speed v (assisted: just inside the grip there is, as
    // the driver last felt it; manual: full lock)
    double steerLock(double v) const {
        double lock = P.fullLock;
        if (manualSteer) return lock;
        double grip = keyGrip > 0.0 ? keyGrip : availGrip();
        double aKeys = (sliding ? 0.8 : 0.92) * grip;
        // the path's curve, plus (drive's addition) the front's slip angle beyond the rear's at that
        // pull: the rears grip rearGrip times more, so the fronts slip further for it. eng_game's lock
        // was the curve's alone, which at drive's speeds (a 1 km bend at 240 km/h) gave full keys only
        // ~0.3 g. Each axle carries its share of the pull, so each works at aKeys / its own grip
        const double use = std::min(aKeys / std::max(mu * 9.81, 0.1), 1.0);
        const double extra = P.slipPeak * ((1.0 - std::sqrt(1.0 - use)) - (1.0 - std::sqrt(1.0 - use / P.rearGrip)));
        return std::min(lock, std::atan(P.wheelbase * aKeys / std::max(v * v, 1.0)) + extra);
    }
    // a bike: rad/s that full steering turns it at speed sp (the bars' curve, or the pull it may have)
    double bikeTurnMax(double sp) const {
        const double aMax = std::min(BIKE_TURN_G, mu) * 9.81 * (wheelie > 0.05 ? 0.5 : 1.0);
        return std::min(sp * std::tan(P.fullLock) / P.wheelbase, aMax / std::max(sp, 0.5));
    }
    static constexpr double BIKE_TURN_G = 1.1;    // the most sideways pull, x g
    static constexpr double BIKE_MAX_LEAN = 0.8;  // rad (~45 degrees): the most it is drawn leaned
    static constexpr double WHEELIE_COG_H = 0.70; // m: bike and rider's centre of mass above the road
    static constexpr double WHEELIE_LOOP = 95.0 * 3.14159265358979 / 180.0;  // rad: past this it is over
    // the understeer gradient at small pulls (rad of steer per g), from the same tyre curve
    double understeer() const { return P.slipPeak * 0.5 * (1.0 - 1.0 / P.rearGrip) / std::max(mu, 0.1); }

    // drive's readouts (yaw grows turning left, lateral + left)
    double driveYaw() const { return -yaw; }
    double drivePath() const { return -psi; }
    double driveYawRate() const { return -yawRate; }
    double driveSteer() const { return -steerAng; }
    double driveLatAccel() const { return -aLat; }
    double sideslip() const { return bodySlip(); }  // + : moving to the left of the nose (drive's sign)

    // one step. v: engine_sim's signed speed along the path; mass in kg; input -1..1 (+ left, drive's);
    // accel: engine_sim's acceleration (drive.accel); tyreForce: what its driven tyres push with (N);
    // slipRatio: theirs; braking: the brake is held; baseBrake: engine_sim's own brakeDecel figure
    void step(double dt, double v, double mass, double input, const road &rd, double accel, double tyreForce,
              double slipRatio, bool braking, double baseBrake) {
        const double g = 9.81;
        const double sp = std::fabs(v);

        // where we are, and on what: drive's grip
        roadPoint here = rd.closest(x, z, s, 8.0);
        s = here.s;
        lateral = here.lateral;
        double off = std::fabs(lateral);
        ground = off <= road::LANE ? surface::asphalt : off <= road::LANE + road::SHOULDER ? surface::gravel : surface::grass;
        mu = surfaceGrip(ground) * P.gripScale;

        // the brakes, eng_game's: engine_sim's made 30 % stronger, capped by the grip (never below 0.8's)
        brakeDecel = std::min(1.3 * baseBrake, 0.95 * std::max(mu, 0.8) * g);
        aLong += (std::clamp(accel, -30.0, 30.0) - aLong) * std::min(1.0, dt / 0.12);
        if (dt > 0.0) aMeas += (std::clamp((v - vPrev) / dt, -40.0, 40.0) - aMeas) * std::min(1.0, dt / 0.12);
        vPrev = v;

        // the keys are on/off: the steering turns in at a finite rate and comes back faster
        const double goal = -input;
        bool easing = goal * steerIn < 0.0 || std::fabs(goal) < std::fabs(steerIn);
        double rate = P.bike ? (easing ? 12.0 : 7.0) : (easing ? 8.0 : 4.0);  // a bike's quicker
        steerIn += std::clamp(goal - steerIn, -rate * dt, rate * dt);

        resist = surfaceRolling(ground) * mass * g;  // soft ground (drive's)
        double drag = P.bike ? bikeTurn(dt, v, sp, mass, slipRatio) : carTurn(dt, v, sp, mass, tyreForce, slipRatio, braking);
        looped = false;
        if (P.bike) wheelies(dt);

        // keep the angles within a turn (the body's heading moves with the path's)
        if (std::fabs(psi) > PI) {
            double turn = (psi > 0.0 ? 2.0 : -2.0) * PI;
            psi -= turn;
            yaw -= turn;
        }
        // move along the path (drive's world: forward is (sin h, -cos h) for h = -yaw)
        x += v * std::sin(psi) * dt;
        z -= v * std::cos(psi) * dt;

        // the squeal and the scrub: a little near the peak, fully past it
        double slideGoal = sp > 6.0 ? std::clamp((gripUse - 0.8) / 0.2, 0.0, 1.0) * 0.35 + (sliding ? 0.65 * std::min(1.0, gripUse - 0.8) : 0.0) : 0.0;
        if (wheelspin) slideGoal = std::max(slideGoal, 0.6);
        slide += (slideGoal - slide) * std::min(1.0, dt * 10.0);
        // the cornering drag (eng_game's equivalent grade) as a force against the motion
        resist += mass * (drag + (0.03 + 0.2 * slide) * std::fabs(aLat));
    }

    // the ground's height under a point of the car (offsets in m: right, forward), on the road or the land
    double groundAt(const road &rd, double right, double forward) const {
        const double h = driveYaw();
        double px = x + right * std::cos(h) - forward * std::sin(h);
        double pz = z - right * std::sin(h) - forward * std::cos(h);
        return rd.closest(px, pz, s, 6.0).y;
    }

private:
    // the tyres' sideways force for a slip angle, per unit mass, toward -slip: rising to `cap` at the
    // peak slip angle and falling to 90 % of it well past (a sliding tyre grips a little less)
    double tyre(double slip, double cap) const {
        double xx = std::fabs(slip) / P.slipPeak;
        double f = xx < 1.0 ? xx * (2.0 - xx) : 1.0 - 0.1 * std::min(1.0, (xx - 1.0) / 2.0);
        return (slip > 0.0 ? -1.0 : 1.0) * cap * f;
    }

    // a bike: eng_game's arcade steering (see the top); returns no drag
    double bikeTurn(double dt, double v, double sp, double mass, double slipRatio) {
        const double g = 9.81, L = P.wheelbase, vt = std::max(sp, 0.5);
        // engine_sim's rear wheel may push up to mu times all the weight: under power the load goes back
        // until, at the wheelie, the rear carries it all. (Its load as it builds would be a trap: a tyre
        // spinning from a standstill pushes less, so the load never comes back to it. eng_game's bikes
        // cannot spin at all; here, on asphalt the wheelie comes first, and loose ground still spins it)
        const double gEff = g + P.downforce * v * v / std::max(mass, 1.0);
        tractionPeak = std::max(mu * gEff * mass, 1.0);
        tractionStiffness = P.slipStiffness * tractionPeak / std::max(mu, 0.05);
        const double Cx = 1.6, kappaPeak = std::tan(PI / (2.0 * Cx)) * Cx * mu / P.slipStiffness;
        wheelspin = std::fabs(slipRatio) > 1.05 * kappaPeak && sp > 0.5;
        // + to the rider's right; reversing turns the path the other way
        double turn = steerIn * bikeTurnMax(sp) * (v < 0.0 ? -1.0 : 1.0);
        if (sp < 0.3) turn = 0.0;
        psi += turn * dt;
        yaw = psi;
        yawRate = turn;
        aLat = v * turn;
        steerAng = std::clamp(std::atan(L * turn / (v < 0.0 ? -vt : vt)), -P.fullLock, P.fullLock);
        // leaned into the turn as far as the pull needs (drawn only)
        const double leanGoal = -std::clamp(std::atan(aLat / g), -BIKE_MAX_LEAN, BIKE_MAX_LEAN);
        lean += (leanGoal - lean) * std::min(1.0, dt * 10.0);
        slipF = slipR = gripUse = 0.0;
        sliding = drifting = escActive = tailOut = false;
        return 0.0;
    }

    // a bike's wheelies (eng_game's, see the top). The drive's acceleration lifts the front through the
    // centre of mass's height, gravity holds it down through its distance ahead of the rear patch
    void wheelies(double dt) {
        const double g = 9.81, h = WHEELIE_COG_H, lift = P.wheelieLift > 0.0 ? P.wheelieLift : 1.05 * g, b = h * lift / g;
        const double inertia = b * b + h * h + 0.6;  // about the patch, per kg (gyration ~0.75 m: bike, rider, spinning rear wheel)
        const double c = std::cos(wheelie), sn = std::sin(wheelie);
        const double moment = aMeas * (h * c + b * sn) - g * (b * c - h * sn);  // per kg, nose up
        const double acc = (moment - 2.0 * wheelieRate) / inertia;  // damped by the rider's body and the suspension
        if (wheelie <= 0.0 && acc <= 0.0) {
            // on both wheels: a hard landing bounces a little
            wheelieRate = wheelieRate < -1.5 ? wheelieRate * -0.15 : 0.0;
            wheelie = 0.0;
        } else {
            wheelieRate += acc * dt;
            wheelie = std::max(0.0, wheelie + wheelieRate * dt);
            if (wheelie <= 0.0) wheelieRate = wheelieRate < -1.5 ? wheelieRate * -0.15 : 0.0;
        }
        if (wheelie > WHEELIE_LOOP) {
            looped = true;
            wheelie = wheelieRate = 0.0;  // the host takes most of the speed; back on both wheels
        }
    }

    // the two axles; returns the tyres' drag along the path (m/s^2)
    double carTurn(double dt, double v, double sp, double mass, double tyreForce, double slipRatio, bool braking) {
        const double g = 9.81;
        double avail = availGrip();
        // the driver feels the grip change over ~0.3 s; a slide is felt at once (and eased off)
        if (keyGrip <= 0.0 || sliding) keyGrip = std::min(keyGrip > 0.0 ? keyGrip : avail, avail);
        keyGrip += (avail - keyGrip) * std::min(1.0, dt / 0.3);
        double lockNow = steerLock(v);
        // opposite lock: steering against a slide (toward the path) gets as much as the slide's angle
        // and a little more, to catch it
        double slipNow = bodySlip();
        if (steerIn * slipNow < 0.0) lockNow = std::max(lockNow, std::min(P.fullLock, std::fabs(slipNow) + 0.05));
        steerAng = steerIn * lockNow;

        // the axles: where the centre of mass sits between them, and the loads on them (per unit mass,
        // the downforce's included)
        const double L = P.wheelbase, b = P.frontW * L, a = L - b;  // a: centre of mass to the front axle, b: to the rear
        const double k2 = 0.9 * a * b;                              // yaw inertia / mass
        const double gEff = g + P.downforce * v * v / std::max(mass, 1.0);
        const double muG = mu * g;
        const double aL = std::clamp(aLong, -muG, muG);
        const double nF = std::max(0.0, gEff * b / L - aL * P.cogH / L), nR = std::max(0.0, gEff * a / L + aL * P.cogH / L);
        // what each axle passes along the road: engine_sim's tyre force on the driven wheels (by the
        // drive's split) and the brakes (by the bias)
        const double df = P.driveFront;
        const double push = tyreForce / std::max(mass, 1.0);
        const double brakeA = braking && sp > 0.05 ? brakeDecel : 0.0;
        const double driveF = push * df, driveR = push * (1.0 - df);
        double fxF = std::fabs(driveF - brakeA * P.brakeFront), fxR = std::fabs(driveR - brakeA * (1.0 - P.brakeFront));
        // engine_sim's driven wheels may push up to their axle's grip (the drive comes first, the
        // cornering gets what is left: eng_game's friction circle)
        if (df >= 0.999) tractionPeak = mu * nF * mass;
        else if (df <= 0.001) tractionPeak = mu * nR * mass;
        else tractionPeak = std::min(mu * nF / df, mu * nR / (1.0 - df)) * mass;
        tractionPeak = std::max(tractionPeak, 1.0);
        tractionStiffness = P.slipStiffness * tractionPeak / std::max(mu, 0.05);
        // wheelspin: past the curve's peak the spinning axle's grip all goes along the road (no
        // cornering left), fully by twice the peak slip
        const double Cx = 1.6, kappaPeak = std::tan(PI / (2.0 * Cx)) * Cx * mu / P.slipStiffness;
        const double spinning = std::clamp(std::fabs(slipRatio) / kappaPeak - 1.0, 0.0, 1.0);
        wheelspin = spinning > 0.05 && sp > 0.5;
        if (df > 0.001) fxF = std::max(fxF, spinning * mu * nF);
        if (df < 0.999) fxR = std::max(fxR, spinning * mu * nR);
        auto sideCap = [&](double n, double fx) { double m = mu * n; return std::sqrt(std::max(m * m - fx * fx, 0.01 * m * m)); };
        const double capF = sideCap(nF, fxF), capR = P.rearGrip * sideCap(nR, fxR);
        double lastFF = 0.0, lastFR = 0.0;

        // stability control: braking single wheels gives a yaw moment that keeps the body turning with
        // its path, so the tail can't run away
        const bool esc = stabilityControl && v > 6.0;
        const double escMax = P.ESC_POWER * 0.35 * mu * g * 0.8 / k2;
        const double vt = std::max(sp, 0.5);
        const double vs = v < 0.0 ? -vt : vt;  // signed: a sideways pull turns the path the other way reversing
        const double lowS = std::clamp((sp - 1.5) / 3.0, 0.0, 1.0);  // 0: walking pace, the car follows its wheels
        double escUse = 0.0, aPerp = 0.0, aAlong = 0.0;
        {
            const double h = dt;
            const double cd = std::cos(steerAng), sd = std::sin(steerAng);
            const double beta = bodySlip();
            const double u = v * std::cos(beta), w = -v * std::sin(beta);  // the body's forward and rightward speeds
            const double uu = std::max(std::fabs(u), 2.0);
            const double dirU = u >= 0.0 ? 1.0 : -1.0;
            slipF = std::atan2(w + a * yawRate, uu) - steerAng * dirU;
            slipR = std::atan2(w - b * yawRate, uu);
            double fF = tyre(slipF, capF), fR = tyre(slipR, capR);
            lastFF = fF;
            lastFR = fR;
            if (sp < 0.3) fF = fR = 0.0;  // standing: nothing to push
            const double fy = fF * cd + fR;               // sideways on the body
            double rdot = (a * fF * cd - b * fR) / k2;    // turning it
            if (esc) {
                double pathRate = fy * std::cos(beta) / vt;
                double e = std::clamp(-3.0 * (yawRate - pathRate) - 4.0 * beta, -escMax, escMax);
                if (std::fabs(beta) > 0.03 || std::fabs(yawRate - pathRate) > 0.1) {
                    rdot += e;
                    escUse += std::fabs(e) / escMax;
                }
            }
            const double cb = std::cos(beta), sb = std::sin(beta);
            const double perp = fy * cb, along = -fy * sb - fF * sd * cb;  // across and along the path
            psi += perp / vs * h;
            yawRate += rdot * h;
            if (lowS < 1.0) {
                // at a walking pace the slip angles mean little: the body turns with its wheels and the
                // path follows the body
                double rk = sp * std::tan(steerAng) / L * dirU;
                yawRate = lowS * yawRate + (1.0 - lowS) * rk;
                psi += bodySlip() * (1.0 - lowS) * std::min(1.0, h * 10.0);
            }
            yaw += yawRate * h;
            aPerp = perp;
            aAlong = along;
        }
        // the engine pushes along the nose (in reverse, towards the tail), but the simulation puts its
        // drive along the path: with the body off its path the push's sideways part turns the path
        // toward where the engine pushes (power holds a drift) and the rest of it goes. (eng_game did
        // this driving forwards only; drive does it in reverse too, or a car spun round while reversing
        // went on being pushed along its path, nose first, by the reverse gear)
        {
            const double beta = bodySlip();
            const double p = std::clamp(push, -mu * gEff, mu * gEff);
            if (p * v > 0.0 && sp > 0.5 && std::fabs(beta) > 0.02) {
                psi += p * std::sin(beta) / v * dt;
                resist += mass * std::fabs(p) * (1.0 - std::cos(beta));
                aPerp += p * std::sin(beta);
            }
            // stopped (or with the nose the wrong way at a crawl): it sets off along the nose
            if (sp < 0.3 || (sp < 0.8 && std::cos(beta) < 0.0)) psi = yaw;
        }
        aLat = aPerp;
        escActive = escUse > 0.05;
        if (escUse > 0.0 && sp > 1.0) resist += mass * 0.35 * mu * g * escUse;  // the braked wheel
        // the driven axles' grip used, along and across together (the friction circle)
        rearUse = std::hypot(std::max(0.0, driveR), lastFR) / std::max(P.rearGrip * mu * nR, 0.1);
        frontUse = std::hypot(std::max(0.0, driveF), lastFF) / std::max(mu * nF, 0.1);
        // how hard the tyres work: the larger slip angle against their peak
        gripUse = std::max(std::fabs(slipF), std::fabs(slipR)) / P.slipPeak;
        if (!sliding && gripUse > 1.05 && sp > 8.0) sliding = true;  // (not the scrub of full lock at a crawl)
        else if (sliding && (gripUse < 0.9 || sp < 6.0)) sliding = false;
        drifting = sp > 5.0 && std::fabs(bodySlip()) > 0.12;

        // for traction control (in src/dynamics.hpp: eng_game cut the pedal at once, but drive's fuel
        // trim acts a combustion late, so drive's slip controller runs it, told what eng_game watched):
        // how much of the driven axles' grip is used, and the tail stepping out under power
        gripUsed = std::max(driveR > 0.2 ? rearUse : 0.0, driveF > 0.2 ? frontUse : 0.0);
        tailOut = df < 0.999 && std::fabs(slipR) > 1.05 * P.slipPeak && driveR > 0.3;
        return std::max(0.0, -aAlong);
    }
};
