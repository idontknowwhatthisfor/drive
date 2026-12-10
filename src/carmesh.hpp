// the car: a procedural low-poly body, its shape picked from the engine it carries (a hatchback for
// the small inline-4, a saloon, a front-engined coupe, a mid-engined supercar, an open-wheeler), and
// four wheels that spin, steer and ride the ground on visual suspension. No external assets.
//
// Car space: x right, y up, -z forward, origin on the ground under the centre of mass.
//
// The body is lofted through a few cross-sections along its length: each a hexagon from the sills up
// the sides to the belt line, then in to the roof (the cabin) or the bonnet and deck. Side faces above
// the belt line are glass where the section has a cabin, top faces where they slope steeply (the
// windscreen and rear window).
//
// A bike (any engine engine_sim marks as one) is built of boxes and beams instead: wheels in line,
// the engine, tank, seat and tail, forks and bars, and a rider (crouched on a sport bike, upright on
// the cruiser and the underbone). Its lean and its wheelies are drawn by the body's matrix (drive.cpp).
#pragma once
#include "mesh.hpp"
#include "renderer.hpp"
#include "scenery.hpp"  // scenery::outward
#include <src/engine_type.hpp>  // engine_sim's
#include <string>

enum class bodyStyle { hatch, saloon, coupe, supercar, openWheel, bike };
enum class bikeKind { sport, cruiser, underbone };

struct carShape {
    bodyStyle style = bodyStyle::saloon;
    const char *styleName = "saloon";
    float length = 4.45f, width = 1.80f, height = 1.42f;
    float wheelbase = 2.63f, track = 1.55f, wheelRadius = 0.32f, wheelWidth = 0.24f;
    float frontShare = 0.55f;  // of the overhangs, the front's
    bool midEngine = false;
    float driveFront = 0.f;  // share of the drive at the front wheels: 0 rear-, 1 front-, between all-wheel drive
    float weightFront = 0.55f;  // share of the weight on the front wheels
    float grip = 1.f;           // the tyres' grip relative to an ordinary road tyre
    float downforce = 0.f;      // N per (m/s)^2
    vec3 paint = {0.55f, 0.06f, 0.04f};
    bool bike = false;
    bikeKind kind = bikeKind::sport;
    vec3 trim = {0.9f, 0.9f, 0.92f};  // a bike's second colour
    // cross-sections: where along the body (0 nose .. 1 tail), half-width (of width / 2), sill height
    // (m), belt and roof heights (of height), the cabin's or deck's half-width (of width / 2)
    struct station {
        float t, w, sill, belt, roof, cabin;
    };
    std::vector<station> stations;
    int screenBase = 2;  // the station at the windscreen's foot (for the bonnet camera)

    // car space has its origin under the centre of mass, cgZ behind the middle of the wheelbase
    float cgZ() const { return wheelbase * (0.5f - weightFront); }
    float frontZ() const { return -wheelbase * 0.5f - (length - wheelbase) * frontShare - cgZ(); }
    float zAt(float t) const { return frontZ() + t * length; }
    float frontAxleZ() const { return -wheelbase * 0.5f - cgZ(); }
    float rearAxleZ() const { return wheelbase * 0.5f - cgZ(); }
    // a bike's rider: the hip (on the seat), the shoulders' height and how far forward they lean
    vec3 riderHip() const {
        float zF = frontAxleZ();
        return kind == bikeKind::sport ? vec3{0.f, 0.90f, zF + 0.95f}
             : kind == bikeKind::cruiser ? vec3{0.f, 0.78f, zF + 1.05f} : vec3{0.f, 0.82f, zF + 0.80f};
    }
    vec3 riderShoulder() const {
        float lean = kind == bikeKind::sport ? 0.95f : kind == bikeKind::cruiser ? 0.08f : 0.25f;  // rad forward from upright
        return riderHip() + vec3{0.f, 0.55f * std::cos(lean), -0.55f * std::sin(lean)};
    }
    vec3 barEnd(float side) const {
        float zF = frontAxleZ();
        return kind == bikeKind::sport ? vec3{side * 0.30f, 0.92f, zF + 0.40f}
             : kind == bikeKind::cruiser ? vec3{side * 0.42f, 1.12f, zF + 0.45f} : vec3{side * 0.34f, 1.00f, zF + 0.30f};
    }

    // where the engine sits, and the sound sources (car space, m)
    vec3 enginePos() const {
        if (bike) return {0.f, 0.45f, (frontAxleZ() + rearAxleZ()) * 0.5f - 0.05f};
        if (style == bodyStyle::openWheel) return {0.f, 0.32f, 0.55f - cgZ()};
        if (midEngine) return {0.f, 0.48f, wheelbase * 0.5f - 0.85f - cgZ()};
        return {0.f, 0.62f, -wheelbase * 0.5f + 0.15f - cgZ()};
    }
    vec3 tailpipe() const {
        float zt = zAt(1.f);
        if (bike) return {0.18f, kind == bikeKind::sport ? 0.55f : 0.38f, rearAxleZ() + (kind == bikeKind::sport ? 0.05f : 0.25f)};
        if (style == bodyStyle::openWheel) return {0.f, 0.48f, zt - 0.10f};
        return {0.25f, std::max(0.22f, stations.back().sill + 0.02f), zt + 0.02f};
    }
    // the headlamps (side 0 left, 1 right), where the body draws them
    vec3 lampPos(int side) const {
        if (bike) return {0.f, kind == bikeKind::cruiser ? 0.98f : 0.86f, frontAxleZ() + 0.02f};
        const station &n = stations[1];
        float yf = (n.belt * height + n.sill) * 0.5f + 0.095f;
        if (style == bodyStyle::openWheel) yf = 0.45f;
        return {(side ? 1.f : -1.f) * width * 0.5f * 0.70f, yf, zAt(0.f) - 0.05f};
    }
    // the bonnet camera: just above the bonnet at the windscreen's foot, on the centre line
    vec3 bonnetEye() const {
        if (bike) return riderShoulder() + vec3{0.f, 0.22f, -0.10f};  // the rider's eyes
        const station &s = stations[static_cast<std::size_t>(screenBase)];
        return {0.f, s.roof * height + 0.30f, zAt(s.t) + 0.15f};
    }
};

// a bike's shape: a sport bike, the cruiser (the Road Glide) or the underbone (the MX King). Generic
// proportions, not models of the real bikes. The weight on the front from eng_game's chassisFor
inline carShape bikeShape(const std::string &id, const drivetrainParams &d) {
    auto is = [&](const char *p) { return id.rfind(p, 0) == 0; };
    carShape c;
    c.style = bodyStyle::bike;
    c.bike = true;
    c.wheelRadius = static_cast<float>(d.wheelRadius);
    c.driveFront = 0.f;
    c.track = 0.30f;  // the ground is felt under both sides of each tyre (the wheels are drawn in line)
    c.frontShare = 0.55f;
    if (is("road-glide")) {
        c.kind = bikeKind::cruiser, c.styleName = "cruiser";
        c.length = 2.60f, c.width = 0.95f, c.height = 1.40f, c.wheelbase = 1.63f, c.wheelWidth = 0.20f, c.weightFront = 0.45f;
        c.paint = {0.10f, 0.11f, 0.13f}, c.trim = {0.70f, 0.70f, 0.72f};
    } else if (is("mxking")) {
        c.kind = bikeKind::underbone, c.styleName = "underbone";
        c.length = 1.95f, c.width = 0.70f, c.height = 1.08f, c.wheelbase = 1.25f, c.wheelWidth = 0.12f, c.weightFront = 0.42f;
        c.paint = {0.62f, 0.04f, 0.04f}, c.trim = {0.90f, 0.90f, 0.92f};
    } else {
        c.kind = bikeKind::sport, c.styleName = "sport bike";
        c.length = 2.08f, c.width = 0.75f, c.height = 1.15f, c.wheelbase = 1.43f, c.wheelWidth = 0.19f, c.weightFront = 0.52f;
        // a colour each: tones of their own, no liveries
        c.paint = is("s1000rr") ? vec3{0.85f, 0.86f, 0.88f} : is("h2") ? vec3{0.06f, 0.07f, 0.08f}
                : is("zx10r") ? vec3{0.20f, 0.55f, 0.05f} : is("rsv4") ? vec3{0.08f, 0.08f, 0.09f}
                : is("f4rr") ? vec3{0.55f, 0.04f, 0.05f} : vec3{0.70f, 0.03f, 0.02f};
        c.trim = is("s1000rr") ? vec3{0.05f, 0.18f, 0.55f} : is("h2") ? vec3{0.55f, 0.56f, 0.58f}
               : is("rsv4") ? vec3{0.65f, 0.05f, 0.04f} : vec3{0.85f, 0.85f, 0.87f};
    }
    // the tyres: eng_game's (tyreGrip, with its 1.25 boost): sport tyres 1.5, the others 1.25. The rear's
    // peak (mu g) has to stand clear of where the front lifts (~1.05 g), or a bike spins instead of wheelieing
    c.grip = c.kind == bikeKind::sport ? 1.5f : 1.25f;
    return c;
}

// the body that goes with an engine: by its id, else from its drag area
inline carShape shapeFor(const engineType &t, const drivetrainParams &d) {
    std::string id = t.id;
    if (t.bike) return bikeShape(id, d);
    auto is = [&](const char *p) { return id.rfind(p, 0) == 0; };
    carShape c;
    if (is("inline4")) c.style = bodyStyle::hatch;
    else if (is("rs3")) c.style = bodyStyle::saloon;
    else if (is("mustang") || is("rb26") || is("lfa")) c.style = bodyStyle::coupe;
    else if (is("laferrari") || is("agera")) c.style = bodyStyle::supercar;
    else if (is("ca2006")) c.style = bodyStyle::openWheel;
    else c.style = d.cdA > 1.0 ? bodyStyle::openWheel : d.cdA < 0.62 ? bodyStyle::supercar : bodyStyle::saloon;
    c.wheelRadius = static_cast<float>(d.wheelRadius);
    // which wheels it drives: the small hatchback the front, the quattro and the RB26 (all-wheel drive
    // that favours the rear) all four, everything else the rear
    c.driveFront = is("inline4") ? 1.f : is("rs3") ? 0.5f : is("rb26") ? 0.35f : 0.f;

    switch (c.style) {
    case bodyStyle::hatch:
        c.styleName = "hatchback";
        c.length = 4.00f, c.width = 1.70f, c.height = 1.52f, c.wheelbase = 2.53f, c.wheelWidth = 0.20f, c.frontShare = 0.58f;
        c.stations = {{0.00f, .86f, .30f, .26f, .29f, .80f}, {0.05f, .97f, .22f, .31f, .34f, .90f}, {0.24f, 1.f, .20f, .40f, .43f, .92f},
                      {0.47f, 1.f, .20f, .43f, 1.f, .80f},   {0.86f, 1.f, .20f, .45f, .97f, .80f},  {0.97f, .98f, .24f, .43f, .78f, .84f},
                      {1.00f, .93f, .32f, .38f, .64f, .84f}};
        c.paint = {0.05f, 0.18f, 0.45f};
        break;
    case bodyStyle::saloon:
        c.styleName = "saloon";
        c.length = 4.45f, c.width = 1.80f, c.height = 1.42f, c.wheelbase = 2.63f, c.wheelWidth = 0.24f, c.frontShare = 0.60f;
        c.stations = {{0.00f, .85f, .30f, .30f, .33f, .80f}, {0.05f, .97f, .22f, .36f, .40f, .90f}, {0.27f, 1.f, .20f, .44f, .48f, .92f},
                      {0.46f, 1.f, .20f, .46f, 1.f, .78f},   {0.72f, 1.f, .20f, .48f, .98f, .78f},  {0.86f, 1.f, .21f, .49f, .53f, .90f},
                      {0.97f, .98f, .24f, .48f, .53f, .90f}, {1.00f, .92f, .32f, .42f, .46f, .86f}};
        c.paint = {0.48f, 0.50f, 0.52f};
        break;
    case bodyStyle::coupe:
        c.styleName = "coupe";
        c.length = 4.70f, c.width = 1.88f, c.height = 1.33f, c.wheelbase = 2.72f, c.wheelWidth = 0.27f, c.frontShare = 0.55f;
        c.stations = {{0.00f, .84f, .28f, .28f, .31f, .78f}, {0.05f, .96f, .20f, .34f, .38f, .88f}, {0.36f, 1.f, .18f, .45f, .49f, .90f},
                      {0.54f, 1.f, .18f, .47f, 1.f, .74f},   {0.70f, 1.f, .18f, .49f, .97f, .74f},  {0.93f, .98f, .20f, .50f, .56f, .88f},
                      {1.00f, .92f, .30f, .45f, .49f, .86f}};
        c.paint = {0.75f, 0.42f, 0.03f};
        break;
    case bodyStyle::supercar:
        c.styleName = "supercar";
        c.length = 4.70f, c.width = 1.99f, c.height = 1.12f, c.wheelbase = 2.65f, c.wheelWidth = 0.30f, c.frontShare = 0.42f;
        c.midEngine = true;
        c.stations = {{0.00f, .80f, .20f, .27f, .29f, .70f}, {0.06f, .95f, .13f, .34f, .38f, .86f}, {0.25f, 1.f, .12f, .47f, .52f, .86f},
                      {0.42f, 1.f, .12f, .52f, 1.f, .66f},   {0.58f, 1.f, .12f, .56f, .96f, .66f},  {0.80f, 1.f, .12f, .62f, .68f, .84f},
                      {0.96f, .98f, .14f, .63f, .67f, .86f}, {1.00f, .94f, .22f, .57f, .61f, .86f}};
        c.paint = {0.62f, 0.03f, 0.02f};
        break;
    case bodyStyle::openWheel:
        c.styleName = "open-wheeler";
        c.length = 4.80f, c.width = 1.80f, c.height = 0.95f, c.wheelbase = 3.10f, c.wheelWidth = 0.36f, c.frontShare = 0.62f;
        c.midEngine = true;
        c.stations = {{0.00f, .10f, .10f, .20f, .22f, .08f}, {0.22f, .20f, .09f, .34f, .38f, .16f}, {0.40f, .30f, .07f, .44f, .50f, .24f},
                      {0.50f, .40f, .07f, .46f, .56f, .22f}, {0.62f, .80f, .07f, .44f, .52f, .56f}, {0.80f, .62f, .07f, .40f, .62f, .30f},
                      {1.00f, .26f, .12f, .34f, .38f, .22f}};
        c.screenBase = 2;
        c.paint = {0.85f, 0.85f, 0.88f};
        break;
    case bodyStyle::bike: break;  // (bikeShape)
    }
    // weight distribution and tyres: front-engined cars nose-heavy, mid-engined ones tail-heavy; the
    // sports cars on stickier tyres, the open-wheeler on slicks
    c.weightFront = c.midEngine ? 0.42f : c.style == bodyStyle::hatch ? 0.61f : c.style == bodyStyle::saloon ? 0.58f : 0.53f;
    c.grip = c.style == bodyStyle::openWheel ? 1.45f : c.style == bodyStyle::supercar ? 1.15f : c.style == bodyStyle::coupe ? 1.08f
             : c.style == bodyStyle::hatch ? 0.95f : 1.f;
    // downforce: the open-wheeler's wings carry about twice its weight at 250 km/h, the supercars a little
    c.downforce = c.style == bodyStyle::openWheel ? 2.6f : c.style == bodyStyle::supercar ? 0.25f : 0.f;
    // the tyres stand a little proud of the body (it has no wheel arches to show them in); the
    // open-wheeler's stand clear of it
    c.track = c.style == bodyStyle::openWheel ? 1.50f : c.width - 0.6f * c.wheelWidth;
    return c;
}

class carModel {
public:
    carShape shape;

    void init(const carShape &s) {
        shape = s;
        meshData b;
        if (s.bike) buildBike(b);
        else buildBody(b);
        body.upload(b);
        buildWheel();
    }

    // place: the body's model matrix (render-relative); wheels: each wheel's centre (render-relative,
    // front left, front right, rear left, rear right) and the matrix that orients it (yaw and the
    // ground's bank); roll: the wheels' spin angle; steer: the front wheels' angle (rad, > 0 left)
    // rollFront, rollRear: the axles' spin angles (a driven axle spins with its own speed when it slips)
    void draw(worldRenderer &ren, const mat4 &place, const vec3 (&wheelAt)[4], const mat4 &wheelTurn, float rollFront, float rollRear,
              float steer) const {
        ren.drawMesh(body, place);
        for (int k = 0; k < 4; k++) {
            mat4 turn = k < 2 ? rotateY(steer) : identity();
            ren.drawMesh(wheel, translate(wheelAt[k]) * wheelTurn * turn * rotateX(-(k < 2 ? rollFront : rollRear)));
        }
    }

    // a bike: place is the body's matrix (its lean and wheelie included); the wheels go with it, the
    // front one steered
    void drawBike(worldRenderer &ren, const mat4 &place, float rollFront, float rollRear, float steer) const {
        ren.drawMesh(body, place);
        const float R = shape.wheelRadius;
        ren.drawMesh(wheel, place * translate({0.f, R, shape.frontAxleZ()}) * rotateY(steer) * rotateX(-rollFront));
        ren.drawMesh(wheel, place * translate({0.f, R, shape.rearAxleZ()}) * rotateX(-rollRear));
    }

    // the wheels' centres in car space at rest
    vec3 wheelMount(int k) const {
        float x = shape.track * 0.5f * (k % 2 ? 1.f : -1.f), z = shape.wheelbase * 0.5f * (k < 2 ? -1.f : 1.f) - shape.cgZ();
        return {x, shape.wheelRadius, z};
    }

private:
    gpuMesh body, wheel;

    void buildBody(meshData &m) {
        const carShape &c = shape;
        const vec3 paint = c.paint, glass = {0.03f, 0.045f, 0.06f}, dark = {0.025f, 0.025f, 0.028f};
        // lamps: past 1 in every channel, so the shader lets them shine (their colour is the part past 1)
        const vec3 lamp = {1.95f, 1.92f, 1.80f}, tail = {1.55f, 1.02f, 1.02f};
        const bool open = c.style == bodyStyle::openWheel;
        const float hw = c.width * 0.5f;
        // a section's six corners, left sill round over the top to the right sill
        auto ring = [&](const carShape::station &s, vec3 (&p)[6]) {
            float z = c.zAt(s.t), w = s.w * hw, cw = s.cabin * hw, belt = s.belt * c.height, roof = s.roof * c.height;
            p[0] = {-w * 0.92f, s.sill, z};  // the sills tucked in under the sides
            p[1] = {-w, belt, z};
            p[2] = {-cw, roof, z};
            p[3] = {cw, roof, z};
            p[4] = {w, belt, z};
            p[5] = {w * 0.92f, s.sill, z};
        };
        auto cabin = [&](const carShape::station &s) { return !open && (s.roof - s.belt) * c.height > 0.25f; };
        for (std::size_t i = 0; i + 1 < c.stations.size(); i++) {
            const auto &sa = c.stations[i], &sb = c.stations[i + 1];
            vec3 a[6], b[6];
            ring(sa, a);
            ring(sb, b);
            vec3 inside = {0.f, (sa.sill + sa.belt * c.height) * 0.5f, (a[0].z + b[0].z) * 0.5f};
            float dz = b[0].z - a[0].z;
            float slope = std::fabs(sb.roof - sa.roof) * c.height / std::max(dz, 1e-3f);
            bool screen = !open && slope > 0.3f && std::max(sa.roof, sb.roof) * c.height > std::max(sa.belt, sb.belt) * c.height + 0.2f;
            for (int e = 0; e < 6; e++) {
                int f = (e + 1) % 6;
                vec3 col = paint;
                if (e == 5) col = dark;                                               // the underside
                else if ((e == 1 || e == 3) && cabin(sa) && cabin(sb)) col = glass;   // side windows
                else if (e == 2 && screen) col = glass;                               // windscreen, rear window
                else if ((e == 1 || e == 3) && screen) col = glass;                   // the screen's sides
                scenery::outward(m, a[e], a[f], b[f], inside, col);
                scenery::outward(m, a[e], b[f], b[e], inside, col);
            }
        }
        // the end caps: the nose and the tail (fans from their centres)
        for (bool front : {true, false}) {
            const auto &s = front ? c.stations.front() : c.stations.back();
            vec3 p[6];
            ring(s, p);
            vec3 mid = {0.f, (s.sill + s.roof * c.height) * 0.5f, p[0].z};
            vec3 inside = mid + vec3{0.f, 0.f, front ? 0.5f : -0.5f};
            for (int e = 0; e < 6; e++) scenery::outward(m, p[e], p[(e + 1) % 6], mid, inside, paint);
        }
        if (!open) {
            // lamps: a pair of thin boxes on the nose and the tail, and a dark grille between the front ones
            const auto &n = c.stations[1], &t = c.stations[c.stations.size() - 2];
            float zf = c.zAt(c.stations[0].t), zt = c.zAt(c.stations.back().t);
            float yf = (n.belt * c.height + n.sill) * 0.5f + 0.06f, yt = (t.belt * c.height + t.sill) * 0.5f + 0.08f;
            for (float sx : {-1.f, 1.f}) {
                float x0 = sx * hw * 0.55f, x1 = sx * hw * 0.85f;
                m.box({std::min(x0, x1), yf, zf + 0.02f}, {std::max(x0, x1), yf + 0.07f, zf + 0.12f}, lamp);
                m.box({std::min(x0, x1), yt, zt - 0.10f}, {std::max(x0, x1), yt + 0.08f, zt + 0.015f}, tail);
            }
            m.box({-hw * 0.42f, yf - 0.10f, zf - 0.005f}, {hw * 0.42f, yf + 0.02f, zf + 0.10f}, dark);
            // bumpers: dark bands across the nose and the tail, low down
            const auto &n0 = c.stations.front(), &t0 = c.stations.back();
            m.box({-n0.w * hw, n0.sill + 0.02f, zf - 0.03f}, {n0.w * hw, n0.sill + 0.14f, zf + 0.15f}, dark);
            m.box({-t0.w * hw, t0.sill + 0.02f, zt - 0.15f}, {t0.w * hw, t0.sill + 0.16f, zt + 0.03f}, dark);
            // mirrors
            const auto &s = c.stations[static_cast<std::size_t>(c.screenBase)];
            float zm = c.zAt(s.t) + 0.25f, ym = s.belt * c.height + 0.10f;
            for (float sx : {-1.f, 1.f}) {
                float x0 = sx * hw, x1 = sx * (hw + 0.16f);
                m.box({std::min(x0, x1), ym, zm}, {std::max(x0, x1), ym + 0.10f, zm + 0.12f}, paint);
            }
        } else {
            // wings, the driver's helmet, the roll hoop
            float zf = c.zAt(0.f), zt = c.zAt(1.f);
            m.box({-0.85f, 0.08f, zf - 0.05f}, {0.85f, 0.13f, zf + 0.45f}, dark);
            m.box({-0.86f, 0.08f, zf - 0.05f}, {-0.82f, 0.30f, zf + 0.45f}, paint);
            m.box({0.82f, 0.08f, zf - 0.05f}, {0.86f, 0.30f, zf + 0.45f}, paint);
            m.box({-0.48f, 0.80f, zt - 0.45f}, {0.48f, 0.84f, zt - 0.05f}, dark);
            m.box({-0.48f, 0.88f, zt - 0.40f}, {0.48f, 0.91f, zt - 0.12f}, dark);
            m.box({-0.50f, 0.30f, zt - 0.48f}, {-0.47f, 0.95f, zt - 0.02f}, paint);
            m.box({0.47f, 0.30f, zt - 0.48f}, {0.50f, 0.95f, zt - 0.02f}, paint);
            float zc = c.zAt(0.47f);
            scenery::blob(m, {0.f, 0.60f, zc}, {0.14f, 0.14f, 0.16f}, [](int) { return 1.f; }, {0.9f, 0.75f, 0.05f});
            m.box({-0.12f, 0.40f, zc + 0.22f}, {0.12f, 0.80f, zc + 0.36f}, dark);
        }
    }

    // an oriented box from a to b, w across and h thick (for frames, forks and the rider's limbs)
    static void beam(meshData &m, vec3 a, vec3 b, float w, float h, vec3 col) {
        vec3 d = b - a;
        vec3 side = std::fabs(d.x) > 0.9f * length(d) ? vec3{0.f, 1.f, 0.f} : vec3{1.f, 0.f, 0.f};
        vec3 u = normalize(cross(d, side)), v = normalize(cross(u, d));  // u, v across the beam
        vec3 hu = u * (h * 0.5f), hv = v * (w * 0.5f);
        vec3 p[8];
        for (int k = 0; k < 8; k++) p[k] = (k & 4 ? b : a) + (k & 1 ? hu : hu * -1.f) + (k & 2 ? hv : hv * -1.f);
        vec3 mid = (a + b) * 0.5f;
        const int f[6][4] = {{0, 1, 3, 2}, {4, 6, 7, 5}, {0, 4, 5, 1}, {2, 3, 7, 6}, {0, 2, 6, 4}, {1, 5, 7, 3}};
        for (const auto &q : f) {
            scenery::outward(m, p[q[0]], p[q[1]], p[q[2]], mid, col);
            scenery::outward(m, p[q[0]], p[q[2]], p[q[3]], mid, col);
        }
    }

    void buildBike(meshData &m) {
        const carShape &c = shape;
        const vec3 paint = c.paint, trim = c.trim, dark = {0.03f, 0.03f, 0.035f}, metal = {0.35f, 0.36f, 0.38f};
        const vec3 glass = {0.05f, 0.07f, 0.09f}, lamp = {1.95f, 1.92f, 1.80f}, tail = {1.55f, 1.02f, 1.02f};
        const vec3 suit = {0.08f, 0.08f, 0.10f}, suitTrim = trim, helmet = c.paint;
        const float R = c.wheelRadius, zF = c.frontAxleZ(), zR = c.rearAxleZ();
        const bool sport = c.kind == bikeKind::sport, cruiser = c.kind == bikeKind::cruiser, under = c.kind == bikeKind::underbone;
        // the forks (raked back from the front axle) and the head of the frame
        const vec3 head = {0.f, cruiser ? 0.98f : 0.90f, zF + (cruiser ? 0.42f : 0.33f)};
        for (float sx : {-1.f, 1.f}) beam(m, {sx * 0.09f, R, zF}, head + vec3{sx * 0.09f, 0.f, 0.f}, 0.05f, 0.05f, sport ? vec3{0.75f, 0.62f, 0.15f} : metal);
        // the swingarm and the frame down to it
        for (float sx : {-1.f, 1.f}) beam(m, {sx * 0.10f, R, zR}, {sx * 0.10f, R + 0.12f, zR - c.wheelbase * 0.42f}, 0.06f, 0.07f, under ? dark : metal);
        if (under) beam(m, head, {0.f, 0.35f, zF + 0.75f}, 0.10f, 0.10f, dark);  // the underbone itself
        // the engine
        const float zm = (zF + zR) * 0.5f;
        m.box({-0.17f, 0.22f, zm - 0.28f}, {0.17f, 0.60f, zm + 0.12f}, cruiser ? metal : dark);
        if (cruiser) for (float sx : {-1.f, 1.f}) beam(m, {sx * 0.10f, 0.45f, zm}, {sx * 0.24f, 0.80f, zm + (sx < 0 ? -0.18f : 0.10f)}, 0.14f, 0.14f, metal);  // the V's cylinders
        if (sport) {
            // fairing, screen, tank, seat, tail
            m.box({-0.19f, 0.50f, zF + 0.08f}, {0.19f, 0.95f, zF + 0.55f}, paint);
            m.box({-0.13f, 0.95f, zF + 0.22f}, {0.13f, 1.10f, zF + 0.42f}, glass);
            m.box({-0.21f, 0.42f, zF + 0.40f}, {0.21f, 0.70f, zF + 0.75f}, trim);  // the fairing's flanks
            m.box({-0.17f, 0.78f, zF + 0.55f}, {0.17f, 1.00f, zF + 0.92f}, paint);
            m.box({-0.14f, 0.84f, zF + 0.92f}, {0.14f, 0.90f, zR - 0.35f}, dark);
            m.box({-0.11f, 0.86f, zR - 0.40f}, {0.11f, 0.98f, zR + 0.12f}, paint);
            m.box({0.10f, 0.45f, zR - 0.50f}, {0.20f, 0.60f, zR}, metal);  // the silencer
        } else if (cruiser) {
            // the batwing fairing, the tank, a low seat, the bags
            m.box({-0.42f, 0.80f, zF + 0.30f}, {0.42f, 1.10f, zF + 0.55f}, paint);
            m.box({-0.30f, 1.10f, zF + 0.38f}, {0.30f, 1.22f, zF + 0.50f}, glass);
            m.box({-0.19f, 0.72f, zF + 0.55f}, {0.19f, 0.92f, zF + 0.98f}, paint);
            m.box({-0.20f, 0.68f, zF + 0.98f}, {0.20f, 0.76f, zR - 0.15f}, dark);
            for (float sx : {-1.f, 1.f}) m.box({sx < 0 ? -0.46f : 0.22f, 0.38f, zR - 0.35f}, {sx < 0 ? -0.22f : 0.46f, 0.75f, zR + 0.30f}, paint);
            m.box({-0.08f, 0.72f, zR + 0.10f}, {0.08f, 0.80f, zR + 0.38f}, paint);  // the rear fender
            for (float sx : {-1.f, 1.f}) beam(m, {sx * 0.22f, 0.30f, zm}, {sx * 0.24f, 0.34f, zR + 0.30f}, 0.09f, 0.09f, metal);  // the pipes
        } else {
            // the underbone: leg shield, step-through floor, a seat over the engine, a short tail
            m.box({-0.20f, 0.35f, zF + 0.38f}, {0.20f, 0.85f, zF + 0.50f}, paint);
            m.box({-0.15f, 0.30f, zF + 0.50f}, {0.15f, 0.36f, zm}, dark);
            m.box({-0.15f, 0.62f, zm - 0.05f}, {0.15f, 0.82f, zR - 0.05f}, trim);
            m.box({-0.14f, 0.82f, zm - 0.05f}, {0.14f, 0.89f, zR - 0.10f}, dark);
            m.box({-0.10f, 0.70f, zR - 0.10f}, {0.10f, 0.82f, zR + 0.20f}, paint);
            beam(m, {0.12f, 0.25f, zm}, {0.16f, 0.35f, zR + 0.10f}, 0.08f, 0.08f, metal);
        }
        // the front fender, the bars, the lamps
        m.box({-0.07f, R + 0.06f, zF - 0.25f}, {0.07f, R + 0.10f, zF + 0.20f}, sport ? paint : trim);
        beam(m, c.barEnd(-1.f), c.barEnd(1.f), 0.03f, 0.03f, dark);
        vec3 l = c.lampPos(0);
        m.box({-0.08f, l.y - 0.04f, l.z - 0.02f}, {0.08f, l.y + 0.04f, l.z + 0.03f}, lamp);
        float yt = sport ? 0.92f : cruiser ? 0.76f : 0.78f, zt = sport ? zR + 0.12f : zR + (cruiser ? 0.38f : 0.20f);
        m.box({-0.06f, yt - 0.02f, zt - 0.02f}, {0.06f, yt + 0.03f, zt + 0.015f}, tail);

        // the rider: legs to the pegs, the body, arms to the bars, the helmet
        const vec3 hip = c.riderHip(), sh = c.riderShoulder();
        for (float sx : {-1.f, 1.f}) {
            vec3 h = hip + vec3{sx * 0.11f, 0.f, 0.f};
            vec3 knee = sport ? vec3{sx * 0.20f, 0.72f, hip.z - 0.38f} : cruiser ? vec3{sx * 0.24f, 0.78f, hip.z - 0.50f}
                              : vec3{sx * 0.18f, 0.68f, hip.z - 0.40f};
            vec3 foot = sport ? vec3{sx * 0.19f, 0.36f, hip.z + 0.05f} : cruiser ? vec3{sx * 0.30f, 0.30f, hip.z - 0.75f}
                              : vec3{sx * 0.13f, 0.34f, hip.z - 0.42f};
            beam(m, h, knee, 0.14f, 0.15f, suit);
            beam(m, knee, foot, 0.11f, 0.12f, suit);
            vec3 shoulder = sh + vec3{sx * 0.18f, -0.04f, 0.f};
            beam(m, shoulder, c.barEnd(sx), 0.09f, 0.09f, suitTrim);
        }
        beam(m, hip, sh, 0.34f, 0.24f, suit);
        vec3 up = normalize(sh - hip);
        scenery::blob(m, sh + up * 0.20f + vec3{0.f, 0.02f, -0.04f}, {0.14f, 0.14f, 0.15f}, [](int) { return 1.f; }, helmet);
    }

    // a wheel: a 16-sided drum about x, the tread dark, the faces a lighter rim and darker tyre wall
    // in alternating spokes so the spin shows
    void buildWheel() {
        meshData w;
        const int N = 16;
        const float R = shape.wheelRadius, r = R * 0.68f, hw = shape.wheelWidth * 0.5f;
        for (int k = 0; k < N; k++) {
            float a0 = 2.f * PI * k / N, a1 = 2.f * PI * (k + 1) / N;
            vec3 p0 = {0.f, R * std::sin(a0), R * std::cos(a0)}, p1 = {0.f, R * std::sin(a1), R * std::cos(a1)};
            vec3 q0 = p0 * (r / R), q1 = p1 * (r / R);
            vec3 tread = {0.035f, 0.035f, 0.037f}, wall = {0.055f, 0.055f, 0.058f};
            vec3 rim = k % 4 < 2 ? vec3{0.55f, 0.55f, 0.57f} : vec3{0.12f, 0.12f, 0.13f};
            vec3 L = {-hw, 0.f, 0.f}, Rt = {hw, 0.f, 0.f};
            w.quad(p0 + L, p0 + Rt, p1 + Rt, p1 + L, tread);
            for (vec3 side : {Rt, L}) {
                vec3 in = side * 0.8f;  // the rim sits a little in from the tyre's wall
                scenery::outward(w, p0 + side, p1 + side, q1 + side, -side, wall);
                scenery::outward(w, p0 + side, q1 + side, q0 + side, -side, wall);
                scenery::outward(w, q0 + in, q1 + in, in, -side, rim);
            }
        }
        wheel.upload(w);
    }
};
