// the cameras, cycled with V:
//   - chase: behind and above the car, swinging round after it in corners rather than locked to it,
//     and widening a little with speed;
//   - bonnet: on the bonnet at the windscreen's foot, fixed to the body (it pitches and rolls with it);
//   - orbit: around the car at a distance and angle you set with the mouse (drag to turn, wheel to
//     zoom), turning with the car so it keeps its place relative to it.
// World positions in double; the frameView it makes is render-relative.
#pragma once
#include "mathx.hpp"
#include "renderer.hpp"
#include <functional>

// the car's pose for the camera: where it is (the ground under its middle), its heading, and its
// body's full orientation (yaw, pitch, bank) as a matrix
struct carPose {
    dvec3 pos;
    float yaw = 0.f;
    mat4 body = identity();  // rotation only
};

class cameraRig {
public:
    enum mode { CHASE, BONNET, ORBIT, MODES };
    mode current = CHASE;

    // chase
    float distance = 7.0f, height = 2.3f, lookAhead = 4.0f, lookHeight = 1.0f;
    float yawLag = 0.25f;     // s: how slowly it swings round after the car's heading
    float clearAbove = 1.0f;  // m: never closer than this to the ground under it
    float fovSlow = 55.f, fovFast = 66.f, fastSpeed = 80.f;  // vertical fov (deg) at rest and at fastSpeed (m/s)
    // bonnet: the eye in car space (from the body's shape)
    vec3 bonnetEye = {0.f, 1.1f, -0.6f};
    // orbit: around a point above the car's middle
    float orbitYaw = 0.6f, orbitPitch = 0.25f, orbitDist = 8.f;  // yaw relative to the car: 0 behind it
    static constexpr float ORBIT_MIN = 3.f, ORBIT_MAX = 15.f;

    void snap(float carYaw) { yaw = carYaw; }
    const char *name() const { return current == CHASE ? "chase" : current == BONNET ? "bonnet" : "orbit"; }
    void next() { current = static_cast<mode>((current + 1) % MODES); }

    // mouse: a drag of (dx, dy) pixels, a wheel of `wheel` notches (the orbit camera's)
    void drag(float dx, float dy) {
        orbitYaw -= dx * 0.008f;
        orbitPitch = std::clamp(orbitPitch + dy * 0.006f, -0.15f, 1.45f);
    }
    void zoom(float wheel) { orbitDist = std::clamp(orbitDist * std::pow(0.9f, wheel), ORBIT_MIN, ORBIT_MAX); }

    // the chase view of a car at rest, in car space (m): the reference the stereo sound is calibrated
    // to, so there every source plays at its mono level
    vec3 chaseReference() const { return {0.f, height, distance}; }

    // speed (m/s); dt: frame time (s); groundAt(x, z): the ground's height in the world, which the
    // chase and orbit cameras keep above
    frameView update(const carPose &car, double speed, float dt, float aspect, const std::function<double(double, double)> &groundAt) {
        float d = std::remainder(car.yaw - yaw, 2.f * PI);
        yaw += d * (1.f - std::exp(-dt / yawLag));

        // render origin: the car's position snapped to a coarse grid, so it only jumps now and then
        const double CELL = 1024.0;
        frameView v;
        v.origin = {std::floor(car.pos.x / CELL) * CELL, 0.0, std::floor(car.pos.z / CELL) * CELL};
        vec3 c = toFloat(car.pos - v.origin);
        vec3 target, up = {0.f, 1.f, 0.f};
        float s = std::clamp(static_cast<float>(std::fabs(speed)) / fastSpeed, 0.f, 1.f);
        float fov = (fovSlow + (fovFast - fovSlow) * s * s) * PI / 180.f, nearPlane = 0.25f;
        auto keepAbove = [&](vec3 &eye, float clear) {
            double ground = groundAt(v.origin.x + eye.x, v.origin.z + eye.z);
            eye.y = std::max(eye.y, static_cast<float>(ground - v.origin.y) + clear);
        };
        if (current == CHASE) {
            vec3 back = headingDir(yaw) * -1.f, ahead = headingDir(car.yaw);
            v.eye = c + back * distance + vec3{0.f, height, 0.f};
            keepAbove(v.eye, clearAbove);
            target = c + ahead * lookAhead + vec3{0.f, lookHeight, 0.f};
        } else if (current == BONNET) {
            mat4 m = translate(c) * car.body;
            v.eye = transformPoint(m, bonnetEye);
            target = transformPoint(m, bonnetEye + vec3{0.f, -0.4f, -10.f});
            up = transformPoint(car.body, {0.f, 1.f, 0.f});
            fov = (58.f + 6.f * s * s) * PI / 180.f;
            nearPlane = 0.05f;
        } else {
            vec3 back = headingDir(car.yaw + orbitYaw) * -1.f;
            target = c + vec3{0.f, 0.6f, 0.f};
            v.eye = target + back * (orbitDist * std::cos(orbitPitch)) + vec3{0.f, orbitDist * std::sin(orbitPitch), 0.f};
            keepAbove(v.eye, 0.4f);
            fov = 50.f * PI / 180.f;
            nearPlane = 0.1f;
        }

        v.tanHalfFov = std::tan(fov * 0.5f);
        v.aspect = aspect;
        mat4 view = lookAt(v.eye, target, up);
        v.forward = normalize(target - v.eye);
        v.right = normalize(cross(v.forward, up));
        v.up = cross(v.right, v.forward);
        v.viewProj = perspective(fov, aspect, nearPlane, 2.f * worldRenderer::GROUND_HALF) * view;
        return v;
    }

private:
    float yaw = 0.f;
};
