// the chase camera: behind and above the car, swinging round after it in corners rather than locked
// to it, and widening a little with speed. World positions in double; the frameView it makes is
// render-relative.
#pragma once
#include "mathx.hpp"
#include "renderer.hpp"
#include <functional>

class chaseCamera {
public:
    float distance = 7.0f;     // m behind the car's centre
    float height = 2.3f;       // m above the ground
    float lookAhead = 4.0f;    // m in front of the car, at lookHeight
    float lookHeight = 1.0f;
    float yawLag = 0.25f;      // s: how slowly it swings round after the car's heading
    float clearAbove = 1.0f;   // m: never closer than this to the ground under it
    float fovSlow = 55.f, fovFast = 66.f, fastSpeed = 80.f;  // vertical fov (deg) at rest and at fastSpeed (m/s)

    void snap(float carYaw) { yaw = carYaw; }

    // car: world position (ground under the car's middle), heading, speed (m/s); dt: frame time (s)
    // groundAt(x, z): the ground's height in the world, which the camera keeps clearAbove m over
    frameView update(dvec3 car, float carYaw, double speed, float dt, float aspect,
                     const std::function<double(double, double)> &groundAt) {
        // swing towards the car's heading the short way round
        float d = std::remainder(carYaw - yaw, 2.f * PI);
        yaw += d * (1.f - std::exp(-dt / yawLag));

        // render origin: the car's position snapped to a coarse grid, so it only jumps now and then
        const double CELL = 1024.0;
        frameView v;
        v.origin = {std::floor(car.x / CELL) * CELL, 0.0, std::floor(car.z / CELL) * CELL};
        vec3 c = toFloat(car - v.origin);
        vec3 back = headingDir(yaw) * -1.f, ahead = headingDir(carYaw);
        v.eye = c + back * distance + vec3{0.f, height, 0.f};
        double ground = groundAt(v.origin.x + v.eye.x, v.origin.z + v.eye.z);
        v.eye.y = std::max(v.eye.y, static_cast<float>(ground - v.origin.y) + clearAbove);
        vec3 target = c + ahead * lookAhead + vec3{0.f, lookHeight, 0.f};

        float s = std::clamp(static_cast<float>(std::fabs(speed)) / fastSpeed, 0.f, 1.f);
        float fov = (fovSlow + (fovFast - fovSlow) * s * s) * PI / 180.f;
        v.tanHalfFov = std::tan(fov * 0.5f);
        v.aspect = aspect;
        mat4 view = lookAt(v.eye, target, {0.f, 1.f, 0.f});
        v.forward = normalize(target - v.eye);
        v.right = normalize(cross(v.forward, {0.f, 1.f, 0.f}));
        v.up = cross(v.right, v.forward);
        v.viewProj = perspective(fov, aspect, 0.25f, 2.f * worldRenderer::GROUND_HALF) * view;
        return v;
    }

private:
    float yaw = 0.f;
};
