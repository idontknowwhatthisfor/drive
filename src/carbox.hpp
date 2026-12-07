// the placeholder car (phase 1, until the real body in phase 5): a body, a cabin and four wheels
// that turn with the road speed. Car space: x right, y up, -z forward, origin on the ground at the
// middle of the wheelbase.
#pragma once
#include "mesh.hpp"
#include "renderer.hpp"

class carBox {
public:
    float wheelRadius = 0.33f;
    float track = 1.72f, wheelbase = 2.70f, wheelWidth = 0.26f;

    void init(float radius) {
        wheelRadius = radius;
        const float R = wheelRadius;
        meshData b;
        // body: from a ride height (scaled with the wheel) to 0.40 m above the wheel centres
        const vec3 paint = {0.55f, 0.06f, 0.04f}, glass = {0.05f, 0.07f, 0.09f}, dark = {0.04f, 0.04f, 0.04f};
        b.box({-0.86f, 0.32f * R / 0.33f, -2.25f}, {0.86f, R + 0.40f, 2.25f}, paint);  // the wheels stand out past it
        b.box({-0.74f, R + 0.40f, -0.70f}, {0.74f, R + 0.86f, 1.15f}, glass);  // cabin
        b.box({-0.76f, R + 0.86f, -0.55f}, {0.76f, R + 0.90f, 1.00f}, paint);  // roof
        b.box({-0.70f, 0.40f, 2.25f}, {0.70f, 0.70f, 2.30f}, dark);          // rear panel
        body.upload(b);

        // a wheel: a 16-sided drum about x, its segments alternating so the spin shows
        meshData w;
        const int N = 16;
        const float hw = wheelWidth * 0.5f;
        for (int k = 0; k < N; k++) {
            float a0 = 2.f * PI * k / N, a1 = 2.f * PI * (k + 1) / N;
            vec3 p0 = {0.f, R * std::sin(a0), R * std::cos(a0)}, p1 = {0.f, R * std::sin(a1), R * std::cos(a1)};
            vec3 tyre = k % 2 ? vec3{0.035f, 0.035f, 0.035f} : vec3{0.075f, 0.075f, 0.075f};
            vec3 rim = k % 4 < 2 ? vec3{0.45f, 0.45f, 0.47f} : vec3{0.20f, 0.20f, 0.21f};
            vec3 L = {-hw, 0.f, 0.f}, Rt = {hw, 0.f, 0.f};
            w.quad(p0 + L, p0 + Rt, p1 + Rt, p1 + L, tyre);  // tread, facing out
            // side faces: fans to the hub
            w.tri(Rt, p1 + Rt, p0 + Rt, rim);  // faces +x
            w.tri(L, p0 + L, p1 + L, rim);     // faces -x
        }
        wheel.upload(w);
    }

    // world placement: position (render-relative), heading yaw, pitch (nose up > 0) and bank (right
    // side up > 0) from the ground under it, the wheels' roll angle and the front wheels' steer (rad,
    // > 0 left)
    void draw(worldRenderer &ren, vec3 pos, float yaw, float pitch, float bank, float roll, float steer = 0.f) const {
        mat4 place = translate(pos) * rotateY(yaw) * rotateX(pitch) * rotateZ(bank);
        ren.drawMesh(body, place);
        const float x = track * 0.5f, z = wheelbase * 0.5f;
        for (vec3 at : {vec3{-x, wheelRadius, -z}, vec3{x, wheelRadius, -z}, vec3{-x, wheelRadius, z}, vec3{x, wheelRadius, z}}) {
            mat4 turn = at.z < 0.f ? rotateY(steer) : identity();  // the front ones steer
            ren.drawMesh(wheel, place * translate(at) * turn * rotateX(-roll));  // forward travel turns the top forward
        }
    }

private:
    gpuMesh body, wheel;
};
