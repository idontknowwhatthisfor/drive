// the time of day: where the sun is and what the light and sky look like, from the hour.
//
// The sun rises in the east (+x) at 6:00, crosses the south (+z) at noon 55 degrees up, and sets in the
// west at 18:00. The colours follow the sun's height: midday, a golden low sun, dusk, and night (a
// faint blue sky light, stars, and the car's lamps). Linear colours, as the renderer's.
#pragma once
#include "renderer.hpp"

struct timeOfDay {
    atmosphere air;
    float night = 0.f;  // 0 day .. 1 full night (stars, lamps)
    bool lampsOn = false;
};

inline timeOfDay skyAt(double hours) {
    const double PI_ = 3.14159265358979323846;
    double a = (hours - 6.0) / 12.0 * PI_;       // 0 at sunrise, pi at sunset
    const double tilt = 35.0 * PI_ / 180.0;      // 90 - the noon elevation
    vec3 east = {1.f, 0.f, 0.f}, up = {0.f, 1.f, 0.f}, south = {0.f, 0.f, 1.f};
    vec3 sun = east * static_cast<float>(std::cos(a)) +
               (up * static_cast<float>(std::cos(tilt)) + south * static_cast<float>(std::sin(tilt))) * static_cast<float>(std::sin(a));
    sun = normalize(sun);
    const float sy = sun.y;

    // keyframes by the sun's height (sin of its elevation): night, dusk, a low sun, day
    struct key {
        float sy;
        vec3 sunColour, skyAmbient, groundAmbient, zenith, horizon;
    };
    static const key K[] = {
        {-0.20f, {0, 0, 0}, {0.022f, 0.028f, 0.048f}, {0.008f, 0.008f, 0.010f}, {0.004f, 0.006f, 0.016f}, {0.012f, 0.016f, 0.028f}},
        {-0.07f, {0, 0, 0}, {0.06f, 0.065f, 0.10f}, {0.02f, 0.02f, 0.02f}, {0.03f, 0.05f, 0.12f}, {0.22f, 0.15f, 0.16f}},
        {0.06f, {1.00f, 0.52f, 0.26f}, {0.20f, 0.21f, 0.30f}, {0.10f, 0.08f, 0.06f}, {0.09f, 0.16f, 0.36f}, {0.85f, 0.58f, 0.40f}},
        {0.35f, {1.00f, 0.90f, 0.76f}, {0.30f, 0.38f, 0.50f}, {0.16f, 0.15f, 0.11f}, {0.11f, 0.24f, 0.54f}, {0.62f, 0.66f, 0.70f}},
    };
    const int N = sizeof K / sizeof K[0];
    int i = 0;
    while (i < N - 2 && sy > K[i + 1].sy) i++;
    float t = std::clamp((sy - K[i].sy) / (K[i + 1].sy - K[i].sy), 0.f, 1.f);
    auto mixv = [t](vec3 p, vec3 q) { return p + (q - p) * t; };
    timeOfDay d;
    d.air.sunDir = sun;
    d.air.sunColour = mixv(K[i].sunColour, K[i + 1].sunColour);
    d.air.skyAmbient = mixv(K[i].skyAmbient, K[i + 1].skyAmbient);
    d.air.groundAmbient = mixv(K[i].groundAmbient, K[i + 1].groundAmbient);
    d.air.zenith = mixv(K[i].zenith, K[i + 1].zenith);
    d.air.horizon = mixv(K[i].horizon, K[i + 1].horizon);
    // the sun's light goes as it sets
    float sunUp = std::clamp((sy + 0.02f) / 0.05f, 0.f, 1.f);
    d.air.sunColour = d.air.sunColour * sunUp;
    d.night = std::clamp(-sy / 0.15f, 0.f, 1.f);
    d.lampsOn = sy < 0.04f;
    return d;
}
