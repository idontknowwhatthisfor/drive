// the land's height, one function in two languages: C++ (the road, the physics) and GLSL (the ground
// mesh, displaced on the GPU). Both hash integer lattice points the same way, so they agree to well
// under a millimetre and the road can sit on the ground a few centimetres up without gaps.
//
// Every octave's lattice repeats on PERIOD metres, so world coordinates are taken modulo PERIOD: the
// GPU gets the render origin wrapped to it and its floats stay small however far you drive.
#pragma once
#include <src/common.hpp>  // engine_sim's (angle brackets: see drive.cpp)
#include <cstdint>

namespace terrain {

struct octave {
    double cell;  // m between lattice points; divides PERIOD
    double amp;   // m: the octave spans -amp..+amp
    double fadeFrom, fadeTo;  // m from the eye: the GPU's ground grid is too coarse for this octave
                              // beyond fadeTo, so it fades it out from fadeFrom (0: never)
};

// gentle rolling land, with smaller bumps and dips on top. The road takes a smoothed line over it
// (road.hpp), so the land's own steepness is not the road's
constexpr double PERIOD = 192000.0;
constexpr octave OCTAVES[] = {
    {1600.0, 38.0, 0.0, 0.0}, {480.0, 9.0, 0.0, 0.0}, {160.0, 2.2, 0.0, 0.0},
    {48.0, 0.65, 250.0, 500.0}, {16.0, 0.12, 60.0, 120.0},
};
constexpr int NUM_OCTAVES = 5;

inline std::uint32_t mix32(std::uint32_t x) {  // "lowbias32" (Chris Wellons)
    x ^= x >> 16;
    x *= 0x7feb352dU;
    x ^= x >> 15;
    x *= 0x846ca68bU;
    x ^= x >> 16;
    return x;
}
inline std::uint32_t hash2(std::uint32_t ix, std::uint32_t iz, std::uint32_t salt) {
    return mix32(ix ^ mix32(iz ^ mix32(salt)));
}

// value noise in 0..1 on a lattice of `cell` metres that repeats every n cells
inline double valueNoise(double x, double z, double cell, double n, std::uint32_t salt) {
    double fx = x / cell, fz = z / cell;
    double ix = std::floor(fx), iz = std::floor(fz);
    double tx = fx - ix, tz = fz - iz;
    auto wrap = [n](double i) { return i - n * std::floor(i / n); };
    double x0 = wrap(ix), x1 = wrap(ix + 1.0), z0 = wrap(iz), z1 = wrap(iz + 1.0);
    auto v = [salt](double a, double b) {
        return static_cast<double>(hash2(static_cast<std::uint32_t>(a), static_cast<std::uint32_t>(b), salt)) * (1.0 / 4294967296.0);
    };
    double ux = tx * tx * (3.0 - 2.0 * tx), uz = tz * tz * (3.0 - 2.0 * tz);
    double a = v(x0, z0) + (v(x1, z0) - v(x0, z0)) * ux;
    double b = v(x0, z1) + (v(x1, z1) - v(x0, z1)) * ux;
    return a + (b - a) * uz;
}

class field {
public:
    explicit field(std::uint32_t seed = 1) : seed(seed) {}

    double height(double x, double z) const {
        x -= PERIOD * std::floor(x / PERIOD);
        z -= PERIOD * std::floor(z / PERIOD);
        double h = 0.0;
        for (int o = 0; o < NUM_OCTAVES; o++)
            h += OCTAVES[o].amp * (2.0 * valueNoise(x, z, OCTAVES[o].cell, PERIOD / OCTAVES[o].cell, salt(o)) - 1.0);
        return h;
    }
    // the surface normal, from central differences over e metres
    vec3 normal(double x, double z, double e = 0.5) const {
        double dx = (height(x + e, z) - height(x - e, z)) / (2.0 * e);
        double dz = (height(x, z + e) - height(x, z - e)) / (2.0 * e);
        return normalize(vec3{static_cast<float>(-dx), 1.f, static_cast<float>(-dz)});
    }

    std::uint32_t salt(int o) const { return seed * 0x9e3779b9U + static_cast<std::uint32_t>(o) * 0x85ebca6bU; }

    // the same height in GLSL: `float terrainHeight(vec2 p, float dist)` for p = render-relative xz +
    // uTerrainOffset (the render origin wrapped to PERIOD), dist m from the eye (the small octaves fade
    // with it), with uniform uint uSalt[NUM_OCTAVES]. Within the nearest fadeFrom it is height() exactly
    static std::string glsl() {
        std::string s = R"(
uniform vec2 uTerrainOffset;
uniform uint uSalt[)" + std::to_string(NUM_OCTAVES) + R"(];
uint mix32(uint x) {
    x ^= x >> 16u; x *= 0x7feb352du; x ^= x >> 15u; x *= 0x846ca68bu; x ^= x >> 16u;
    return x;
}
uint hash2(uint ix, uint iz, uint salt) { return mix32(ix ^ mix32(iz ^ mix32(salt))); }
float valueNoise(vec2 p, float cell, float n, uint salt) {
    vec2 f = p / cell;
    vec2 i = floor(f), t = f - i;
    vec2 i0 = mod(i, n), i1 = mod(i + 1.0, n);
    float v00 = float(hash2(uint(i0.x), uint(i0.y), salt)) * (1.0 / 4294967296.0);
    float v10 = float(hash2(uint(i1.x), uint(i0.y), salt)) * (1.0 / 4294967296.0);
    float v01 = float(hash2(uint(i0.x), uint(i1.y), salt)) * (1.0 / 4294967296.0);
    float v11 = float(hash2(uint(i1.x), uint(i1.y), salt)) * (1.0 / 4294967296.0);
    vec2 u = t * t * (3.0 - 2.0 * t);
    float a = v00 + (v10 - v00) * u.x, b = v01 + (v11 - v01) * u.x;
    return a + (b - a) * u.y;
}
float terrainHeight(vec2 p, float dist) {
    float h = 0.0;
)";
        char line[256];
        for (int o = 0; o < NUM_OCTAVES; o++) {
            const octave &oc = OCTAVES[o];
            if (oc.fadeTo > 0.0)
                std::snprintf(line, sizeof line, "    if (dist < %.1f) h += %.6f * (1.0 - smoothstep(%.1f, %.1f, dist)) * (2.0 * valueNoise(p, %.6f, %.6f, uSalt[%d]) - 1.0);\n",
                              oc.fadeTo, oc.amp, oc.fadeFrom, oc.fadeTo, oc.cell, PERIOD / oc.cell, o);
            else
                std::snprintf(line, sizeof line, "    h += %.6f * (2.0 * valueNoise(p, %.6f, %.6f, uSalt[%d]) - 1.0);\n",
                              oc.amp, oc.cell, PERIOD / oc.cell, o);
            s += line;
        }
        s += "    return h;\n}\n";
        return s;
    }

private:
    std::uint32_t seed;
};

}  // namespace terrain
