// scenery: low-poly meshes for the things beside the road (conifers, broadleaf trees, rocks), each
// built once around its own base at the origin, and where they stand: one candidate per world cell,
// kept or not, placed, sized, turned and tinted from a hash of the cell, so the scenery is the same
// every time you pass. The renderer draws them instanced; its vertex shader stands each on the ground
// and drops those too near the road (the corridor map knows where it is).
#pragma once
#include "mesh.hpp"
#include "noise.hpp"
#include <map>

namespace scenery {

// a triangle facing away from `inside` (a point within the solid), whatever order it is given in
inline void outward(meshData &m, vec3 a, vec3 b, vec3 c, vec3 inside, vec3 colour) {
    vec3 n = cross(b - a, c - a);
    if (dot(n, (a + b + c) * (1.f / 3.f) - inside) < 0.f) std::swap(b, c);
    m.tri(a, b, c, colour);
}

// a cone (or a frustum when top > 0) of `sides` around +y: base radius r0 at y0, radius r1 at y1
inline void frustum(meshData &m, int sides, float r0, float y0, float r1, float y1, vec3 colour, bool base) {
    const vec3 inside = {0.f, (y0 + y1) * 0.5f, 0.f};
    for (int k = 0; k < sides; k++) {
        float a0 = 2.f * PI * static_cast<float>(k) / static_cast<float>(sides), a1 = 2.f * PI * static_cast<float>(k + 1) / static_cast<float>(sides);
        vec3 b0 = {r0 * std::cos(a0), y0, r0 * std::sin(a0)}, b1 = {r0 * std::cos(a1), y0, r0 * std::sin(a1)};
        vec3 t0 = {r1 * std::cos(a0), y1, r1 * std::sin(a0)}, t1 = {r1 * std::cos(a1), y1, r1 * std::sin(a1)};
        if (r1 > 0.f) {
            outward(m, b0, b1, t1, inside, colour);
            outward(m, b0, t1, t0, inside, colour);
        } else {
            outward(m, b0, b1, t0, inside, colour);
        }
        if (base) outward(m, b0, b1, {0.f, y0, 0.f}, {0.f, y0 + 1.f, 0.f}, colour);
    }
}

// an icosahedron of radius 1 around the origin, each corner moved by jitter(i) (to make it lumpy)
template <typename F> inline void blob(meshData &m, vec3 centre, vec3 radii, F jitter, vec3 colour) {
    const float t = 1.618034f;
    vec3 p[12] = {{-1, t, 0}, {1, t, 0}, {-1, -t, 0}, {1, -t, 0}, {0, -1, t}, {0, 1, t},
                  {0, -1, -t}, {0, 1, -t}, {t, 0, -1}, {t, 0, 1}, {-t, 0, -1}, {-t, 0, 1}};
    const int f[20][3] = {{0, 11, 5}, {0, 5, 1}, {0, 1, 7}, {0, 7, 10}, {0, 10, 11}, {1, 5, 9}, {5, 11, 4},
                          {11, 10, 2}, {10, 7, 6}, {7, 1, 8}, {3, 9, 4}, {3, 4, 2}, {3, 2, 6}, {3, 6, 8},
                          {3, 8, 9}, {4, 9, 5}, {2, 4, 11}, {6, 2, 10}, {8, 6, 7}, {9, 8, 1}};
    for (int i = 0; i < 12; i++) {
        vec3 u = normalize(p[i]) * jitter(i);
        p[i] = centre + vec3{u.x * radii.x, u.y * radii.y, u.z * radii.z};
    }
    for (const auto &tri : f) outward(m, p[tri[0]], p[tri[1]], p[tri[2]], centre, colour);
}

// the trunk sinks 0.6 m into the ground: the far land is coarser than the point the tree stands on
inline meshData conifer() {
    meshData m;
    const vec3 bark = {0.16f, 0.10f, 0.06f}, needles = {0.040f, 0.095f, 0.045f};
    frustum(m, 6, 0.28f, -0.6f, 0.18f, 3.0f, bark, false);
    frustum(m, 8, 2.6f, 1.6f, 0.f, 6.5f, needles, true);  // only the lowest tier's underside shows
    frustum(m, 8, 2.0f, 4.4f, 0.f, 8.8f, needles * 1.1f, false);
    frustum(m, 7, 1.3f, 7.0f, 0.f, 11.0f, needles * 1.2f, false);
    return m;
}

// far away (a few pixels tall): the same outline in a tenth of the triangles
inline meshData coniferFar() {
    meshData m;
    frustum(m, 4, 0.25f, -0.6f, 0.25f, 1.8f, {0.16f, 0.10f, 0.06f}, false);
    frustum(m, 6, 2.5f, 1.6f, 0.f, 11.0f, {0.045f, 0.105f, 0.050f}, false);
    return m;
}

inline meshData broadleaf() {
    meshData m;
    const vec3 bark = {0.20f, 0.14f, 0.09f}, leaves = {0.085f, 0.16f, 0.045f};
    frustum(m, 6, 0.32f, -0.6f, 0.22f, 3.6f, bark, false);
    auto lumps = [](int i) { return 0.85f + 0.3f * static_cast<float>((i * 7919) % 11) / 10.f; };
    blob(m, {0.f, 5.6f, 0.f}, {3.3f, 2.6f, 3.3f}, lumps, leaves);
    blob(m, {1.1f, 6.8f, 0.6f}, {2.0f, 1.8f, 2.0f}, [](int i) { return 0.9f + 0.2f * static_cast<float>((i * 104729) % 7) / 6.f; }, leaves * 1.15f);
    return m;
}

inline meshData broadleafFar() {
    meshData m;
    frustum(m, 4, 0.3f, -0.6f, 0.3f, 3.0f, {0.20f, 0.14f, 0.09f}, false);
    blob(m, {0.3f, 5.9f, 0.2f}, {3.5f, 2.9f, 3.5f}, [](int) { return 1.f; }, {0.090f, 0.170f, 0.048f});
    return m;
}

inline meshData rock() {
    meshData m;
    auto lumps = [](int i) { return 0.7f + 0.5f * static_cast<float>((i * 7907 + 3) % 13) / 12.f; };
    blob(m, {0.f, 0.15f, 0.f}, {1.0f, 0.55f, 0.8f}, lumps, {0.27f, 0.26f, 0.24f});
    return m;
}

// where the scenery stands, worked out per TILE-metre square of the world and kept while it is near
constexpr double TREE_CELL = 12.0, ROCK_CELL = 24.0, TILE = 144.0;  // both cells divide TILE

class placer {
public:
    explicit placer(const terrain::field &land) : land(land), salt(land.salt(31)) {}

    // the instances within reach of (cx, cz) (whole tiles: the shader fades them out by distance), per
    // kind (0 conifer, 1 broadleaf, 2 rock), five floats each: x, z relative to (cx, cz), scale,
    // angle, tint
    void gather(double cx, double cz, double treeReach, double rockReach, std::vector<float> (&out)[3]) {
        for (auto &v : out) v.clear();
        const double reach = std::max(treeReach, rockReach);
        const auto i0 = static_cast<long long>(std::floor((cx - reach) / TILE)), i1 = static_cast<long long>(std::floor((cx + reach) / TILE));
        const auto j0 = static_cast<long long>(std::floor((cz - reach) / TILE)), j1 = static_cast<long long>(std::floor((cz + reach) / TILE));
        for (long long j = j0; j <= j1; j++)
            for (long long i = i0; i <= i1; i++) {
                // the tile's nearest point to the centre
                double x0 = static_cast<double>(i) * TILE, z0 = static_cast<double>(j) * TILE;
                double nx = std::clamp(cx, x0, x0 + TILE) - cx, nz = std::clamp(cz, z0, z0 + TILE) - cz;
                double near = std::hypot(nx, nz);
                if (near > reach) continue;
                const tile &t = get(i, j);
                for (int k = 0; k < 3; k++) {
                    if (near > (k == 2 ? rockReach : treeReach)) continue;
                    const std::vector<float> &v = t.kinds[k];
                    for (std::size_t n = 0; n < v.size(); n += 5) {
                        out[k].push_back(static_cast<float>(x0 - cx + v[n]));
                        out[k].push_back(static_cast<float>(z0 - cz + v[n + 1]));
                        out[k].insert(out[k].end(), v.begin() + static_cast<std::ptrdiff_t>(n) + 2, v.begin() + static_cast<std::ptrdiff_t>(n) + 5);
                    }
                }
            }
        // forget tiles well out of reach
        for (auto it = tiles.begin(); it != tiles.end();) {
            double x = (static_cast<double>(it->first.first) + 0.5) * TILE - cx, z = (static_cast<double>(it->first.second) + 0.5) * TILE - cz;
            if (std::hypot(x, z) > reach + 3.0 * TILE) it = tiles.erase(it);
            else ++it;
        }
    }

private:
    struct tile {
        std::vector<float> kinds[3];  // x, z relative to the tile's corner, scale, angle, tint
    };
    const terrain::field &land;
    std::uint32_t salt;
    std::map<std::pair<long long, long long>, tile> tiles;

    static double rnd(std::uint32_t &h) {
        h = terrain::mix32(h + 0x9e3779b9U);
        return static_cast<double>(h) * (1.0 / 4294967296.0);
    }

    const tile &get(long long ti, long long tj) {
        auto [it, fresh] = tiles.try_emplace({ti, tj});
        if (fresh) build(it->second, ti, tj);
        return it->second;
    }

    // one candidate per cell of the tile, kept or not, all from a hash of the cell's world coordinates
    void build(tile &t, long long ti, long long tj) {
        const double x0 = static_cast<double>(ti) * TILE, z0 = static_cast<double>(tj) * TILE;
        auto cells = [&](double cell, std::uint32_t kindSalt, auto &&visit) {
            const auto n = static_cast<long long>(TILE / cell);
            for (long long j = tj * n; j < (tj + 1) * n; j++)
                for (long long i = ti * n; i < (ti + 1) * n; i++) {
                    std::uint32_t h = terrain::hash2(static_cast<std::uint32_t>(i), static_cast<std::uint32_t>(j), salt + kindSalt);
                    double jx = rnd(h), jz = rnd(h);
                    visit((static_cast<double>(i) + 0.1 + 0.8 * jx) * cell, (static_cast<double>(j) + 0.1 + 0.8 * jz) * cell, h);
                }
        };
        auto push = [&](int kind, double x, double z, double scale, double angle, double tint) {
            for (double f : {x - x0, z - z0, scale, angle, tint}) t.kinds[kind].push_back(static_cast<float>(f));
        };
        // trees: woods and open land (a slow noise sets how likely one is), conifers on the higher ground
        cells(TREE_CELL, 0U, [&](double x, double z, std::uint32_t h) {
            double keep = rnd(h), size = rnd(h), turn = rnd(h), tint = rnd(h), which = rnd(h);
            double wx = x - terrain::PERIOD * std::floor(x / terrain::PERIOD), wz = z - terrain::PERIOD * std::floor(z / terrain::PERIOD);
            double wood = terrain::valueNoise(wx, wz, 640.0, terrain::PERIOD / 640.0, salt ^ 0x51ed27U);
            double w = std::clamp((wood - 0.52) / 0.16, 0.0, 1.0);
            if (keep >= 0.025 + (0.8 - 0.025) * w * w * (3.0 - 2.0 * w)) return;
            double c = std::clamp((land.height(x, z) + 12.0) / 24.0, 0.0, 1.0);
            bool conifer = which < c * c * (3.0 - 2.0 * c);
            push(conifer ? 0 : 1, x, z, 0.65 + 0.7 * size, turn * 2.0 * PI, tint);
        });
        cells(ROCK_CELL, 7U, [&](double x, double z, std::uint32_t h) {
            double keep = rnd(h), size = rnd(h), turn = rnd(h), tint = rnd(h);
            if (keep >= 0.05) return;
            push(2, x, z, 0.5 + 1.1 * size * size, turn * 2.0 * PI, tint);
        });
    }
};

}  // namespace scenery
