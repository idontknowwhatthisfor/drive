// the road: generated forever ahead from a seed, as a curvature profile k(s) along its length s:
// straights, constant-radius arcs, and clothoids between them (curvature changing linearly), so the
// heading and curvature are continuous everywhere. It is sampled every metre (position, heading,
// curvature). Its height is the land's along the centre line, smoothed over SMOOTH m either way, so it
// rides over the land's small bumps; the land beside it is eased to it (the corridor: a flat verge,
// then a cut or fill bank back to the land), the same in C++ (groundHeight) and in GLSL (corridorGlsl).
//
// Streaming: samples are generated ahead of the car and dropped behind it; the mesh is built in
// CHUNK-metre chunks, each placed at its own anchor (double) so its float vertices stay small.
#pragma once
#include "mesh.hpp"
#include "noise.hpp"
#include <deque>
#include <random>

struct roadSample {
    double x = 0.0, z = 0.0, y = 0.0;  // world position of the centre line on the asphalt
    double heading = 0.0;              // yaw (0: -z, increasing turns left), rad
    double k = 0.0;                    // curvature, 1/m, > 0 turning left
    double land = 0.0;                 // the land's own height at the centre line
};

// where a point is relative to the road (closest)
struct roadPoint {
    double s = 0.0;        // along the road, m
    double lateral = 0.0;  // across, m, > 0 to the right of the centre line
    double y = 0.0;        // the road surface's height there (on the asphalt or its shoulder)
    double heading = 0.0;
};

class road {
public:
    // cross-section, m from the centre line
    static constexpr double LANE = 3.5;        // each of two lanes
    static constexpr double SHOULDER = 1.5;    // gravel beyond the asphalt
    static constexpr double LIFT = 0.05;       // asphalt above the land
    static constexpr double CHUNK = 200.0;     // m of road per mesh
    static constexpr double AHEAD = 2200.0;    // m generated and meshed ahead of the car
    static constexpr double BEHIND = 1200.0;   // m kept behind it (the orbit camera looks back)
    static constexpr double SHOULDER_DROP = -0.06;  // the shoulder's outer edge, m relative to the land
    static constexpr double MAX_HEADING = 1.4;  // rad either side of the start's heading: the road always
                                                // runs the same general way, so it can never cross itself
    static constexpr double MAX_TRANS = 140.0;  // m: the longest curvature transition
    static constexpr int SMOOTH = 200;          // m either way the road's height is averaged over
    // the corridor: the ground is the road's own level out to FLAT m from the centre line, then a bank
    // (at most 1 in BANK_SLOPE, BANK_MIN..BANK_MAX m wide) back to the land
    static constexpr double FLAT = LANE + SHOULDER + 5.0;
    static constexpr double BANK_SLOPE = 2.5, BANK_MIN = 6.0, BANK_MAX = 48.0;
    static constexpr double CORRIDOR = FLAT + BANK_MAX;  // m: the land is the land's own beyond this
    static constexpr double POSTS = 50.0;       // m between the roadside posts

    explicit road(std::uint32_t seed = 1) : land(seed), rng(seed * 2654435761U + 12345U) {
        roadSample first;
        first.land = land.height(0.0, 0.0);
        pending.push_back(first);
        knots.push_back({0.0, 0.0});
        // a straight to start on
        knots.push_back({300.0, 0.0});
        extend();
        extend();
    }

    const terrain::field &terrainField() const { return land; }
    double firstS() const { return s0; }
    double lastS() const { return s0 + static_cast<double>(samples.size() - 1); }

    // bumped whenever the meshed stretch changes (for whatever is built from it: the corridor map)
    int version() const { return changes; }

    // keep the road generated and meshed from carS - BEHIND to carS + AHEAD
    void update(double carS) {
        const std::size_t before = chunks.size();
        const double firstBefore = chunks.empty() ? 0.0 : chunks.front().s0;
        while (lastS() < carS + AHEAD + CHUNK) extend();
        // drop samples (and their meshes) well behind
        double keepFrom = std::floor((carS - BEHIND) / CHUNK) * CHUNK;
        while (s0 + 1.0 < keepFrom && samples.size() > 2) {
            samples.pop_front();
            s0 += 1.0;
        }
        while (!chunks.empty() && chunks.front().s1 <= s0) chunks.pop_front();
        // mesh every whole chunk in range that is not meshed yet
        double next = chunks.empty() ? std::ceil(s0 / CHUNK) * CHUNK : chunks.back().s1;
        while (next + CHUNK <= lastS() && next < carS + AHEAD) {
            chunks.emplace_back();
            buildChunk(chunks.back(), next, next + CHUNK);
            next += CHUNK;
        }
        if (chunks.size() != before || (!chunks.empty() && chunks.front().s0 != firstBefore)) changes++;
    }

    // the centre line at s (clamped to what is generated), interpolated between samples
    roadSample at(double s) const {
        s = std::clamp(s, firstS(), lastS() - 1e-9);
        double f = s - s0;
        auto i = static_cast<std::size_t>(f);
        double t = f - static_cast<double>(i);
        const roadSample &a = samples[i], &b = samples[std::min(i + 1, samples.size() - 1)];
        roadSample r;
        r.x = a.x + (b.x - a.x) * t;
        r.z = a.z + (b.z - a.z) * t;
        r.y = a.y + (b.y - a.y) * t;
        r.heading = a.heading + (b.heading - a.heading) * t;
        r.k = a.k + (b.k - a.k) * t;
        return r;
    }

    // the closest point on the centre line to (x, z), searching within `window` m of a hint
    roadPoint closest(double x, double z, double sHint, double window = 60.0) const {
        double lo = std::max(firstS(), sHint - window), hi = std::min(lastS() - 1.0, sHint + window);
        double best = 1e300, bestS = lo;
        for (double s = std::floor(lo); s <= hi; s += 1.0) {
            const roadSample &a = samples[static_cast<std::size_t>(s - s0)];
            const roadSample &b = samples[static_cast<std::size_t>(s - s0) + 1];
            double ex = b.x - a.x, ez = b.z - a.z;
            double t = std::clamp(((x - a.x) * ex + (z - a.z) * ez) / (ex * ex + ez * ez), 0.0, 1.0);
            double px = a.x + ex * t - x, pz = a.z + ez * t - z;
            double d = px * px + pz * pz;
            if (d < best) {
                best = d;
                bestS = s + t;
            }
        }
        roadSample c = at(bestS);
        roadPoint p;
        p.s = bestS;
        p.heading = c.heading;
        // right of the heading: (cos h, 0, -sin h)
        p.lateral = (x - c.x) * std::cos(c.heading) - (z - c.z) * std::sin(c.heading);
        p.y = corridor(land.height(x, z), c.y - LIFT, std::fabs(p.lateral)) + liftAt(p.lateral);
        return p;
    }

    // the ground (without the road's own lift) at (x, z), the road found near sHint
    double groundHeight(double x, double z, double sHint, double window = 30.0) const {
        roadPoint p = closest(x, z, sHint, window);
        return p.y - liftAt(p.lateral);
    }

    // the corridor: the land (h) eased to the road's level (level) at |lateral| m from its centre line
    static double corridor(double h, double level, double lateral) {
        double bank = std::clamp(BANK_SLOPE * std::fabs(h - level), BANK_MIN, BANK_MAX);
        double t = std::clamp((lateral - FLAT) / bank, 0.0, 1.0);
        double w = 1.0 - t * t * (3.0 - 2.0 * t);
        return h + (level - h) * w;
    }
    // the same in GLSL
    static std::string corridorGlsl() {
        char s[512];
        std::snprintf(s, sizeof s, R"(
float corridor(float h, float level, float lateral) {
    float bank = clamp(%.4f * abs(h - level), %.4f, %.4f);
    float t = clamp((lateral - %.4f) / bank, 0.0, 1.0);
    return mix(h, level, 1.0 - t * t * (3.0 - 2.0 * t));
}
)", BANK_SLOPE, BANK_MIN, BANK_MAX, FLAT);
        return s;
    }

    // the strip the corridor map is drawn from: across the road out to CORRIDOR either side, every 2 m,
    // positions relative to `anchor` (y: the road's ground level), colour.x the signed lateral distance
    meshData corridorStrip(dvec3 anchor) const {
        meshData m;
        auto at3 = [&](std::size_t i, double d) {
            const roadSample &r = samples[i];
            vertex v;
            v.pos = {static_cast<float>(r.x + d * std::cos(r.heading) - anchor.x), static_cast<float>(r.y - LIFT),
                     static_cast<float>(r.z - d * std::sin(r.heading) - anchor.z)};
            v.normal = {0.f, 1.f, 0.f};
            v.colour = {static_cast<float>(d), 0.f, 0.f};
            return v;
        };
        for (std::size_t i = 0; i < samples.size(); i += 2) {
            for (double d : {-CORRIDOR, 0.0, CORRIDOR}) m.v.push_back(at3(i, d));
            if (i > 0) {
                auto b = static_cast<std::uint32_t>(m.v.size() - 6);
                for (std::uint32_t k : {0u, 3u, 4u, 0u, 4u, 1u, 1u, 4u, 5u, 1u, 5u, 2u}) m.idx.push_back(b + k);
            }
        }
        return m;
    }

    // the surface above the land across the road: the asphalt's lift, the shoulder sloping down to
    // just under the land, the land itself beyond (matches buildChunk's bands)
    static double liftAt(double lateral) {
        double a = std::fabs(lateral);
        if (a <= LANE) return LIFT;
        if (a >= LANE + SHOULDER) return 0.0;
        double t = (a - LANE) / SHOULDER;
        return std::max(0.0, (LIFT - 0.01) + (SHOULDER_DROP - (LIFT - 0.01)) * t);
    }

    // headless checks of the generator over `km` of road (no GL): returns 0 when all pass
    static int selfTest(std::uint32_t seed, double km);

    struct chunk {
        double s0 = 0.0, s1 = 0.0;
        dvec3 anchor;  // world position the mesh's vertices are relative to
        gpuMesh mesh;
    };
    const std::deque<chunk> &meshes() const { return chunks; }

    // the generator's curvature knots (s, k), linear between: for the selftest
    struct knot {
        double s, k;
    };

private:
    terrain::field land;
    std::mt19937 rng;
    std::deque<roadSample> samples;  // samples[i] at s = s0 + i
    std::deque<roadSample> pending;  // generated after them, waiting for the land ahead to set their height
    double s0 = 0.0;
    int changes = 0;
    std::vector<knot> knots;         // the curvature profile planned so far (all of it: small)
    std::deque<chunk> chunks;

    double uniform(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }

    // the heading the planned profile reaches at its end, from the last sample onwards
    double plannedHeadingEnd() const {
        double h = pending.back().heading;
        double s = headS();
        for (std::size_t i = 1; i < knots.size(); i++) {
            double a = std::max(knots[i - 1].s, s), b = knots[i].s;
            if (b <= a) continue;
            double ka = kAt(a), kb = knots[i].k;
            h += 0.5 * (ka + kb) * (b - a);
        }
        return h;
    }

    // plan the next piece of road: a transition into a curve or a straight, then hold it
    void planMore() {
        const knot last = knots.back();
        // the heading when this piece's own curvature takes over: somewhere between the planned end and
        // that plus what the last curve still turns while its curvature winds down in the transition
        // (at most MAX_TRANS long, half its curvature on average). The budget takes the worse end
        const double hA = plannedHeadingEnd(), hB = hA + last.k * MAX_TRANS * 0.5;
        const double heading = std::fabs(hA) > std::fabs(hB) ? hA : hB;  // the further from straight
        bool straight = std::fabs(last.k) > 1e-9 ? uniform(0.0, 1.0) < 0.55 : uniform(0.0, 1.0) < 0.25;
        double k = 0.0, hold = 0.0;
        double trans = uniform(50.0, MAX_TRANS);
        if (straight) {
            hold = uniform(60.0, 450.0);
        } else {
            // radius log-uniform 140..1400 m; often an S-bend (the other way from the last curve);
            // turn back towards the start's heading when it has wandered
            double r = std::exp(uniform(std::log(140.0), std::log(1400.0)));
            double sign = uniform(0.0, 1.0) < 0.5 ? -1.0 : 1.0;
            if (std::fabs(last.k) > 1e-9 && uniform(0.0, 1.0) < 0.6) sign = last.k > 0.0 ? -1.0 : 1.0;
            if (std::fabs(heading) > 0.7) sign = heading > 0.0 ? -1.0 : 1.0;
            // the heading budget: this curve's transitions in and (at most MAX_TRANS) out, plus its
            // arc, must keep the heading within MAX_HEADING. Too tight for the room left: widen it
            double headroom = MAX_HEADING - std::max(sign * hA, sign * hB);
            double transTurn = (trans + MAX_TRANS) * 0.5 / r;
            if (transTurn > 0.6 * headroom) {
                r = (trans + MAX_TRANS) * 0.5 / (0.6 * headroom);
                transTurn = 0.6 * headroom;
            }
            k = sign / r;
            double turn = std::min(uniform(12.0, 85.0) * PI / 180.0, headroom - transTurn);  // over the arc
            hold = std::max(20.0, turn * r);
            if (turn * r < 20.0) {  // the 20 m minimum arc must fit the budget too
                double fit = (headroom - transTurn) / 20.0;
                if (fit > 0.0 && std::fabs(k) > fit) k = sign * fit;
            }
        }
        knots.push_back({last.s + trans, k});
        knots.push_back({last.s + trans + hold, k});
    }

    double kAt(double s) const {
        for (std::size_t i = 1; i < knots.size(); i++)
            if (s <= knots[i].s) {
                const knot &a = knots[i - 1], &b = knots[i];
                double t = b.s > a.s ? (s - a.s) / (b.s - a.s) : 1.0;
                return a.k + (b.k - a.k) * t;
            }
        return knots.back().k;
    }

    // the s of the last generated position (pending.back())
    double headS() const { return s0 + static_cast<double>(samples.size() + pending.size()) - 1.0; }

    // one more metre of centre line, its height not yet set
    void generate() {
        double s = headS();
        while (knots.back().s < s + 2.0) planMore();
        const roadSample &p = pending.back();
        double k0 = kAt(s), k1 = kAt(s + 1.0), kMid = kAt(s + 0.5);
        double hMid = p.heading + 0.5 * (k0 + kMid) * 0.5;  // midpoint heading
        roadSample n;
        n.x = p.x - std::sin(hMid);
        n.z = p.z - std::cos(hMid);
        n.heading = p.heading + (k0 + 4.0 * kMid + k1) / 6.0;  // Simpson: exact for linear k
        n.k = k1;
        n.land = land.height(n.x, n.z);
        pending.push_back(n);
    }

    // one more metre of road: the oldest pending position, its height the land along the centre line
    // averaged (triangle weights) over SMOOTH m either way
    void extend() {
        while (pending.size() < static_cast<std::size_t>(SMOOTH) + 1) generate();
        roadSample n = pending.front();
        double sum = 0.0, wsum = 0.0;
        const auto back = static_cast<std::ptrdiff_t>(samples.size());
        for (int i = -SMOOTH; i <= SMOOTH; i++) {
            double h;
            if (i < 0) {
                if (back + i < 0) continue;
                h = samples[static_cast<std::size_t>(back + i)].land;
            } else {
                h = pending[static_cast<std::size_t>(i)].land;
            }
            double w = SMOOTH + 1 - std::abs(i);
            sum += w * h;
            wsum += w;
        }
        n.y = sum / wsum + LIFT;
        pending.pop_front();
        samples.push_back(n);
        // forget knots wholly behind the samples we keep
        while (knots.size() > 2 && knots[1].s < s0 - 1.0) knots.erase(knots.begin());
    }

    void buildChunk(chunk &c, double sa, double sb) {
        c.s0 = sa;
        c.s1 = sb;
        const roadSample &first = samples[static_cast<std::size_t>(sa - s0)];
        c.anchor = {first.x, 0.0, first.z};
        c.anchor.y = std::floor(first.y);

        // the cross-section in bands: from, to (m right of centre), lift at each edge, colour
        const vec3 asphalt = {0.050f, 0.052f, 0.056f}, paint = {0.62f, 0.62f, 0.58f}, gravel = {0.20f, 0.18f, 0.15f};
        struct band {
            double d0, d1, lift0, lift1;
            vec3 colour;
            bool dashed;
        };
        const double E = LANE, O = LANE + SHOULDER;
        const band bands[] = {
            {-O, -E, SHOULDER_DROP, LIFT - 0.01, gravel, false},
            {-E, -E + 0.10, LIFT, LIFT, asphalt, false},
            {-E + 0.10, -E + 0.25, LIFT, LIFT, paint, false},
            {-E + 0.25, -0.06, LIFT, LIFT, asphalt, false},
            {-0.06, 0.06, LIFT, LIFT, paint, true},
            {0.06, E - 0.25, LIFT, LIFT, asphalt, false},
            {E - 0.25, E - 0.10, LIFT, LIFT, paint, false},
            {E - 0.10, E, LIFT, LIFT, asphalt, false},
            {E, O, LIFT - 0.01, SHOULDER_DROP, gravel, false},
        };

        // the vertex at d across from sample s, relative to the anchor: the road's level (the ground
        // there: the corridor is flat well past the shoulder) plus lift
        auto point = [&](double s, double d, double lift) {
            const roadSample &r = samples[static_cast<std::size_t>(s - s0)];
            double x = r.x + d * std::cos(r.heading), z = r.z - d * std::sin(r.heading);
            double y = r.y - LIFT + lift;
            return vec3{static_cast<float>(x - c.anchor.x), static_cast<float>(y - c.anchor.y), static_cast<float>(z - c.anchor.z)};
        };

        meshData m;
        const double STEP = 2.0;
        for (double s = sa; s < sb - 1e-9; s += STEP) {
            double t = std::min(s + STEP, sb);
            bool dash = std::fmod(s, 12.0) < 4.0;  // 4 m dashes, 8 m gaps
            for (const band &b : bands) {
                vec3 col = b.dashed && !dash ? asphalt : b.colour;
                m.quad(point(s, b.d0, b.lift0), point(s, b.d1, b.lift1), point(t, b.d1, b.lift1), point(t, b.d0, b.lift0), col);
            }
        }
        // posts either side every POSTS m: white, a dark band near the top, a small amber reflector
        const vec3 white = {0.70f, 0.70f, 0.66f}, dark = {0.03f, 0.03f, 0.03f}, amber = {0.9f, 0.45f, 0.05f};
        for (double s = std::ceil(sa / POSTS) * POSTS; s < sb; s += POSTS)
            for (double side : {-1.0, 1.0}) {
                vec3 base = point(s, side * (LANE + SHOULDER + 0.8), 0.0);
                const float w = 0.06f;
                m.box(base + vec3{-w, -0.3f, -w}, base + vec3{w, 0.80f, w}, white);
                m.box(base + vec3{-w - 0.004f, 0.80f, -w - 0.004f}, base + vec3{w + 0.004f, 0.98f, w + 0.004f}, dark);
                m.box(base + vec3{-w - 0.008f, 0.84f, -w - 0.008f}, base + vec3{w + 0.008f, 0.92f, w + 0.008f}, amber);
            }
        c.mesh.upload(m);
    }
};

inline int road::selfTest(std::uint32_t seed, double km) {
    road r(seed);
    const double L = km * 1000.0;
    while (r.lastS() < L + 10.0) r.extend();
    int fails = 0;
    auto fail = [&](const char *what, double s, double v) {
        if (fails++ < 10) std::printf("  FAIL %s at s = %.0f m: %.6g\n", what, s, v);
    };
    const double KMAX = 1.0 / 140.0 + 1e-9;
    const double KRATE = 2.0 * KMAX / 50.0 + 1e-9;  // fastest change: one curve into the opposite over 50 m
    double maxGrade = 0.0, maxHeading = 0.0, minR = 1e9, turnTotal = 0.0, prevZ = 1e300, maxCut = 0.0, maxFill = 0.0;
    for (std::size_t i = 1; i < r.samples.size() && static_cast<double>(i) <= L; i++) {
        const roadSample &a = r.samples[i - 1], &b = r.samples[i];
        double s = static_cast<double>(i);
        double step = std::hypot(b.x - a.x, b.z - a.z);
        if (std::fabs(step - 1.0) > 1e-3) fail("sample spacing", s, step);
        double dh = b.heading - a.heading;
        if (std::fabs(dh) > KMAX) fail("heading step", s, dh);
        if (std::fabs(dh - 0.5 * (a.k + b.k)) > 1e-4) fail("heading vs curvature", s, dh - 0.5 * (a.k + b.k));
        if (std::fabs(b.k - a.k) > KRATE) fail("curvature step", s, b.k - a.k);
        if (std::fabs(b.k) > 1e-9) minR = std::min(minR, 1.0 / std::fabs(b.k));
        maxHeading = std::max(maxHeading, std::fabs(b.heading));
        turnTotal += std::fabs(dh);
        if (b.heading > MAX_HEADING + 1e-6 || b.heading < -MAX_HEADING - 1e-6) fail("heading budget", s, b.heading);
        if (b.z >= prevZ) fail("road turns back (z)", s, b.z - prevZ);
        if (std::fabs(b.land - r.land.height(b.x, b.z)) > 1e-9) fail("land at the centre line", s, b.land);
        maxCut = std::max(maxCut, b.land - (b.y - LIFT));
        maxFill = std::max(maxFill, (b.y - LIFT) - b.land);
        prevZ = b.z;
        if (i >= 5 && i + 5 < r.samples.size()) {
            double g = (r.samples[i + 5].y - r.samples[i - 5].y) / 10.0;
            maxGrade = std::max(maxGrade, std::fabs(g));
        }
    }
    if (maxGrade > 0.10) fail("grade over 10 %", 0.0, maxGrade);
    // closest() finds points it was given
    std::mt19937 g(seed);
    for (int n = 0; n < 2000; n++) {
        double s = std::uniform_real_distribution<double>(100.0, L - 100.0)(g);
        double lat = std::uniform_real_distribution<double>(-5.0, 5.0)(g);
        roadSample c = r.at(s);
        double x = c.x + lat * std::cos(c.heading), z = c.z - lat * std::sin(c.heading);
        roadPoint p = r.closest(x, z, s + 20.0);
        if (std::fabs(p.s - s) > 0.05) fail("closest: s", s, p.s - s);
        if (std::fabs(p.lateral - lat) > 0.01) fail("closest: lateral", s, p.lateral - lat);
    }
    // the ground the car meets: the road's own level on the verge, the land beyond the corridor, and
    // no steps in between
    for (int n = 0; n < 2000; n++) {
        double s = std::uniform_real_distribution<double>(100.0, L - 100.0)(g);
        roadSample c = r.at(s);
        double lat = std::uniform_real_distribution<double>(-CORRIDOR - 10.0, CORRIDOR + 10.0)(g);
        double x = c.x + lat * std::cos(c.heading), z = c.z - lat * std::sin(c.heading);
        double h = r.groundHeight(x, z, s, 80.0);
        double l = r.land.height(x, z);
        if (std::fabs(lat) < FLAT - 0.5 && std::fabs(h - (c.y - LIFT)) > 0.02) fail("ground on the verge", s, h - (c.y - LIFT));
        if (std::fabs(lat) > CORRIDOR + 1.0 && std::fabs(h - l) > 1e-6) fail("ground beyond the corridor", s, h - l);
        double x2 = x + 0.05 * std::cos(c.heading), z2 = z - 0.05 * std::sin(c.heading);
        if (std::fabs(r.groundHeight(x2, z2, s, 80.0) - h) > 0.06) fail("corridor step", s, lat);
    }
    std::printf("road (seed %u, %.0f km): min radius %.0f m, max |heading| %.0f deg, turning %.0f deg/km, max grade %.1f %%, "
                "max cut %.1f m, fill %.1f m\n",
                seed, km, minR, maxHeading * 180.0 / PI, turnTotal * 180.0 / PI / km, maxGrade * 100.0, maxCut, maxFill);
    std::printf("road selftest: %s (%d failure%s)\n", fails ? "FAILED" : "passed", fails, fails == 1 ? "" : "s");
    return fails ? 1 : 0;
}
