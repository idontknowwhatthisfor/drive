// the world renderer: per-frame view, one shared atmosphere (sun, ambient, sky, fog, the car's lamps),
// and the passes that use it: a shadow map of the sun, sky, ground, scenery, lit meshes. Colours are
// linear; each fragment shader converts to sRGB at the end.
//
// Shadows: one map of what is near the camera seen from the sun (an orthographic box SHADOW_HALF m
// either way, centred a little ahead of the camera and moved in whole texels so its edges do not
// crawl), with the trees and rocks and the posts in it (the car has a simple shape of its own,
// drawGroundShape); everything lit reads it with a 4-tap
// filtered comparison.
//
// The ground is the land eased to the road (road.hpp's corridor). The GPU cannot search the road for
// the closest point, so the road's level and the distance from it are drawn from above into a
// texture around the camera (the corridor map) whenever the road or the map's place changes; the
// ground and the scenery read it.
#pragma once
#include "gl.hpp"
#include "mathx.hpp"
#include "mesh.hpp"
#include "noise.hpp"
#include "road.hpp"
#include "scenery.hpp"

// the light and air, the same in every pass so fog meets the sky at the horizon
struct atmosphere {
    vec3 sunDir = normalize(vec3{0.45f, 0.62f, 0.35f});  // towards the sun
    vec3 sunColour = {1.00f, 0.90f, 0.76f};
    vec3 skyAmbient = {0.30f, 0.38f, 0.50f};   // light from above (normals facing up)
    vec3 groundAmbient = {0.16f, 0.15f, 0.11f};  // bounce from below
    vec3 zenith = {0.11f, 0.24f, 0.54f};
    vec3 horizon = {0.62f, 0.66f, 0.70f};
    float fogDensity = 1.f / 900.f;  // exp2 fog: ~1/e at 900 m
    float night = 0.f;               // 0 .. 1: stars, and the lamps' own glow
    // the car's headlamps (render-relative), pointing along lampDir; lampPower 0: off
    vec3 lampPos[2] = {{0, 0, 0}, {0, 0, 0}};
    vec3 lampDir = {0.f, 0.f, -1.f};
    float lampPower = 0.f;
    float glow = 0.3f;               // how bright lamps' own colours shine (more at night)
};

// what one frame is seen from. Positions here are render-relative: world minus `origin`
struct frameView {
    dvec3 origin;  // world position of the render origin
    vec3 eye;      // camera, render-relative
    vec3 right, up, forward;
    float tanHalfFov = 0.5f, aspect = 1.f;
    mat4 viewProj;
};

namespace shaders {

// sky colour along a direction, light, shadow, sRGB conversion, fog: shared by every fragment shader
inline const char *ATMOS = R"(
uniform vec3 uSunDir, uSunColour, uSkyAmbient, uGroundAmbient, uZenith, uHorizon, uEye;
uniform float uFogDensity, uNight, uGlow;
uniform vec3 uLampPos[2];
uniform vec3 uLampDir;
uniform float uLampPower;
uniform sampler2DShadow uShadow;
uniform mat4 uShadowMat;  // render-relative -> the shadow map's [0, 1] box
uniform float uShadowOn;
// how much of the sun reaches p (normal n): 1 lit .. 0 in shadow
float sunShadow(vec3 p, vec3 n) {
    if (uShadowOn < 0.5) return 1.0;
    vec4 s = uShadowMat * vec4(p + n * 0.06, 1.0);
    vec3 q = s.xyz / s.w;
    if (q.x <= 0.0 || q.x >= 1.0 || q.y <= 0.0 || q.y >= 1.0 || q.z >= 1.0) return 1.0;
    vec2 t = vec2(1.0) / vec2(textureSize(uShadow, 0));
    float sum = 0.0;
    sum += texture(uShadow, vec3(q.xy + vec2(-0.7, -0.7) * t, q.z - 0.0006));
    sum += texture(uShadow, vec3(q.xy + vec2(0.7, -0.7) * t, q.z - 0.0006));
    sum += texture(uShadow, vec3(q.xy + vec2(-0.7, 0.7) * t, q.z - 0.0006));
    sum += texture(uShadow, vec3(q.xy + vec2(0.7, 0.7) * t, q.z - 0.0006));
    // fade out towards the map's edges, so its end is not a line
    vec2 e = min(q.xy, 1.0 - q.xy);
    return mix(1.0, sum * 0.25, smoothstep(0.0, 0.08, min(e.x, e.y)));
}
vec3 skyColour(vec3 d) {
    float h = clamp(d.y, 0.0, 1.0);
    vec3 c = mix(uHorizon, uZenith, pow(h, 0.55));
    float s = max(dot(d, uSunDir), 0.0);
    c += uSunColour * (0.30 * pow(s, 8.0) + 6.0 * pow(s, 900.0));  // glow and disc
    return c;
}
vec3 lit(vec3 albedo, vec3 n, vec3 p) {
    float sun = max(dot(n, uSunDir), 0.0);
    if (sun > 0.0) sun *= sunShadow(p, n);
    vec3 light = uSunColour * sun + mix(uGroundAmbient, uSkyAmbient, n.y * 0.5 + 0.5);
    // the headlamps: two cones, brightest along the axis, falling off with distance
    if (uLampPower > 0.0) {
        for (int i = 0; i < 2; i++) {
            vec3 L = uLampPos[i] - p;
            float d = length(L);
            vec3 l = L / max(d, 1e-3);
            float cone = smoothstep(0.88, 0.975, dot(-l, uLampDir));
            light += vec3(1.0, 0.94, 0.82) * uLampPower * cone * max(dot(n, l), 0.0) / (1.0 + d * d * 0.0035);
        }
    }
    return albedo * light;
}
vec3 fogged(vec3 c, vec3 worldPos) {
    vec3 d = worldPos - uEye;
    float dist = length(d);
    float f = 1.0 - exp(-pow(dist * uFogDensity, 2.0));
    vec3 dir = d / max(dist, 1e-4);
    return mix(c, skyColour(vec3(dir.x, max(dir.y, 0.0) * 0.3, dir.z)), f);
}
vec3 toSrgb(vec3 c) { return pow(max(c, 0.0), vec3(1.0 / 2.2)); }
)";

inline const char *MESH_VS = R"(#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec3 aColour;
uniform mat4 uViewProj, uModel;
out vec3 vPos, vNormal, vColour;
void main() {
    vec4 w = uModel * vec4(aPos, 1.0);
    vPos = w.xyz;
    vNormal = mat3(uModel) * aNormal;  // rotations and translations only: no inverse-transpose needed
    vColour = aColour;
    gl_Position = uViewProj * w;
})";

// a colour past 1 in every channel is a lamp: the part past 1 is its colour, lit as usual and also
// shining by itself (uGlow, more at night)
inline const char *MESH_FS_MAIN = R"(
in vec3 vPos, vNormal, vColour;
out vec4 colour;
void main() {
    bool lamp = min(vColour.r, min(vColour.g, vColour.b)) > 1.0;
    vec3 albedo = lamp ? vColour - 1.0 : vColour;
    vec3 c = lit(albedo, normalize(vNormal), vPos);
    if (lamp) c += albedo * uGlow;
    colour = vec4(toSrgb(fogged(c, vPos)), 1.0);
})";

// the ground's height in GLSL, for the vertex shaders that stand on it: the land (terrain::field's
// twin, its small octaves fading with distance) eased to the road's level by the corridor map
inline std::string groundGlsl() {
    return terrain::field::glsl() + road::corridorGlsl() + R"(
uniform vec3 uEye;
uniform sampler2D uCorridor;  // r: the road's level, g: m from its centre line (far: none near)
uniform vec2 uCorridorMin;    // render-relative corner of the map
uniform float uCorridorSize;  // m across it
// at render-relative p, dist m from the eye: (height, m from the road)
vec2 groundAt(vec2 p, float dist) {
    float land = terrainHeight(p + uTerrainOffset, dist);
    vec2 c = textureLod(uCorridor, (p - uCorridorMin) / uCorridorSize, 0.0).rg;
    return vec2(corridor(land, c.r, c.g), c.g);
}
)";
}

// the ground: a grid around the camera, displaced on the GPU by groundAt, so the road (built on the
// CPU from the same functions) sits exactly on it. Its grass pattern comes from world position
// (render-relative + uPatternOffset, the origin wrapped to the pattern's period so it stays small)
inline std::string groundVs() {
    return std::string("#version 330 core\n") + groundGlsl() + R"(
layout(location = 0) in vec3 aPos;
uniform mat4 uViewProj;
uniform vec2 uGridCenter;
out vec3 vPos, vNormal;
out float vRoad;
void main() {
    vec2 p = aPos.xz + uGridCenter;  // render-relative
    float dist = length(p - uEye.xz);
    vec2 g = groundAt(p, dist);
    float e = max(1.0, dist * 0.01);
    float dx = groundAt(p + vec2(e, 0.0), dist).x - g.x;
    float dz = groundAt(p + vec2(0.0, e), dist).x - g.x;
    vNormal = normalize(vec3(-dx / e, 1.0, -dz / e));
    vPos = vec3(p.x, g.x, p.y);
    vRoad = g.y;
    gl_Position = uViewProj * vec4(vPos, 1.0);
})";
}

// the ground's colour: grass, lusher then sandy in the low ground, drier then rocky on the high, bare
// earth and rock on steep banks, and a mown verge along the road
inline std::string groundFsMain() {
    char defs[128];
    std::snprintf(defs, sizeof defs, "\nconst float VERGE = %.3f;\n", road::FLAT);
    return std::string(defs) + R"(
in vec3 vPos, vNormal;
in float vRoad;
uniform vec2 uPatternOffset;
out vec4 colour;
float hash(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
// value noise that repeats every n lattice cells, so the pattern tiles on PATTERN_PERIOD
float vnoise(vec2 p, float n) {
    vec2 i = floor(p), f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    vec2 i1 = mod(i + 1.0, n);
    i = mod(i, n);
    return mix(mix(hash(i), hash(vec2(i1.x, i.y)), u.x), mix(hash(vec2(i.x, i1.y)), hash(i1), u.x), u.y);
}
void main() {
    vec2 p = vPos.xz + uPatternOffset;
    // every scale divides the 1000 m period (uPatternOffset wraps by it): 25, 100, 400 cells
    float n = vnoise(p / 40.0, 25.0) * 0.6 + vnoise(p / 10.0, 100.0) * 0.3 + vnoise(p / 2.5, 400.0) * 0.1;
    float big = vnoise(p / 200.0, 5.0);  // patches a few hundred m across
    vec3 n3 = normalize(vNormal);
    float slope = 1.0 - n3.y, h = vPos.y;
    vec3 grass = mix(vec3(0.09, 0.15, 0.04), vec3(0.24, 0.29, 0.10), n);
    vec3 lush = vec3(0.05, 0.12, 0.03) * (0.8 + 0.4 * n);
    vec3 dry = vec3(0.30, 0.27, 0.14) * (0.85 + 0.3 * n);
    vec3 sand = vec3(0.45, 0.40, 0.27) * (0.85 + 0.3 * n);
    vec3 rock = vec3(0.27, 0.26, 0.24) * (0.7 + 0.6 * n);
    vec3 earth = vec3(0.21, 0.15, 0.09) * (0.8 + 0.4 * n);
    vec3 c = grass;
    c = mix(c, lush, smoothstep(-6.0, -20.0, h + 8.0 * (big - 0.5)) * 0.7);
    c = mix(c, sand, smoothstep(-24.0, -30.0, h + 10.0 * (big - 0.5) + 3.0 * n));
    c = mix(c, dry, smoothstep(12.0, 26.0, h + 10.0 * (big - 0.5)) * 0.7);
    c = mix(c, rock, smoothstep(28.0, 34.0, h + 12.0 * (big - 0.5) + 5.0 * n));
    c = mix(c, dry, smoothstep(0.02, 0.07, slope) * 0.5);
    c = mix(c, mix(earth, rock, smoothstep(0.4, 0.7, n)), smoothstep(0.06, 0.12, slope));
    float verge = 1.0 - smoothstep(VERGE - 1.5, VERGE + 1.0, vRoad);
    c = mix(c, vec3(0.15, 0.23, 0.07) * (0.9 + 0.2 * n), verge * 0.75);
    colour = vec4(toSrgb(fogged(lit(c, n3, vPos), vPos)), 1.0);
})";
}

inline const char *SKY_VS = R"(#version 330 core
uniform vec3 uRight, uUp, uForward;
uniform float uTanHalfFov, uAspect;
out vec3 vDir;
void main() {
    vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2) * 2.0 - 1.0;  // (-1,-1) (3,-1) (-1,3)
    vDir = uForward + p.x * uTanHalfFov * uAspect * uRight + p.y * uTanHalfFov * uUp;
    gl_Position = vec4(p, 1.0, 1.0);
})";

// the sky, and at night stars: a sparse hash over directions, fading in towards the zenith
inline const char *SKY_FS_MAIN = R"(
in vec3 vDir;
out vec4 colour;
float starHash(vec3 c) { return fract(sin(dot(c, vec3(12.9898, 78.233, 37.719))) * 43758.5453); }
void main() {
    vec3 d = normalize(vDir);
    vec3 c = skyColour(vec3(d.x, max(d.y, 0.0), d.z));
    if (uNight > 0.0 && d.y > 0.02) {
        vec3 cell = floor(d * 420.0);
        float h = starHash(cell);
        if (h > 0.9975) {
            vec3 centre = (cell + 0.5) / 420.0;
            float b = smoothstep(0.0022, 0.0, length(d - normalize(centre)));
            c += vec3(0.9, 0.92, 1.0) * b * (h - 0.9975) / 0.0025 * uNight * smoothstep(0.02, 0.25, d.y) * 1.4;
        }
    }
    colour = vec4(toSrgb(c), 1.0);
})";

inline std::string fragment(const std::string &body) { return std::string("#version 330 core\n") + ATMOS + body; }

// the corridor map: drawn from above, each fragment the road's level and the distance from its
// centre line; where strips overlap the nearer road wins (the depth is the distance)
inline const char *CORRIDOR_VS = R"(#version 330 core
layout(location = 0) in vec3 aPos;     // relative to the map's corner; y: the road's level
layout(location = 2) in vec3 aColour;  // x: m across the road, signed
uniform float uSize;
out float vLevel, vAcross;
void main() {
    vLevel = aPos.y;
    vAcross = aColour.x;
    gl_Position = vec4(aPos.xz / uSize * 2.0 - 1.0, 0.0, 1.0);
})";
inline const char *CORRIDOR_FS = R"(#version 330 core
in float vLevel, vAcross;
uniform float uDepthScale;
layout(location = 0) out vec2 o;
void main() {
    o = vec2(vLevel, abs(vAcross));
    gl_FragDepth = abs(vAcross) * uDepthScale;
})";

// scenery, instanced: each instance (attribute 3: x, z from uInstanceOrigin, scale, angle; 4: tint)
// stands on groundAt, or is dropped when the road is within uClear m of it, and shrinks away towards
// uFar m from the eye
inline std::string sceneryVs() {
    return std::string("#version 330 core\n") + groundGlsl() + R"(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec3 aColour;
layout(location = 3) in vec4 aInstance;
layout(location = 4) in float aTint;
uniform mat4 uViewProj;
uniform vec2 uInstanceOrigin;  // render-relative
uniform float uFar, uClear;
uniform vec2 uRange;  // m from the eye this mesh is drawn over (its level of detail)
out vec3 vPos, vNormal, vColour;
void main() {
    vec2 rel = uInstanceOrigin + aInstance.xy;
    float dist = length(rel - uEye.xz);
    vec2 g = dist >= uRange.x && dist < uRange.y ? groundAt(rel, dist) : vec2(0.0);
    float sc = aInstance.z * (1.0 - smoothstep(uFar * 0.82, uFar, dist));
    if (dist < uRange.x || dist >= uRange.y || g.y < uClear || sc <= 0.0) {
        vPos = vNormal = vColour = vec3(0.0);
        gl_Position = vec4(2.0, 2.0, 2.0, 1.0);  // every vertex the same point outside: nothing drawn
        return;
    }
    float c = cos(aInstance.w), s = sin(aInstance.w);
    vec3 lp = aPos * sc;
    lp.xz = vec2(c * lp.x + s * lp.z, -s * lp.x + c * lp.z);
    vec3 n = aNormal;
    n.xz = vec2(c * n.x + s * n.z, -s * n.x + c * n.z);
    vPos = vec3(rel.x, g.x, rel.y) + lp;
    vNormal = n;
    vColour = aColour * (0.75 + 0.5 * aTint);
    gl_Position = uViewProj * vec4(vPos, 1.0);
})";
}

}  // namespace shaders

class worldRenderer {
public:
    atmosphere air;

    void init() {
        meshProg = gl::program(shaders::MESH_VS, shaders::fragment(shaders::MESH_FS_MAIN).c_str(), "mesh");
        groundProg = gl::program(shaders::groundVs().c_str(), shaders::fragment(shaders::groundFsMain()).c_str(), "ground");
        skyProg = gl::program(shaders::SKY_VS, shaders::fragment(shaders::SKY_FS_MAIN).c_str(), "sky");
        corridorProg = gl::program(shaders::CORRIDOR_VS, shaders::CORRIDOR_FS, "corridor");
        boxProg = gl::program(R"(#version 330 core
layout(location = 0) in vec3 aPos;
uniform mat4 uViewProj;
void main() { gl_Position = uViewProj * vec4(aPos, 1.0); })", R"(#version 330 core
uniform float uAlpha;
out vec4 colour;
void main() { colour = vec4(0.0, 0.0, 0.0, uAlpha); })", "ground box");
        glGenVertexArrays(1, &boxVao);
        glGenBuffers(1, &boxVbo);
        glBindVertexArray(boxVao);
        glBindBuffer(GL_ARRAY_BUFFER, boxVbo);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), nullptr);
        glBindVertexArray(0);
        sceneryProg = gl::program(shaders::sceneryVs().c_str(), shaders::fragment(shaders::MESH_FS_MAIN).c_str(), "scenery");
        // the samplers' units, fixed: the corridor map on 0, the shadow map on 1 (a depth sampler and a
        // colour one must never share a unit, even before the first frame sets them)
        for (GLuint p : {meshProg, groundProg, skyProg, sceneryProg}) {
            glUseProgram(p);
            glUniform1i(glGetUniformLocation(p, "uCorridor"), 0);
            glUniform1i(glGetUniformLocation(p, "uShadow"), 1);
        }
        glUseProgram(0);
        conifer.upload(scenery::conifer());
        coniferFar.upload(scenery::coniferFar());
        broadleaf.upload(scenery::broadleaf());
        broadleafFar.upload(scenery::broadleafFar());
        rocks.upload(scenery::rock());

        // the corridor map: RG32F (level, distance), and a depth buffer so the nearer road wins
        glGenTextures(1, &corridorTex);
        glBindTexture(GL_TEXTURE_2D, corridorTex);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RG32F, CORRIDOR_RES, CORRIDOR_RES, 0, GL_RG, GL_FLOAT, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
        const float none[4] = {0.f, NO_ROAD, 0.f, 0.f};
        glTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, none);
        glGenRenderbuffers(1, &corridorDepth);
        glBindRenderbuffer(GL_RENDERBUFFER, corridorDepth);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT16, CORRIDOR_RES, CORRIDOR_RES);
        glGenFramebuffers(1, &corridorFbo);
        glBindFramebuffer(GL_FRAMEBUFFER, corridorFbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, corridorTex, 0);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, corridorDepth);
        if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
            throw std::runtime_error("the corridor map's framebuffer is incomplete");
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glGenVertexArrays(1, &emptyVao);  // the sky's full-screen triangle has no attributes, but core needs a VAO

        // the shadow map: depth only, compared in the lookup (filtered: 2 x 2 hardware PCF per tap)
        glGenTextures(1, &shadowTex);
        glBindTexture(GL_TEXTURE_2D, shadowTex);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, SHADOW_RES, SHADOW_RES, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
        // a 1 x 1 stand-in for the shadow sampler while the real map is being drawn into
        glGenTextures(1, &dummyShadowTex);
        glBindTexture(GL_TEXTURE_2D, dummyShadowTex);
        const float one = 1.f;
        glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, 1, 1, 0, GL_DEPTH_COMPONENT, GL_FLOAT, &one);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
        glGenFramebuffers(1, &shadowFbo);
        glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, shadowTex, 0);
        glDrawBuffer(GL_NONE);
        glReadBuffer(GL_NONE);
        if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
            throw std::runtime_error("the shadow map's framebuffer is incomplete");
        glBindFramebuffer(GL_FRAMEBUFFER, 0);

        // the ground grid: (2 GRID_N + 1)^2 vertices, about 1.5 m apart under the camera and spreading
        // to ~90 m at GROUND_HALF (offset(i) = 1.5 i + c i^3). Flat here; the shader lifts each vertex
        meshData g;
        const int N = GRID_N;
        const float c3 = (GROUND_HALF - 1.5f * N) / static_cast<float>(N * N * N);
        auto off = [c3](int i) { return 1.5f * i + c3 * static_cast<float>(i * i * i); };
        const int W = 2 * N + 1;
        g.v.reserve(static_cast<std::size_t>(W * W));
        for (int j = -N; j <= N; j++)
            for (int i = -N; i <= N; i++) g.v.push_back({{off(i), 0.f, off(j)}, {0.f, 1.f, 0.f}, {1.f, 1.f, 1.f}});
        for (int j = 0; j < W - 1; j++)
            for (int i = 0; i < W - 1; i++) {
                auto a = static_cast<std::uint32_t>(j * W + i), b = a + 1, d = a + static_cast<std::uint32_t>(W), c = d + 1;
                // counter-clockwise from above: x right, z towards the viewer
                for (std::uint32_t k : {a, d, c, a, c, b}) g.idx.push_back(k);
            }
        ground.upload(g);

        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LESS);
        glEnable(GL_CULL_FACE);
        glCullFace(GL_BACK);
        glFrontFace(GL_CCW);
    }
    ~worldRenderer() {
        if (boxVbo) glDeleteBuffers(1, &boxVbo);
        if (boxVao) glDeleteVertexArrays(1, &boxVao);
        for (GLuint p : {meshProg, groundProg, skyProg, corridorProg, sceneryProg, boxProg})
            if (p) glDeleteProgram(p);
        if (emptyVao) glDeleteVertexArrays(1, &emptyVao);
        if (corridorFbo) glDeleteFramebuffers(1, &corridorFbo);
        if (corridorDepth) glDeleteRenderbuffers(1, &corridorDepth);
        if (corridorTex) glDeleteTextures(1, &corridorTex);
        if (shadowFbo) glDeleteFramebuffers(1, &shadowFbo);
        if (shadowTex) glDeleteTextures(1, &shadowTex);
        if (dummyShadowTex) glDeleteTextures(1, &dummyShadowTex);
    }

    bool shadows = true;  // the sun's shadows (when it is up)

    // the shadow pass, before begin(): when the sun is up, draws the scenery near the camera into the
    // shadow map and returns true; the caller then draws its own casters with drawMesh (the car, the
    // road's posts) and calls endShadows(). Returns false (nothing to draw) at night or with shadows off
    bool beginShadows(const frameView &v, const road &rd) {
        view = v;
        shadowOn = false;
        if (!shadows || air.sunDir.y < 0.02f || std::max({air.sunColour.x, air.sunColour.y, air.sunColour.z}) < 0.01f) return false;
        const terrain::field &land = rd.terrainField();
        updateCorridor(rd, v);
        updateScenery(land, v);
        // the box: centred ahead of the camera on the ground plane, seen down the sun's direction
        vec3 flat = normalize(vec3{v.forward.x, 0.f, v.forward.z});
        vec3 centre = v.eye + flat * static_cast<float>(SHADOW_HALF * 0.6);
        centre.y = v.eye.y - 2.f;
        vec3 sun = normalize(air.sunDir);
        vec3 side = normalize(cross(sun, vec3{0.f, 1.f, 0.f}));
        vec3 upL = cross(side, sun);
        // whole texels in the light's plane, so the edges do not crawl as the camera moves; measured
        // in world coordinates (origin + render-relative) so it also holds when the origin jumps
        const double texel = 2.0 * SHADOW_HALF / SHADOW_RES;
        dvec3 cw = v.origin + dvec3{centre.x, centre.y, centre.z};
        double a = cw.x * side.x + cw.y * side.y + cw.z * side.z, b = cw.x * upL.x + cw.y * upL.y + cw.z * upL.z;
        double da = std::floor(a / texel) * texel - a, db = std::floor(b / texel) * texel - b;
        centre = centre + side * static_cast<float>(da) + upL * static_cast<float>(db);
        mat4 lightView = lookAt(centre + sun * 400.f, centre, upL);
        const float h = static_cast<float>(SHADOW_HALF), n = 1.f, f = 900.f;
        mat4 ortho = identity();
        ortho.at(0, 0) = 1.f / h;
        ortho.at(1, 1) = 1.f / h;
        ortho.at(2, 2) = -2.f / (f - n);
        ortho.at(2, 3) = -(f + n) / (f - n);
        lightViewProj = ortho * lightView;
        mat4 bias = identity();
        for (int k = 0; k < 3; k++) {
            bias.at(k, k) = 0.5f;
            bias.at(k, 3) = 0.5f;
        }
        shadowMat = bias * lightViewProj;

        glGetIntegerv(GL_VIEWPORT, savedViewport);
        glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo);
        glViewport(0, 0, SHADOW_RES, SHADOW_RES);
        glClear(GL_DEPTH_BUFFER_BIT);
        glCullFace(GL_FRONT);  // the back faces cast: no acne on the lit side (and the flat road casts nothing)
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(1.5f, 3.f);
        inShadowPass = true;
        view.viewProj = lightViewProj;
        drawSceneryPass(land, true);
        glUseProgram(meshProg);
        setAtmosphere(meshProg);
        return true;
    }
    void endShadows() {
        glDisable(GL_POLYGON_OFFSET_FILL);
        glCullFace(GL_BACK);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glViewport(savedViewport[0], savedViewport[1], savedViewport[2], savedViewport[3]);
        inShadowPass = false;
        shadowOn = true;
    }

    // start a frame: the corridor map if the road or the camera moved it, then clear, sky, ground and
    // scenery. The caller then draws meshes with drawMesh, the road with drawRoad
    void begin(const frameView &v, const road &rd) {
        view = v;
        inShadowPass = false;
        const terrain::field &land = rd.terrainField();
        updateCorridor(rd, v);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        // sky first, behind everything: no depth test or writes (it sits on the far plane, which the
        // cleared depth would reject)
        glDisable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
        glUseProgram(skyProg);
        setAtmosphere(skyProg);
        glUniform3f(glGetUniformLocation(skyProg, "uRight"), v.right.x, v.right.y, v.right.z);
        glUniform3f(glGetUniformLocation(skyProg, "uUp"), v.up.x, v.up.y, v.up.z);
        glUniform3f(glGetUniformLocation(skyProg, "uForward"), v.forward.x, v.forward.y, v.forward.z);
        glUniform1f(glGetUniformLocation(skyProg, "uTanHalfFov"), v.tanHalfFov);
        glUniform1f(glGetUniformLocation(skyProg, "uAspect"), v.aspect);
        glBindVertexArray(emptyVao);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        glBindVertexArray(0);
        glDepthMask(GL_TRUE);
        glEnable(GL_DEPTH_TEST);

        // ground under the camera, its vertices on a fixed world lattice (the grid moves in GRID_SNAP
        // steps; the render origin is a multiple of it), its height and pattern from world position
        glUseProgram(groundProg);
        setAtmosphere(groundProg);
        setGround(groundProg, land);
        setMatrices(groundProg, identity());
        auto snap = [](double origin, float eye) {
            double w = origin + eye;
            return static_cast<float>(std::floor(w / GRID_SNAP) * GRID_SNAP - origin);
        };
        glUniform2f(glGetUniformLocation(groundProg, "uGridCenter"), snap(v.origin.x, v.eye.x), snap(v.origin.z, v.eye.z));
        // the pattern repeats every PATTERN_PERIOD (grid lines and noise both divide it), so the origin
        // is wrapped to it: the pattern stays continuous when the origin jumps, and the offset small
        auto wrap = [](double a) { return static_cast<float>(a - std::floor(a / PATTERN_PERIOD) * PATTERN_PERIOD); };
        glUniform2f(glGetUniformLocation(groundProg, "uPatternOffset"), wrap(v.origin.x), wrap(v.origin.z));
        ground.draw();

        // scenery over the land around the camera
        drawSceneryPass(land, false);

        glUseProgram(meshProg);
        setAtmosphere(meshProg);
    }

    void drawMesh(const gpuMesh &m, const mat4 &model) {
        setMatrices(meshProg, model);
        m.draw();
    }

    // the road: a few cm above the land, which the coarser ground grid only approximates, so it is
    // pulled towards the camera in depth (by more far away, where the grid is coarse and depth precision
    // too) to always win over the ground under it
    void drawRoad(const gpuMesh &m, const mat4 &model) {
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(-1.f, -4.f);
        drawMesh(m, model);
        glDisable(GL_POLYGON_OFFSET_FILL);
    }

    // a flat dark shape on the ground (the car's shadow): a convex outline, render-relative, in order
    // round it, darkening what is under it by `alpha` (blended, no depth writes, pulled forward past
    // the road)
    void drawGroundShape(const std::vector<vec3> &outline, float alpha) {
        if (alpha <= 0.f || outline.size() < 3) return;
        std::vector<float> v;
        for (std::size_t k = 1; k + 1 < outline.size(); k++)  // a fan from the first corner
            for (const vec3 &p : {outline[0], outline[k], outline[k + 1]}) v.insert(v.end(), {p.x, p.y, p.z});
        glUseProgram(boxProg);
        glUniformMatrix4fv(glGetUniformLocation(boxProg, "uViewProj"), 1, GL_FALSE, view.viewProj.m.data());
        glUniform1f(glGetUniformLocation(boxProg, "uAlpha"), alpha);
        glBindVertexArray(boxVao);
        glBindBuffer(GL_ARRAY_BUFFER, boxVbo);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(v.size() * sizeof(float)), v.data(), GL_STREAM_DRAW);
        glDisable(GL_CULL_FACE);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(-2.f, -8.f);
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(v.size() / 3));
        glDisable(GL_POLYGON_OFFSET_FILL);
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
        glEnable(GL_CULL_FACE);
        glBindVertexArray(0);
        glUseProgram(meshProg);
    }

    static constexpr int GRID_N = 128;                // ground grid: 2 GRID_N + 1 vertices a side
    static constexpr double GRID_SNAP = 32.0;         // m: the grid follows the camera in these steps
    static constexpr float GROUND_HALF = 4000.f;      // m: fog hides it long before the edge
    static constexpr double PATTERN_PERIOD = 1000.0;  // m: the ground pattern's repeat
    static constexpr int CORRIDOR_RES = 1536;         // the corridor map's texels a side
    static constexpr double CORRIDOR_TEXEL = 4.0;     // m a texel: it covers 6144 m around the camera
    static constexpr double CORRIDOR_SNAP = 256.0;    // m: the map moves in these steps
    static constexpr float NO_ROAD = 1.0e4f;          // the distance where no road was drawn
    static constexpr double TREE_FAR = 1300.0, ROCK_FAR = 700.0;  // m: scenery is drawn this far
    static constexpr double TREE_LOD = 250.0;         // m: trees are simpler beyond this
    static constexpr double SCENERY_SNAP = 128.0;     // m: where it stands is worked out again in these steps
    static constexpr int SHADOW_RES = 2048;           // the shadow map's texels a side
    static constexpr double SHADOW_HALF = 75.0;       // m: it covers this far either way (7 cm texels)

private:
    GLuint boxProg = 0, boxVao = 0, boxVbo = 0;
    GLuint meshProg = 0, groundProg = 0, skyProg = 0, corridorProg = 0, sceneryProg = 0, emptyVao = 0;
    GLuint corridorTex = 0, corridorDepth = 0, corridorFbo = 0, shadowTex = 0, shadowFbo = 0, dummyShadowTex = 0;
    mat4 lightViewProj = identity(), shadowMat = identity();
    bool inShadowPass = false, shadowOn = false;
    GLint savedViewport[4] = {0, 0, 1, 1};

    // the scenery, instanced; into the shadow map only what is near (the map's reach) and in full detail
    void drawSceneryPass(const terrain::field &land, bool shadow) {
        glUseProgram(sceneryProg);
        setAtmosphere(sceneryProg);
        setGround(sceneryProg, land);
        setMatrices(sceneryProg, identity());
        updateScenery(land, view);
        glUniform2f(glGetUniformLocation(sceneryProg, "uInstanceOrigin"), static_cast<float>(sceneryCentre.x - view.origin.x),
                    static_cast<float>(sceneryCentre.z - view.origin.z));
        const double reach = shadow ? SHADOW_HALF * 2.2 : 1e9;
        const struct {
            const gpuMesh &mesh;
            double from, to, far, clear;
        } kinds[] = {
            {conifer, 0.0, TREE_LOD, TREE_FAR, road::FLAT + 4.0},
            {coniferFar, TREE_LOD, TREE_FAR, TREE_FAR, road::FLAT + 4.0},
            {broadleaf, 0.0, TREE_LOD, TREE_FAR, road::FLAT + 4.0},
            {broadleafFar, TREE_LOD, TREE_FAR, TREE_FAR, road::FLAT + 4.0},
            {rocks, 0.0, ROCK_FAR, ROCK_FAR, road::FLAT + 1.0},
        };
        for (const auto &k : kinds) {
            if (k.from >= reach) continue;
            glUniform2f(glGetUniformLocation(sceneryProg, "uRange"), static_cast<float>(k.from), static_cast<float>(std::min(k.to, reach)));
            glUniform1f(glGetUniformLocation(sceneryProg, "uFar"), static_cast<float>(k.far));
            glUniform1f(glGetUniformLocation(sceneryProg, "uClear"), static_cast<float>(k.clear));
            k.mesh.drawInstanced();
        }
    }
    gpuMesh ground, conifer, coniferFar, broadleaf, broadleafFar, rocks, corridorStrip;
    frameView view;
    dvec3 corridorCorner;      // world position of the map's corner (x, z)
    int corridorVersion = -1;  // the road's version it was drawn from
    dvec3 sceneryCentre = {1e300, 0.0, 1e300};  // world (x, z) the scenery was placed around
    std::unique_ptr<scenery::placer> placer;
    const terrain::field *placerFor = nullptr;

    // place the scenery again when the camera has moved its snapped centre: out to the drawing distance
    // plus a snap step, so the centre can lag the camera by that much
    void updateScenery(const terrain::field &land, const frameView &v) {
        auto snap = [](double a) { return std::floor(a / SCENERY_SNAP + 0.5) * SCENERY_SNAP; };
        dvec3 c = {snap(v.origin.x + v.eye.x), 0.0, snap(v.origin.z + v.eye.z)};
        if (c.x == sceneryCentre.x && c.z == sceneryCentre.z) return;
        sceneryCentre = c;
        if (!placer || placerFor != &land) {  // it keeps a reference to the road's land
            placer = std::make_unique<scenery::placer>(land);
            placerFor = &land;
        }
        std::vector<float> placed[3];
        placer->gather(c.x, c.z, TREE_FAR + SCENERY_SNAP, ROCK_FAR + SCENERY_SNAP, placed);
        // trees in two levels of detail; each list covers its range from wherever the camera is
        // within a snap step of the centre (the shader picks by the actual distance)
        auto split = [](const std::vector<float> &all, std::vector<float> &nearList, std::vector<float> &farList) {
            const double reach = SCENERY_SNAP * 0.75;  // farther than the camera can be from the centre
            for (std::size_t n = 0; n < all.size(); n += 5) {
                double d = std::hypot(all[n], all[n + 1]);
                auto it = all.begin() + static_cast<std::ptrdiff_t>(n);
                if (d < TREE_LOD + reach) nearList.insert(nearList.end(), it, it + 5);
                if (d > TREE_LOD - reach) farList.insert(farList.end(), it, it + 5);
            }
        };
        std::vector<float> nearC, farC, nearB, farB;
        split(placed[0], nearC, farC);
        split(placed[1], nearB, farB);
        conifer.instances(nearC, 5);
        coniferFar.instances(farC, 5);
        broadleaf.instances(nearB, 5);
        broadleafFar.instances(farB, 5);
        rocks.instances(placed[2], 5);
    }

    // redraw the corridor map when the road changed or the camera has moved its snapped centre
    void updateCorridor(const road &rd, const frameView &v) {
        const double size = CORRIDOR_RES * CORRIDOR_TEXEL;
        auto snap = [](double a) { return std::floor(a / CORRIDOR_SNAP + 0.5) * CORRIDOR_SNAP; };
        dvec3 corner = {snap(v.origin.x + v.eye.x) - size * 0.5, 0.0, snap(v.origin.z + v.eye.z) - size * 0.5};
        if (corridorVersion == rd.version() && corner.x == corridorCorner.x && corner.z == corridorCorner.z) return;
        corridorVersion = rd.version();
        corridorCorner = corner;
        corridorStrip.upload(rd.corridorStrip(corner));

        GLint vp[4];
        glGetIntegerv(GL_VIEWPORT, vp);
        glBindFramebuffer(GL_FRAMEBUFFER, corridorFbo);
        glViewport(0, 0, CORRIDOR_RES, CORRIDOR_RES);
        glClearColor(0.f, NO_ROAD, 0.f, 0.f);
        glClearDepth(1.0);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glDisable(GL_CULL_FACE);
        glUseProgram(corridorProg);
        glUniform1f(glGetUniformLocation(corridorProg, "uSize"), static_cast<float>(size));
        glUniform1f(glGetUniformLocation(corridorProg, "uDepthScale"), static_cast<float>(1.0 / (road::CORRIDOR + 1.0)));
        corridorStrip.draw();
        glEnable(GL_CULL_FACE);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glViewport(vp[0], vp[1], vp[2], vp[3]);
        glClearColor(0.f, 0.f, 0.f, 1.f);
    }

    // the uniforms groundGlsl reads (uEye comes with the atmosphere)
    void setGround(GLuint p, const terrain::field &land) {
        auto wrapLand = [](double a) { return static_cast<float>(a - std::floor(a / terrain::PERIOD) * terrain::PERIOD); };
        glUniform2f(glGetUniformLocation(p, "uTerrainOffset"), wrapLand(view.origin.x), wrapLand(view.origin.z));
        GLuint salts[terrain::NUM_OCTAVES];
        for (int o = 0; o < terrain::NUM_OCTAVES; o++) salts[o] = land.salt(o);
        glUniform1uiv(glGetUniformLocation(p, "uSalt"), terrain::NUM_OCTAVES, salts);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, corridorTex);
        glUniform1i(glGetUniformLocation(p, "uCorridor"), 0);
        glUniform2f(glGetUniformLocation(p, "uCorridorMin"), static_cast<float>(corridorCorner.x - view.origin.x),
                    static_cast<float>(corridorCorner.z - view.origin.z));
        glUniform1f(glGetUniformLocation(p, "uCorridorSize"), static_cast<float>(CORRIDOR_RES * CORRIDOR_TEXEL));
    }

    void setMatrices(GLuint p, const mat4 &model) {
        glUniformMatrix4fv(glGetUniformLocation(p, "uViewProj"), 1, GL_FALSE, view.viewProj.m.data());
        glUniformMatrix4fv(glGetUniformLocation(p, "uModel"), 1, GL_FALSE, model.m.data());
    }
    void setAtmosphere(GLuint p) {
        auto v3 = [&](const char *n, vec3 c) { glUniform3f(glGetUniformLocation(p, n), c.x, c.y, c.z); };
        v3("uSunDir", air.sunDir);
        v3("uSunColour", air.sunColour);
        v3("uSkyAmbient", air.skyAmbient);
        v3("uGroundAmbient", air.groundAmbient);
        v3("uZenith", air.zenith);
        v3("uHorizon", air.horizon);
        v3("uEye", view.eye);
        glUniform1f(glGetUniformLocation(p, "uFogDensity"), air.fogDensity);
        glUniform1f(glGetUniformLocation(p, "uNight"), air.night);
        glUniform1f(glGetUniformLocation(p, "uGlow"), air.glow);
        glUniform3fv(glGetUniformLocation(p, "uLampPos"), 2, &air.lampPos[0].x);
        v3("uLampDir", air.lampDir);
        glUniform1f(glGetUniformLocation(p, "uLampPower"), air.lampPower);
        // the shadow map on unit 1 (not while drawing into it)
        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, inShadowPass ? dummyShadowTex : shadowTex);
        glUniform1i(glGetUniformLocation(p, "uShadow"), 1);
        glUniformMatrix4fv(glGetUniformLocation(p, "uShadowMat"), 1, GL_FALSE, shadowMat.m.data());
        glUniform1f(glGetUniformLocation(p, "uShadowOn"), shadowOn && !inShadowPass ? 1.f : 0.f);
        glActiveTexture(GL_TEXTURE0);
    }
};
