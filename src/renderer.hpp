// the world renderer: per-frame view, one shared atmosphere (sun, ambient, sky, fog), and the passes that
// use it: sky, ground, lit meshes. Colours are linear; each fragment shader converts to sRGB at the end.
#pragma once
#include "gl.hpp"
#include "mathx.hpp"
#include "mesh.hpp"

// the light and air, the same in every pass so fog meets the sky at the horizon
struct atmosphere {
    vec3 sunDir = normalize(vec3{0.45f, 0.62f, 0.35f});  // towards the sun
    vec3 sunColour = {1.00f, 0.90f, 0.76f};
    vec3 skyAmbient = {0.30f, 0.38f, 0.50f};   // light from above (normals facing up)
    vec3 groundAmbient = {0.16f, 0.15f, 0.11f};  // bounce from below
    vec3 zenith = {0.11f, 0.24f, 0.54f};
    vec3 horizon = {0.62f, 0.66f, 0.70f};
    float fogDensity = 1.f / 900.f;  // exp2 fog: ~1/e at 900 m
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

// sky colour along a direction, sRGB conversion, fog: shared by every fragment shader
inline const char *ATMOS = R"(
uniform vec3 uSunDir, uSunColour, uSkyAmbient, uGroundAmbient, uZenith, uHorizon, uEye;
uniform float uFogDensity;
vec3 skyColour(vec3 d) {
    float h = clamp(d.y, 0.0, 1.0);
    vec3 c = mix(uHorizon, uZenith, pow(h, 0.55));
    float s = max(dot(d, uSunDir), 0.0);
    c += uSunColour * (0.30 * pow(s, 8.0) + 6.0 * pow(s, 900.0));  // glow and disc
    return c;
}
vec3 lit(vec3 albedo, vec3 n) {
    float sun = max(dot(n, uSunDir), 0.0);
    vec3 amb = mix(uGroundAmbient, uSkyAmbient, n.y * 0.5 + 0.5);
    return albedo * (uSunColour * sun + amb);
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

inline const char *MESH_FS_MAIN = R"(
in vec3 vPos, vNormal, vColour;
out vec4 colour;
void main() {
    vec3 c = lit(vColour, normalize(vNormal));
    colour = vec4(toSrgb(fogged(c, vPos)), 1.0);
})";

// the ground: a flat sheet under the camera, its pattern from world position (render-relative +
// uPatternOffset, the origin wrapped to the pattern's period so it stays small)
inline const char *GROUND_FS_MAIN = R"(
in vec3 vPos, vNormal, vColour;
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
// 1 on a line of the given period and width (m), anti-aliased: a line thinner than a pixel is drawn a
// pixel wide and dimmed to match, and lines fade out where their spacing nears the pixel size (moire)
float gridLine(vec2 p, float period, float width) {
    vec2 q = abs(fract(p / period + 0.5) - 0.5) * period;
    vec2 w = fwidth(p);
    vec2 drawn = max(vec2(width), w);
    vec2 l = (1.0 - smoothstep(drawn * 0.5, drawn * 0.5 + w, q)) * (width / drawn);
    vec2 fade = 1.0 - smoothstep(vec2(0.04), vec2(0.15), w / period);
    return max(l.x * fade.x, l.y * fade.y);
}
void main() {
    vec2 p = vPos.xz + uPatternOffset;
    // every scale divides the 1000 m period (uPatternOffset wraps by it): 25, 100, 400 cells
    float n = vnoise(p / 40.0, 25.0) * 0.6 + vnoise(p / 10.0, 100.0) * 0.3 + vnoise(p / 2.5, 400.0) * 0.1;
    vec3 grass = mix(vec3(0.09, 0.15, 0.04), vec3(0.24, 0.29, 0.10), n);
    float minor = gridLine(p, 5.0, 0.10), major = gridLine(p, 50.0, 0.40);
    vec3 c = mix(grass, vec3(0.42, 0.42, 0.30), max(minor * 0.55, major * 0.9));
    c = lit(c, vec3(0.0, 1.0, 0.0));
    colour = vec4(toSrgb(fogged(c, vPos)), 1.0);
})";

inline const char *SKY_VS = R"(#version 330 core
uniform vec3 uRight, uUp, uForward;
uniform float uTanHalfFov, uAspect;
out vec3 vDir;
void main() {
    vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2) * 2.0 - 1.0;  // (-1,-1) (3,-1) (-1,3)
    vDir = uForward + p.x * uTanHalfFov * uAspect * uRight + p.y * uTanHalfFov * uUp;
    gl_Position = vec4(p, 1.0, 1.0);
})";

inline const char *SKY_FS_MAIN = R"(
in vec3 vDir;
out vec4 colour;
void main() {
    vec3 d = normalize(vDir);
    colour = vec4(toSrgb(skyColour(vec3(d.x, max(d.y, 0.0), d.z))), 1.0);
})";

inline std::string fragment(const char *body) { return std::string("#version 330 core\n") + ATMOS + body; }

}  // namespace shaders

class worldRenderer {
public:
    atmosphere air;

    void init() {
        meshProg = gl::program(shaders::MESH_VS, shaders::fragment(shaders::MESH_FS_MAIN).c_str(), "mesh");
        groundProg = gl::program(shaders::MESH_VS, shaders::fragment(shaders::GROUND_FS_MAIN).c_str(), "ground");
        skyProg = gl::program(shaders::SKY_VS, shaders::fragment(shaders::SKY_FS_MAIN).c_str(), "sky");
        glGenVertexArrays(1, &emptyVao);  // the sky's full-screen triangle has no attributes, but core needs a VAO

        // the ground sheet: one quad, GROUND_HALF around the camera, moved with it every frame
        meshData g;
        const float H = GROUND_HALF;
        g.quad({-H, 0.f, H}, {H, 0.f, H}, {H, 0.f, -H}, {-H, 0.f, -H}, {1.f, 1.f, 1.f});
        ground.upload(g);

        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LESS);
        glEnable(GL_CULL_FACE);
        glCullFace(GL_BACK);
        glFrontFace(GL_CCW);
    }
    ~worldRenderer() {
        for (GLuint p : {meshProg, groundProg, skyProg})
            if (p) glDeleteProgram(p);
        if (emptyVao) glDeleteVertexArrays(1, &emptyVao);
    }

    // start a frame: clear, sky, ground. The caller then draws meshes with drawMesh
    void begin(const frameView &v) {
        view = v;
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

        // ground under the camera; its pattern keeps to the world
        glUseProgram(groundProg);
        setAtmosphere(groundProg);
        setMatrices(groundProg, translate({v.eye.x, 0.f, v.eye.z}));
        // the pattern repeats every PATTERN_PERIOD (grid lines and noise both divide it), so the origin
        // is wrapped to it: the pattern stays continuous when the origin jumps, and the offset small
        auto wrap = [](double a) { return static_cast<float>(a - std::floor(a / PATTERN_PERIOD) * PATTERN_PERIOD); };
        glUniform2f(glGetUniformLocation(groundProg, "uPatternOffset"), wrap(v.origin.x), wrap(v.origin.z));
        ground.draw();

        glUseProgram(meshProg);
        setAtmosphere(meshProg);
    }

    void drawMesh(const gpuMesh &m, const mat4 &model) {
        setMatrices(meshProg, model);
        m.draw();
    }

    static constexpr float GROUND_HALF = 6000.f;      // m: fog hides it long before the edge
    static constexpr double PATTERN_PERIOD = 1000.0;  // m: the ground pattern's repeat

private:
    GLuint meshProg = 0, groundProg = 0, skyProg = 0, emptyVao = 0;
    gpuMesh ground;
    frameView view;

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
    }
};
