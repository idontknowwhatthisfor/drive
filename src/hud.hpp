// the HUD: text and flat panels drawn over the frame in pixels. The window is an sf::Window (an
// OpenGL 3.3 core context, which sfml-graphics cannot draw into), so the text is drawn here: the glyphs
// come from sf::Font (engine_sim's Space Mono), rendered at a few sizes into its pages, copied out and
// packed into one texture of our own, then drawn as quads with a tiny shader.
#pragma once
#include "gl.hpp"
#include "mathx.hpp"
#include <SFML/Graphics/Font.hpp>
#include <SFML/Graphics/Image.hpp>
#include <SFML/Graphics/Texture.hpp>
#include <array>
#include <string>
#include <vector>

struct rgba {
    float r, g, b, a;
};

class hudLayer {
public:
    enum size { SMALL, MEDIUM, LARGE, SIZES };
    static constexpr unsigned PIXELS[SIZES] = {15, 22, 64};

    ~hudLayer() {
        if (prog) glDeleteProgram(prog);
        if (tex) glDeleteTextures(1, &tex);
        if (vbo) glDeleteBuffers(1, &vbo);
        if (vao) glDeleteVertexArrays(1, &vao);
    }

    // the glyphs (printable ASCII) at each size, from a font file. SFML renders them with a context of
    // its own: the caller makes the window's current again afterwards
    bool loadFont(const std::string &file) {
        sf::Font font;
        if (!font.openFromFile(file)) return false;
        sf::Image pages[SIZES];
        for (int s = 0; s < SIZES; s++) {
            for (char32_t ch = 32; ch < 127; ch++) {
                const sf::Glyph &g = font.getGlyph(ch, PIXELS[s], false);
                glyph &out = glyphs[s][ch - 32];
                out.advance = g.advance;
                out.x0 = g.bounds.position.x;
                out.y0 = g.bounds.position.y;
                out.w = g.bounds.size.x;
                out.h = g.bounds.size.y;
                out.tx = g.textureRect.position.x;
                out.ty = g.textureRect.position.y;
                out.tw = g.textureRect.size.x;
                out.th = g.textureRect.size.y;
            }
            lineHeight[s] = font.getLineSpacing(PIXELS[s]);
            pages[s] = font.getTexture(PIXELS[s]).copyToImage();
        }
        // stack the pages into one image
        unsigned W = 0, H = 0;
        for (const sf::Image &p : pages) {
            W = std::max(W, p.getSize().x);
            H += p.getSize().y;
        }
        atlas.assign(static_cast<std::size_t>(W) * H, 0);
        unsigned y = 0;
        for (int s = 0; s < SIZES; s++) {
            const sf::Image &p = pages[s];
            const std::uint8_t *px = p.getPixelsPtr();
            for (unsigned j = 0; j < p.getSize().y; j++)
                for (unsigned i = 0; i < p.getSize().x; i++)
                    atlas[static_cast<std::size_t>(y + j) * W + i] = px[(static_cast<std::size_t>(j) * p.getSize().x + i) * 4 + 3];
            for (glyph &g : glyphs[s]) g.ty += static_cast<int>(y);
            y += p.getSize().y;
        }
        atlasW = W;
        atlasH = H;
        return true;
    }

    // GL objects (in the window's context, after loadFont)
    void init() {
        prog = gl::program(R"(#version 330 core
layout(location = 0) in vec2 aPos;
layout(location = 1) in vec2 aUv;
layout(location = 2) in vec4 aColour;
uniform vec2 uScreen;
out vec2 vUv;
out vec4 vColour;
void main() {
    vUv = aUv;
    vColour = aColour;
    gl_Position = vec4(aPos.x / uScreen.x * 2.0 - 1.0, 1.0 - aPos.y / uScreen.y * 2.0, 0.0, 1.0);
})", R"(#version 330 core
in vec2 vUv;
in vec4 vColour;
uniform sampler2D uAtlas;
out vec4 colour;
void main() {
    float a = vUv.x < 0.0 ? 1.0 : texture(uAtlas, vUv).r;
    colour = vec4(vColour.rgb, vColour.a * a);
})", "hud");
        glGenTextures(1, &tex);
        glBindTexture(GL_TEXTURE_2D, tex);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, static_cast<GLsizei>(atlasW), static_cast<GLsizei>(atlasH), 0, GL_RED, GL_UNSIGNED_BYTE, atlas.data());
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glGenVertexArrays(1, &vao);
        glGenBuffers(1, &vbo);
        glBindVertexArray(vao);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        const auto stride = static_cast<GLsizei>(sizeof(vtx));
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void *>(offsetof(vtx, x)));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void *>(offsetof(vtx, u)));
        glEnableVertexAttribArray(2);
        glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void *>(offsetof(vtx, c)));
        glBindVertexArray(0);
    }

    // collect a frame's panels and text, then draw them all at once (end)
    void begin(float width, float height) {
        screenW = width;
        screenH = height;
        verts.clear();
    }
    void rect(float x, float y, float w, float h, rgba c) { quad(x, y, x + w, y + h, -1.f, -1.f, -1.f, -1.f, c); }

    // text with its baseline at y, starting at x (align 0), centred on it (0.5) or ending at it (1);
    // returns its width
    float text(float x, float y, size s, const std::string &str, rgba c, float align = 0.f) {
        float w = width(s, str);
        float pen = std::round(x - w * align);
        for (char ch : str) {
            if (ch < 32 || ch > 126) continue;
            const glyph &g = glyphs[s][ch - 32];
            if (g.tw > 0 && g.th > 0) {
                float x0 = pen + g.x0, y0 = std::round(y) + g.y0;
                quad(x0, y0, x0 + g.w, y0 + g.h, static_cast<float>(g.tx) / atlasW, static_cast<float>(g.ty) / atlasH,
                     static_cast<float>(g.tx + g.tw) / atlasW, static_cast<float>(g.ty + g.th) / atlasH, c);
            }
            pen += g.advance;
        }
        return w;
    }
    float width(size s, const std::string &str) const {
        float w = 0.f;
        for (char ch : str)
            if (ch >= 32 && ch <= 126) w += glyphs[s][ch - 32].advance;
        return w;
    }
    float line(size s) const { return lineHeight[s]; }

    void end() {
        if (verts.empty()) return;
        glDisable(GL_DEPTH_TEST);
        glDisable(GL_CULL_FACE);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glUseProgram(prog);
        glUniform2f(glGetUniformLocation(prog, "uScreen"), screenW, screenH);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, tex);
        glUniform1i(glGetUniformLocation(prog, "uAtlas"), 0);
        glBindVertexArray(vao);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(verts.size() * sizeof(vtx)), verts.data(), GL_STREAM_DRAW);
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(verts.size()));
        glBindVertexArray(0);
        glDisable(GL_BLEND);
        glEnable(GL_CULL_FACE);
        glEnable(GL_DEPTH_TEST);
    }

private:
    struct glyph {
        float advance = 0.f, x0 = 0.f, y0 = 0.f, w = 0.f, h = 0.f;
        int tx = 0, ty = 0, tw = 0, th = 0;
    };
    struct vtx {
        float x, y, u, v;
        float c[4];
    };
    std::array<std::array<glyph, 95>, SIZES> glyphs{};
    float lineHeight[SIZES] = {};
    std::vector<std::uint8_t> atlas;
    unsigned atlasW = 1, atlasH = 1;
    GLuint prog = 0, tex = 0, vao = 0, vbo = 0;
    float screenW = 1.f, screenH = 1.f;
    std::vector<vtx> verts;

    void quad(float x0, float y0, float x1, float y1, float u0, float v0, float u1, float v1, rgba c) {
        vtx a{x0, y0, u0, v0, {c.r, c.g, c.b, c.a}}, b{x1, y0, u1, v0, {c.r, c.g, c.b, c.a}};
        vtx d{x0, y1, u0, v1, {c.r, c.g, c.b, c.a}}, e{x1, y1, u1, v1, {c.r, c.g, c.b, c.a}};
        for (const vtx &v : {a, b, e, a, e, d}) verts.push_back(v);
    }
};
