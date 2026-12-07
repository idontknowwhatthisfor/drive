// meshes: position, normal and colour per vertex, built on the CPU and drawn from one VAO each
#pragma once
#include "gl.hpp"
#include "mathx.hpp"

struct vertex {
    vec3 pos, normal, colour;
};

struct meshData {
    std::vector<vertex> v;
    std::vector<std::uint32_t> idx;

    // a quad a-b-c-d, counter-clockwise seen from the side it faces
    void quad(vec3 a, vec3 b, vec3 c, vec3 d, vec3 colour) {
        vec3 n = normalize(cross(b - a, d - a));
        auto base = static_cast<std::uint32_t>(v.size());
        for (vec3 p : {a, b, c, d}) v.push_back({p, n, colour});
        for (std::uint32_t k : {0u, 1u, 2u, 0u, 2u, 3u}) idx.push_back(base + k);
    }

    // a triangle a-b-c, counter-clockwise seen from the side it faces
    void tri(vec3 a, vec3 b, vec3 c, vec3 colour) {
        vec3 n = normalize(cross(b - a, c - a));
        auto base = static_cast<std::uint32_t>(v.size());
        for (vec3 p : {a, b, c}) v.push_back({p, n, colour});
        for (std::uint32_t k : {0u, 1u, 2u}) idx.push_back(base + k);
    }

    // an axis-aligned box with flat-shaded faces
    void box(vec3 lo, vec3 hi, vec3 colour) {
        vec3 p[8];
        for (int k = 0; k < 8; k++) p[k] = {k & 1 ? hi.x : lo.x, k & 2 ? hi.y : lo.y, k & 4 ? hi.z : lo.z};
        quad(p[0], p[4], p[6], p[2], colour);  // -x
        quad(p[1], p[3], p[7], p[5], colour);  // +x
        quad(p[0], p[1], p[5], p[4], colour);  // -y
        quad(p[2], p[6], p[7], p[3], colour);  // +y
        quad(p[0], p[2], p[3], p[1], colour);  // -z
        quad(p[4], p[5], p[7], p[6], colour);  // +z
    }
};

class gpuMesh {
public:
    gpuMesh() = default;
    gpuMesh(const gpuMesh &) = delete;
    gpuMesh &operator=(const gpuMesh &) = delete;
    ~gpuMesh() { release(); }

    // attribute locations: 0 position, 1 normal, 2 colour (every shader here uses them)
    void upload(const meshData &d) {
        release();
        glGenVertexArrays(1, &vao);
        glGenBuffers(1, &vbo);
        glGenBuffers(1, &ibo);
        glBindVertexArray(vao);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(d.v.size() * sizeof(vertex)), d.v.data(), GL_STATIC_DRAW);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ibo);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, static_cast<GLsizeiptr>(d.idx.size() * sizeof(std::uint32_t)), d.idx.data(), GL_STATIC_DRAW);
        const auto stride = static_cast<GLsizei>(sizeof(vertex));
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void *>(offsetof(vertex, pos)));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void *>(offsetof(vertex, normal)));
        glEnableVertexAttribArray(2);
        glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void *>(offsetof(vertex, colour)));
        glBindVertexArray(0);
        count = static_cast<GLsizei>(d.idx.size());
    }
    void draw() const {
        glBindVertexArray(vao);
        glDrawElements(GL_TRIANGLES, count, GL_UNSIGNED_INT, nullptr);
        glBindVertexArray(0);
    }
    // per-instance data for drawInstanced: `floats` per instance, as attribute 3 (the first four, a
    // vec4) and 4 (the fifth, if any), advancing once per instance
    void instances(const std::vector<float> &data, int floats) {
        if (!vao) return;
        glBindVertexArray(vao);
        if (!instanceVbo) glGenBuffers(1, &instanceVbo);
        glBindBuffer(GL_ARRAY_BUFFER, instanceVbo);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(data.size() * sizeof(float)), data.data(), GL_DYNAMIC_DRAW);
        const auto stride = static_cast<GLsizei>(floats * static_cast<int>(sizeof(float)));
        glEnableVertexAttribArray(3);
        glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, stride, nullptr);
        glVertexAttribDivisor(3, 1);
        if (floats > 4) {
            glEnableVertexAttribArray(4);
            glVertexAttribPointer(4, 1, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void *>(4 * sizeof(float)));
            glVertexAttribDivisor(4, 1);
        }
        glBindVertexArray(0);
        instanceCount = static_cast<GLsizei>(data.size() / static_cast<std::size_t>(floats));
    }
    void drawInstanced() const {
        if (!instanceCount) return;
        glBindVertexArray(vao);
        glDrawElementsInstanced(GL_TRIANGLES, count, GL_UNSIGNED_INT, nullptr, instanceCount);
        glBindVertexArray(0);
    }

private:
    GLuint vao = 0, vbo = 0, ibo = 0, instanceVbo = 0;
    GLsizei count = 0, instanceCount = 0;
    void release() {
        if (instanceVbo) glDeleteBuffers(1, &instanceVbo);
        instanceVbo = 0;
        instanceCount = 0;
        if (ibo) glDeleteBuffers(1, &ibo);
        if (vbo) glDeleteBuffers(1, &vbo);
        if (vao) glDeleteVertexArrays(1, &vao);
        vao = vbo = ibo = 0;
        count = 0;
    }
};
