// OpenGL 3.3 core: the platform's own headers, no loader library.
// macOS exports every core function from its OpenGL framework (<OpenGL/gl3.h>); Linux's libGL exports
// them too, declared by <GL/glext.h> with GL_GLEXT_PROTOTYPES (the Makefile defines it), as
// engine_sim already relies on. Include this before any engine_sim header: its common.hpp pulls in
// <SFML/OpenGL.hpp> (the legacy gl.h), which then only adds declarations we do not use.
#pragma once

#ifdef __APPLE__
#ifndef GL_SILENCE_DEPRECATION
#define GL_SILENCE_DEPRECATION
#endif
#define GL_DO_NOT_WARN_IF_MULTI_GL_VERSION_HEADERS_INCLUDED
#include <OpenGL/gl3.h>
#else
#include <GL/gl.h>
#include <GL/glext.h>
#endif

#include <stdexcept>
#include <string>

namespace gl {

inline GLuint compileShader(GLenum kind, const char *src, const char *what) {
    GLuint s = glCreateShader(kind);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[2048];
        glGetShaderInfoLog(s, sizeof log, nullptr, log);
        glDeleteShader(s);
        throw std::runtime_error(std::string(what) + (kind == GL_VERTEX_SHADER ? " vertex" : " fragment") +
                                 " shader: " + log);
    }
    return s;
}

// a linked program from GLSL 330 core sources; throws with the compiler's log on failure
inline GLuint program(const char *vs, const char *fs, const char *what) {
    GLuint v = compileShader(GL_VERTEX_SHADER, vs, what);
    GLuint f = compileShader(GL_FRAGMENT_SHADER, fs, what);
    GLuint p = glCreateProgram();
    glAttachShader(p, v);
    glAttachShader(p, f);
    glLinkProgram(p);
    glDeleteShader(v);
    glDeleteShader(f);
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[2048];
        glGetProgramInfoLog(p, sizeof log, nullptr, log);
        glDeleteProgram(p);
        throw std::runtime_error(std::string(what) + " program: " + log);
    }
    return p;
}

// the first GL error since the last call, by name; nullptr when none
inline const char *error() {
    switch (glGetError()) {
    case GL_NO_ERROR: return nullptr;
    case GL_INVALID_ENUM: return "GL_INVALID_ENUM";
    case GL_INVALID_VALUE: return "GL_INVALID_VALUE";
    case GL_INVALID_OPERATION: return "GL_INVALID_OPERATION";
    case GL_INVALID_FRAMEBUFFER_OPERATION: return "GL_INVALID_FRAMEBUFFER_OPERATION";
    case GL_OUT_OF_MEMORY: return "GL_OUT_OF_MEMORY";
    default: return "GL error";
    }
}

}  // namespace gl
