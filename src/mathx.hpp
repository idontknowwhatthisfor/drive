// maths on top of engine_sim's common.hpp (vec3, mat4 column-major, perspective, translate, cross...)
//
// World axes: y up, the car starts heading along -z (GL's forward), x to its right. Metres.
// Positions that grow without bound (the car's) are kept in double (dvec3); everything handed to GL
// is relative to a render origin near the camera, so the floats stay precise however far you drive.
#pragma once
#include <src/common.hpp>  // engine_sim's (angle brackets: see drive.cpp)

struct dvec3 {
    double x = 0.0, y = 0.0, z = 0.0;
};
inline dvec3 operator+(dvec3 a, dvec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline dvec3 operator-(dvec3 a, dvec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline dvec3 operator*(dvec3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline vec3 toFloat(dvec3 a) { return {static_cast<float>(a.x), static_cast<float>(a.y), static_cast<float>(a.z)}; }

inline vec3 operator-(vec3 a) { return {-a.x, -a.y, -a.z}; }

// rotation about +y (counter-clockwise seen from above): yaw 0 faces -z
inline mat4 rotateY(float a) {
    mat4 r = identity();
    float c = std::cos(a), s = std::sin(a);
    r.at(0, 0) = c;  r.at(0, 2) = s;
    r.at(2, 0) = -s; r.at(2, 2) = c;
    return r;
}

// a camera at eye looking at target: the view matrix (world -> eye, eye looks down -z)
inline mat4 lookAt(vec3 eye, vec3 target, vec3 up) {
    vec3 f = normalize(target - eye);
    vec3 r = normalize(cross(f, up));
    vec3 u = cross(r, f);
    mat4 m = identity();
    m.at(0, 0) = r.x;  m.at(0, 1) = r.y;  m.at(0, 2) = r.z;  m.at(0, 3) = -dot(r, eye);
    m.at(1, 0) = u.x;  m.at(1, 1) = u.y;  m.at(1, 2) = u.z;  m.at(1, 3) = -dot(u, eye);
    m.at(2, 0) = -f.x; m.at(2, 1) = -f.y; m.at(2, 2) = -f.z; m.at(2, 3) = dot(f, eye);
    return m;
}

// the direction a yaw faces (yaw 0: -z), flat
inline vec3 headingDir(float yaw) { return {-std::sin(yaw), 0.f, -std::cos(yaw)}; }
