#pragma once

#include <algorithm>
#include <cmath>

namespace sr2::pose::detail {

struct Vec3 { float x, y, z; };
struct Quat { float x, y, z, w; };
inline Vec3 read3(const float* a) { return {a[0], a[1], a[2]}; }
inline Quat read4(const float* a) { return {a[0], a[1], a[2], a[3]}; }
inline void write(float* a, Vec3 v) { a[0] = v.x; a[1] = v.y; a[2] = v.z; }
inline void write(float* a, Quat q) { a[0] = q.x; a[1] = q.y; a[2] = q.z; a[3] = q.w; }
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
inline Vec3 operator*(Vec3 a, float scale) { return {a.x*scale, a.y*scale, a.z*scale}; }
inline Vec3 cross(Vec3 a, Vec3 b) { return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x}; }
inline float dot(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
inline Vec3 rotate(Quat q, Vec3 v) {
    const Vec3 xyz{q.x,q.y,q.z};
    const Vec3 twice_cross = cross(xyz,v) * 2.f;
    return v + twice_cross * q.w + cross(xyz,twice_cross);
}
inline Quat compose(Quat a, Quat b) {
    const Vec3 av{a.x,a.y,a.z}, bv{b.x,b.y,b.z};
    const Vec3 xyz = av*b.w + bv*a.w + cross(av,bv);
    return {xyz.x, xyz.y, xyz.z, a.w*b.w - dot(av,bv)};
}
inline bool normalize(Quat& q) {
    const float norm_sq = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    if (!std::isfinite(norm_sq) || norm_sq < 1.e-12f) return false;
    const float scale = 1.f / std::sqrt(norm_sq);
    q = {q.x*scale, q.y*scale, q.z*scale, q.w*scale};
    return true;
}

inline float length(Vec3 v) { return std::sqrt(dot(v, v)); }
inline Vec3 unit(Vec3 v) {
    const float n = length(v);
    return n > 1.e-7f ? v * (1.f / n) : Vec3{};
}
inline Vec3 perpendicular(Vec3 v) {
    return unit(cross(v, std::abs(v.x) < .8f ? Vec3{1, 0, 0} : Vec3{0, 1, 0}));
}
inline Quat swing(Vec3 from, Vec3 to, Vec3 bend_axis) {
    from = unit(from);
    to = unit(to);
    const float cosine = std::clamp(dot(from, to), -1.f, 1.f);
    if (cosine > .999999f) return {0, 0, 0, 1};
    if (cosine < -.999999f) {
        Vec3 axis = unit(bend_axis - from * dot(bend_axis, from));
        if (dot(axis, axis) < .5f) axis = perpendicular(from);
        return {axis.x, axis.y, axis.z, 0};
    }
    const auto axis = cross(from, to);
    Quat turn{axis.x, axis.y, axis.z, 1.f + cosine};
    normalize(turn);
    return turn;
}

} // namespace sr2::pose::detail
