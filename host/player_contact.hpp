#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace sr2::player_contact {
using Vec = std::array<float, 3>;
inline Vec add(Vec a, Vec b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
inline Vec sub(Vec a, Vec b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
inline Vec mul(Vec v, float s) { return {v[0] * s, v[1] * s, v[2] * s}; }
inline float dot(Vec a, Vec b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
inline Vec cross(Vec a, Vec b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
inline Vec normalize(Vec v) {
    const float d = dot(v, v);
    return d > 1.e-8f ? mul(v, 1.f / std::sqrt(d)) : Vec{};
}
inline bool finite(Vec v) { return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]); }
inline float length(Vec v) { return std::sqrt(dot(v, v)); }
inline Vec mix(Vec a, Vec b, float t) { return add(a, mul(sub(b, a), t)); }
using Basis = std::array<Vec, 3>;
inline Vec turn(const Basis &b, Vec x) {
    return add(add(mul(b[0], x[0]), mul(b[1], x[1])), mul(b[2], x[2]));
}
inline Vec unturn(const Basis &b, Vec x) { return {dot(b[0], x), dot(b[1], x), dot(b[2], x)}; }
inline Basis basis(const float *q) {
    const float x = q[0], y = q[1], z = q[2], w = q[3];
    return {{{1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)},
             {2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)},
             {2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)}}};
}

struct Capsule {
    Vec a{}, b{};
    float radius{};
};
struct Body {
    Vec center{}, velocity{}, spin{}, box{};
    Basis axes{};
    float radius{}, half{}, mass{};
    Vec inertia{};
};
struct Nearest {
    Vec player{}, body{};
    float along{};
};

// Closest points on two finite segments, including degenerate spheres.
inline Nearest segments(Vec a, Vec b, Vec c, Vec d) {
    const Vec u = sub(b, a), v = sub(d, c), r = sub(a, c);
    const float aa = dot(u, u), bb = dot(u, v), cc = dot(v, v), dd = dot(u, r), ee = dot(v, r);
    float s = 0.f, t = 0.f;
    if (cc < 1.e-10f) {
        if (aa > 1.e-10f)
            s = std::clamp(-dd / aa, 0.f, 1.f);
    } else if (aa < 1.e-10f) {
        t = std::clamp(ee / cc, 0.f, 1.f);
    } else {
        const float denom = aa * cc - bb * bb;
        if (denom > 1.e-7f * aa * cc)
            s = std::clamp((bb * ee - cc * dd) / denom, 0.f, 1.f);
        t = (bb * s + ee) / cc;
        if (t < 0.f) {
            t = 0.f;
            s = std::clamp(-dd / aa, 0.f, 1.f);
        }
        if (t > 1.f) {
            t = 1.f;
            s = std::clamp((bb - dd) / aa, 0.f, 1.f);
        }
    }
    return {mix(a, b, s), mix(c, d, t), s};
}

// Minimize the exact squared distance between a segment and an oriented box.
// Between successive box-face crossings, that distance is quadratic.
inline Nearest box_distance(Vec a, Vec b, Vec center, const Basis &axes, Vec half) {
    const Vec start = unturn(axes, sub(a, center)), delta = unturn(axes, sub(b, a));
    std::array<float, 8> breaks{0, 1};
    int count = 2;
    for (int k = 0; k < 3; ++k)
        if (std::abs(delta[k]) > 1.e-8f) {
            for (float face : {-half[k], half[k]}) {
                const float t = (face - start[k]) / delta[k];
                if (t > 0 && t < 1)
                    breaks[count++] = t;
            }
        }
    std::sort(breaks.begin(), breaks.begin() + count);
    float best = std::numeric_limits<float>::infinity();
    Nearest nearest{};
    for (int i = 1; i < count; ++i) {
        const float lo = breaks[i - 1], hi = breaks[i], mid = (lo + hi) * .5f;
        float m = 0.f, n = 0.f;
        for (int k = 0; k < 3; ++k) {
            const float at = start[k] + mid * delta[k];
            if (at >= -half[k] && at <= half[k])
                continue;
            const float bound = at < 0 ? -half[k] : half[k];
            m += delta[k] * delta[k];
            n += delta[k] * (start[k] - bound);
        }
        const float t = m > 0 ? std::clamp(-n / m, lo, hi) : mid;
        const Vec p = add(start, mul(delta, t));
        const Vec q{std::clamp(p[0], -half[0], half[0]), std::clamp(p[1], -half[1], half[1]),
                    std::clamp(p[2], -half[2], half[2])};
        const Vec separation = sub(p, q);
        const float distance = dot(separation, separation);
        if (distance < best) {
            best = distance;
            nearest = {mix(a, b, t), add(center, turn(axes, q)), t};
        }
    }
    return nearest;
}

struct Contact {
    Vec at{}, normal{};
    float closing{}, depth{}, impulse{}, player_speed{};
};

inline Contact sweep(const Capsule &before, const Capsule &after, const Body &body, float dt, Vec support,
                     bool supported_foot = false) {
    const Vec da = sub(after.a, before.a), db = sub(after.b, before.b), travel = mul(body.velocity, dt);
    const bool boxed = body.box != Vec{};
    const float skin = after.radius + (boxed ? 0.f : body.radius);
    const float bound = std::max(length(da), length(db)) + length(travel) +
                        dt * length(body.spin) * (boxed ? length(body.box) : body.half);
    // Conservative advancement uses a bound on the speed of every point on
    // either shape. A fast capsule therefore cannot skip a thin forearm.
    float time = 0.f;
    for (int i = 0; i < 16; ++i) {
        const Vec a = mix(before.a, after.a, time), b = mix(before.b, after.b, time);
        const Vec center = add(body.center, mul(travel, time));
        const float angular_speed = length(body.spin);
        Basis axes = body.axes;
        if (angular_speed > 1.e-5f && time > 0.f) {
            const Vec axis = mul(body.spin, 1.f / angular_speed);
            const float angle = angular_speed * time * dt, c = std::cos(angle), s = std::sin(angle);
            for (auto &v : axes)
                v = add(add(mul(v, c), mul(cross(axis, v), s)), mul(axis, dot(axis, v) * (1.f - c)));
        }
        const Vec end = mul(axes[1], body.half);
        const Nearest pair = boxed ? box_distance(a, b, center, axes, body.box)
                                   : segments(a, b, sub(center, end), add(center, end));
        const Vec delta = sub(pair.body, pair.player);
        const float gap = length(delta) - skin;
        if (gap > 0.0002f) {
            if (bound < gap || time >= 1.f)
                return {};
            const float next = time + (gap - .0001f) / bound;
            if (next > 1.f)
                return {};
            time = next;
            continue;
        }
        const Vec velocity = mul(mix(da, db, pair.along), 1.f / dt);
        Vec normal = normalize(delta);
        if (normal == Vec{})
            normal = normalize(sub(center, pair.player));
        if (normal == Vec{})
            normal = normalize(sub(velocity, body.velocity));
        if (normal == Vec{})
            return {};
        // A road already supports the contacted limb. Resolve horizontal
        // pressure along it instead of driving a foot or hand into the road.
        const float into_floor = dot(normal, support);
        if (into_floor < 0 && (supported_foot || std::abs(dot(velocity, support)) < .25f * length(velocity))) {
            normal = normalize(sub(normal, mul(support, into_floor)));
            if (normal == Vec{})
                return {};
        }
        const Vec point = boxed ? pair.body : sub(pair.body, mul(normal, body.radius));
        const Vec arm = sub(point, center);
        const float closing = dot(sub(velocity, add(body.velocity, cross(body.spin, arm))), normal);
        if (!(closing > .035f))
            return {};
        // Use the minimum principal moment as a conservative rotational
        // effective mass bound. Rotation can only reduce the normal impulse.
        const float min_i = std::min({body.inertia[0], body.inertia[1], body.inertia[2]});
        if (!(body.mass > 0.f && min_i > 0.f))
            return {};
        const Vec torque = cross(arm, normal);
        const float effective = 1.f / (1.f / body.mass + dot(torque, torque) / min_i);
        const float penetration = std::max(0.f, -gap);
        const float correction = std::min(closing * .25f, penetration * .18f / dt);
        return {sub(point, mul(travel, time)),      normal,          closing, penetration,
                effective * (closing + correction), length(velocity)};
    }
    return {};
}
} // namespace sr2::player_contact
