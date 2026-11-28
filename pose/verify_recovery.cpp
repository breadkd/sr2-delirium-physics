#include "recovery_pose.hpp"
#include "standing_pose.hpp"
#include "../mod/recovery_timing.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace {
using Q = std::array<float, 4>;
constexpr double pi = std::numbers::pi_v<double>;
constexpr Q identity{0, 0, 0, 1};
constexpr Q sentinel{3, 4, 5, 6};

void require(bool value, const char* message) {
    if (!value)
        throw std::runtime_error(message);
}
double dot(const Q& a, const Q& b) {
    double d = 0;
    for (unsigned i = 0; i < 4; ++i)
        d += double(a[i]) * b[i];
    return d;
}
Q neg(Q q) {
    for (auto& c : q)
        c = -c;
    return q;
}
Q rotate(double degrees) {
    const double h = degrees * pi / 360., s = std::sin(h);
    return {static_cast<float>(s * .36), static_cast<float>(s * .48), static_cast<float>(s * .8),
            static_cast<float>(std::cos(h))};
}
Q compose(Q a, Q b) {
    return {a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
            a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
            a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
            a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]};
}
double rotation_error(const Q& a, const Q& b) {
    const double ratio = std::abs(dot(a, b)) / std::sqrt(dot(a, a) * dot(b, b));
    return std::acos(std::clamp(ratio, 0., 1.)) * 360. / pi;
}
Q shortest(Q a, Q b, double w) {
    double d = dot(a, b) / std::sqrt(dot(a, a) * dot(b, b));
    if (d < 0) {
        b = neg(b);
        d = -d;
    }
    const double th = std::acos(std::clamp(d, -1., 1.));
    const double x = th < 1.e-5 ? 1. - w : std::sin((1. - w) * th) / std::sin(th);
    const double y = th < 1.e-5 ? w : std::sin(w * th) / std::sin(th);
    Q r;
    for (unsigned i = 0; i < 4; ++i)
        r[i] = static_cast<float>(x * a[i] + y * b[i]);
    return r;
}
struct Sample {
    Q shown;
    bool changed;
};
Sample sample(sr2::pose::RecoveryRotation& state, Q a, Q b, float weight) {
    Q out = sentinel;
    const bool changed = state.interpolate(a.data(), b.data(), weight, out.data());
    if (!changed)
        require(out == sentinel, "Ordinary native output was overwritten");
    return {changed ? out : shortest(a, b, weight), changed};
}

void measured_crossing() {
    for (int direction : {-1, 1}) {
        sr2::pose::RecoveryRotation r;
        auto before = sample(r, identity, rotate(direction * 179.27), .45995f);
        auto after = sample(r, identity, rotate(direction * 180.91), .50798f);
        require(!before.changed && after.changed,
                "Lost a continuous animated destination crossing 180 degrees");
        const double stock =
            rotation_error(before.shown, shortest(identity, rotate(direction * 180.91), .50798));
        const double fixed = rotation_error(before.shown, after.shown);
        require(stock > 173.3 && stock < 173.6 && fixed > 9.3 && fixed < 9.6 &&
                    rotation_error(after.shown, rotate(direction * 180.91 * .50798)) < .003,
                "Captured get-up crossing failed its independent angular prediction");
        if (direction == 1)
            std::printf("Forearm control crossing 179.27 -> 180.91 degrees: native output step %.3f, "
                        "continuous step %.3f degrees.\n",
                        stock, fixed);
    }
}

void ordinary_and_restart() {
    sr2::pose::RecoveryRotation state;
    for (int i = 0; i <= 90; ++i) {
        // Arbitrary quaternion representations, with a rapid genuine reversal.
        const double degrees = 160. * std::sin(i * .065);
        auto s = sample(state, i % 3 ? identity : neg(identity),
                        i % 2 ? rotate(degrees) : neg(rotate(degrees)), i / 90.f);
        require(!s.changed && rotation_error(s.shown, rotate(degrees * i / 90.)) < .003,
                "Ordinary native or genuine fast rotation changed");
    }
    state.reset();
    sample(state, identity, rotate(170), .4f);
    require(sample(state, identity, rotate(190), .5f).changed, "Missing long branch before restart");
    require(!sample(state, identity, rotate(190), .01f).changed,
            "New get-up inherited its predecessor's branch");
    sample(state, identity, rotate(168), .5f);
    const Q other{0, .5f, 0, .8660254f};
    require(!sample(state, other, compose(other, rotate(192)), .6f).changed,
            "A changed native source retained an old branch");
    state.reset();
    sample(state, identity, rotate(172), .2f);
    require(sample(state, identity, rotate(186), .3f).changed, "Missing outward crossing");
    require(!sample(state, identity, rotate(174), .4f).changed,
            "Reversed destination did not return to stock");
    require(!sample(state, identity, rotate(190), 1.f).changed, "A completed animation endpoint was altered");
}

void antipodes_and_rate() {
    const Q source{.3f, .4f, 0, .8660254f};
    for (int hz : {15, 30, 60, 120, 240}) {
        sr2::pose::RecoveryRotation state;
        for (int sample_index = 0; sample_index <= hz; ++sample_index) {
            const float t = float(sample_index) / hz;
            const double degrees = 135. + 360. * t;
            Q target = compose(source, rotate(degrees));
            if (sample_index % 3 == 0)
                target = neg(target);
            const auto actual = sample(state, sample_index % 2 ? neg(source) : source, target, t);
            require(rotation_error(actual.shown, compose(source, rotate(degrees * t))) < .004,
                    "Rotating through the quaternion antipode lost its interpolation plane or depended on "
                    "frame rate");
        }
    }
    sr2::pose::RecoveryRotation state;
    for (int i = 0; i <= 200; ++i)
        require(!sample(state, i % 2 ? neg(source) : source, i % 3 ? source : neg(source), i / 200.f).changed,
                "Equivalent static input quaternions caused an invented spin");
    state.reset();
    sample(state, identity, rotate(179.9), .1f);
    for (double degrees : {185., 275., 350., 359.9999, 360., 360.0001, 359.9999, 359., 340.}) {
        const auto a = sample(state, identity, rotate(degrees), .55f);
        require(rotation_error(a.shown, rotate(degrees * .55)) < .004,
                "Antipodal hold/reversal broke continuity");
    }
    const Q invalid{std::numeric_limits<float>::quiet_NaN(), 0, 0, 1};
    Q out = sentinel;
    require(!state.interpolate(invalid.data(), identity.data(), .5f, out.data()) && out == sentinel &&
                !state.interpolate(identity.data(), identity.data(), std::numeric_limits<float>::infinity(),
                                   out.data()) &&
                !state.interpolate(identity.data(), identity.data(), .4f, nullptr),
            "Invalid state wrote a rotation");
}

void returning_locomotion_target() {
    namespace math = sr2::pose::detail;
    sr2::pose::Rig rig;
    rig.names = {"Root", "L-Thigh", "L-Calf", "L-Foot", "R-UpperArmTwist1", "R-Hand"};
    rig.native_parents = {-1, 0, 1, 2, 0, 4};
    rig.parts = {-1, 1, 2, 3, 18, 20};
    const auto x_turn = [](float angle) -> math::Quat {
        return {std::sin(angle * .5f), 0.f, 0.f, std::cos(angle * .5f)};
    };
    const auto skeleton = [&](bool stride, bool swing_arm, float yaw, math::Vec3 origin) {
        const math::Quat straight{0.f, 0.f, 0.f, 1.f};
        const std::array<math::Quat, 6> local{{
            {0.f, std::sin(yaw * .5f), 0.f, std::cos(yaw * .5f)}, stride ? x_turn(1.1f) : straight,
            stride ? x_turn(-1.5f) : straight, straight, swing_arm ? x_turn(.6f) : straight, straight}};
        const std::array<math::Vec3, 6> links{{origin, {0.f, .95f, 0.f}, {0.f, -.44f, 0.f},
            stride ? math::Vec3{0.f, -.40f, .12f} : math::Vec3{0.f, -.418f, 0.f},
            {.23f, 1.45f, 0.f}, {.05f, -.42f, .10f}}};
        std::vector<float> world(7 * links.size());
        for (std::size_t i = 0; i < links.size(); ++i) {
            const int parent = rig.native_parents[i];
            auto pos = links[i];
            auto orientation = local[i];
            if (parent >= 0) {
                const auto* prior = world.data() + 7 * parent;
                const auto rotation = math::read4(prior + 3);
                pos = math::read3(prior) + math::rotate(rotation, pos);
                orientation = math::compose(rotation, orientation);
            }
            math::write(world.data() + 7 * i, pos);
            math::write(world.data() + 7 * i + 3, orientation);
        }
        return world;
    };

    // SR2 briefly resumes a running pose after the physical stand, then plants
    // the foot where Delirium already had it as the AI turns and moves away.
    const auto physical = skeleton(false, false, 0.f, {});
    const auto first = skeleton(true, false, 0.f, {});
    const auto planted = skeleton(false, true, .92f, {.38f, 0.f, -.21f});
    sr2::pose::StandingPose blend;
    require(blend.begin(rig, physical, first), "Could not register the transient stride");
    std::vector<float> drawn(physical.size());
    require(blend.sample(first, 0.f, drawn) && drawn == physical, "First visible standing frame moved");
    require(blend.sample(planted, .5f, drawn), "Could not sample the planted stance");
    for (unsigned i = 0; i < rig.names.size(); ++i) {
        const auto position = math::read3(drawn.data() + 7 * i);
        const auto expected = math::read3(planted.data() + 7 * i);
        require(math::length(position - expected) < .0001f,
                "The transient stride displaced the planted leg, moving root or unaffected swinging arm");
    }
    const auto walking = skeleton(false, true, 1.08f, {.60f, 0.f, -.16f});
    require(blend.sample(walking, 1.f, drawn) && drawn == walking, "The live locomotion endpoint changed");
}

void standing_half_turn() {
    sr2::pose::Rig rig;
    rig.names = {"Root", "Shoulder"};
    rig.native_parents = {-1, 0};
    rig.parts = {-1, -1};
    const auto frames = [](const Q& joint) {
        std::array<float, 14> packed{0, 0, 0, 0, 0, 0, 1, .2f, 1.4f, 0};
        std::copy(joint.begin(), joint.end(), packed.begin() + 10);
        return packed;
    };
    const auto physical = frames(identity);
    const auto before = frames(rotate(179.));
    const auto after = frames(neg(rotate(181.)));
    sr2::pose::StandingPose blend;
    require(blend.begin(rig, physical, before), "Could not register a half-turned shoulder");
    std::array<float, 14> first{}, next{};
    require(blend.sample(before, .499f, first) && blend.sample(after, .501f, next),
            "Could not sample the turning shoulder");
    Q a{}, b{};
    std::copy_n(first.begin() + 10, 4, a.begin());
    std::copy_n(next.begin() + 10, 4, b.begin());
    require(rotation_error(a, b) < 3., "The live standing joint flipped when its target crossed a half-turn");
}
void stock_recovery_timing() {
    using Timing = sr2::RecoveryTiming;
    for (unsigned ticks : {1u, 2u}) {
        Timing timing;
        for (unsigned t = 0; t < 30; ++t)
            timing.sample(ticks, true, false, false, false);
        require(!timing.ready(), "A quiet airborne body started a get-up");
        for (unsigned t = 0; t < Timing::required_ticks; t += ticks) {
            require(!timing.ready(), "A single impact started a get-up");
            timing.sample(ticks, true, true, false, false);
        }
        require(timing.ready() && timing.posture == Timing::Posture::down, "A settled landing was missed");
        timing.sample(ticks, true, false, false, false);
        require(!timing.ready(), "A missed ground contact authorized a get-up");
        timing.sample(ticks, true, true, false, false);
        require(timing.ready(), "A brief contact-manifold gap lost the landing");
        timing.sample(ticks, false, true, false, false);
        require(!timing.ready() && !timing.quiet_ticks, "A new impact retained an old recovery window");
        for (unsigned t = 0; t < Timing::required_ticks; t += ticks)
            timing.sample(ticks, true, true, true, true);
        require(timing.ready() && timing.posture == Timing::Posture::standing, "A caught balance triggered a floor get-up");
        timing.sample(ticks, true, true, true, false);
        require(!timing.ready(), "A stumbling character was released as standing");
    }
}
} // namespace

int main() try {
    stock_recovery_timing();
    measured_crossing();
    ordinary_and_restart();
    antipodes_and_rate();
    returning_locomotion_target();
    standing_half_turn();
    std::puts("PASS: ordinary rotations, signed representations, native endpoints, interrupted/restarted "
              "clips, antipodes, 15-240 Hz and the return to a planted stance on a moving root.");
    return 0;
} catch (const std::exception& ex) {
    std::fprintf(stderr, "FAIL: %s\n", ex.what());
    return 1;
}
