#include "standing_pose.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace sr2::pose {
namespace {
using namespace detail;

constexpr Quat identity{0, 0, 0, 1};
constexpr float direction_epsilon = 1.e-6f;

Quat inverse(Quat q) noexcept { return {-q.x, -q.y, -q.z, q.w}; }

bool valid_frames(std::span<const float> frames, std::size_t count) noexcept {
    if (frames.size() != 7 * count) return false;
    for (std::size_t i = 0; i < frames.size(); i += 7) {
        auto rotation = read4(frames.data() + i + 3);
        if (!normalize(rotation) || !std::isfinite(frames[i]) || !std::isfinite(frames[i + 1]) ||
            !std::isfinite(frames[i + 2])) return false;
    }
    return true;
}

struct Frame {
    Vec3 position;
    Quat rotation;
};

Frame frame(const float* packed) noexcept {
    Frame result{read3(packed), read4(packed + 3)};
    normalize(result.rotation);
    return result;
}

Frame relative(std::span<const float> frames, std::size_t i, int parent) noexcept {
    Frame result = frame(frames.data() + 7 * i);
    if (parent >= 0) {
        const Frame p = frame(frames.data() + 7 * parent);
        const Quat back = inverse(p.rotation);
        result.position = rotate(back, result.position - p.position);
        result.rotation = compose(back, result.rotation);
    }
    return result;
}

// Shortest-arc interpolation from the identity. Canonicalizing once avoids
// following the long arc when the game alternates representations q and -q.
Quat fade(Quat correction, float amount) noexcept {
    float cosine = std::clamp(correction.w, -1.f, 1.f);
    if (cosine < 0.f) {
        correction = {-correction.x, -correction.y, -correction.z, -correction.w};
        cosine = -cosine;
    }
    if (cosine > .9995f) {
        Quat q{amount * correction.x, amount * correction.y, amount * correction.z,
               std::lerp(1.f, cosine, amount)};
        normalize(q);
        return q;
    }
    const float angle = std::acos(cosine);
    const float ratio = std::sin(amount * angle) / std::sin(angle);
    return {ratio * correction.x, ratio * correction.y, ratio * correction.z, std::cos(amount * angle)};
}

// Fade only the joint mismatch that was present at handback. A fresh native
// stride may already have returned to the planted physical pose, or may be
// moving a joint that matched at handback.
Quat fading_joint_correction(Quat initial, Quat current, float remaining) noexcept {
    if (initial.w < 0.f) initial = {-initial.x, -initial.y, -initial.z, -initial.w};
    // Stay on the original side of a half-turn even if SR2 changes quaternion sign.
    if (initial.x * current.x + initial.y * current.y + initial.z * current.z + initial.w * current.w < 0.f)
        current = {-current.x, -current.y, -current.z, -current.w};
    const float initial_sine = length({initial.x, initial.y, initial.z});
    const float current_sine = length({current.x, current.y, current.z});
    if (initial_sine <= direction_epsilon || current_sine <= direction_epsilon) return identity;
    const float initial_angle = std::atan2(initial_sine, initial.w);
    const float current_angle = std::atan2(current_sine, current.w);
    const float angle = remaining * std::min(initial_angle, current_angle);
    const float scale = std::sin(angle) / current_sine;
    return {current.x * scale, current.y * scale, current.z * scale, std::cos(angle)};
}

bool contact_bone(const Rig& rig, std::size_t i) noexcept {
    const int part = rig.parts[i];
    if (part == 3 || part == 6 || part == 16 || part == 20) return true;
    for (const auto& indices : rig.palm_bones)
        if (std::find(indices.begin(), indices.end(), static_cast<int>(i)) != indices.end()) return true;
    // Toe bones have no Delirium part of their own. Their tips can be the
    // actual lowest point of a foot when the character starts on the ground.
    const auto& name = rig.names[i];
    return name.find("Toe") != std::string::npos || name.find("toe") != std::string::npos;
}
} // namespace

bool StandingPose::begin(const Rig& rig, std::span<const float> source, std::span<const float> native) {
    bones_.clear();
    displayed_source_.clear();
    const auto count = rig.native_parents.size();
    if (!count || count > 512 || rig.names.size() != count || rig.parts.size() != count ||
        !valid_frames(source, count) || !valid_frames(native, count)) return false;
    for (std::size_t i = 0; i < count; ++i)
        if (rig.native_parents[i] < -1 || rig.native_parents[i] >= static_cast<int>(i)) return false;

    source_lowest_ = std::numeric_limits<float>::infinity();
    bones_.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        Bone b{};
        b.parent = rig.native_parents[i];
        const Frame s = relative(source, i, b.parent);
        const Frame t = relative(native, i, b.parent);
        b.source_rotation = s.rotation;
        b.rotation_correction = compose(inverse(t.rotation), s.rotation);
        normalize(b.rotation_correction);
        b.direction_correction = identity;
        if (b.parent < 0) {
            b.root_offset = rotate(inverse(t.rotation), s.position - t.position);
            if (!std::isfinite(b.root_offset.x) || !std::isfinite(b.root_offset.y) || !std::isfinite(b.root_offset.z)) {
                bones_.clear();
                return false;
            }
        } else {
            b.source_length = length(s.position);
            const float target_length = length(t.position);
            if (!std::isfinite(b.source_length) || !std::isfinite(target_length)) {
                bones_.clear();
                return false;
            }
            if (b.source_length > direction_epsilon) {
                b.source_direction = s.position * (1.f / b.source_length);
                if (target_length > direction_epsilon) {
                    b.initial_direction = true;
                    const Vec3 target_direction = t.position * (1.f / target_length);
                    b.direction_correction = swing(target_direction, b.source_direction, perpendicular(target_direction));
                }
            }
        }
        b.contact = contact_bone(rig, i);
        if (b.contact) source_lowest_ = std::min(source_lowest_, source[7 * i + 1]);
        bones_.push_back(b);
    }
    displayed_source_.assign(source.begin(), source.end());
    return true;
}

bool StandingPose::sample(std::span<const float> target, float progress, std::span<float> out) const noexcept {
    const auto count = bones_.size();
    if (!count || !std::isfinite(progress) || out.size() != 7 * count || !valid_frames(target, count))
        return false;
    if (progress <= 0.f) {
        std::copy(displayed_source_.begin(), displayed_source_.end(), out.begin());
        return true;
    }
    if (progress >= 1.f) {
        if (out.data() != target.data()) std::copy(target.begin(), target.end(), out.begin());
        return true;
    }

    const float animation = progress * progress * (3.f - 2.f * progress);
    const float remaining = 1.f - animation;
    float target_lowest = std::numeric_limits<float>::infinity();
    // Reverse order keeps the original native parent intact when sampling
    // in-place. First calculate local frames, then run forward kinematics.
    for (std::size_t i = count; i-- > 0;) {
        const auto& b = bones_[i];
        if (b.contact) target_lowest = std::min(target_lowest, target[7 * i + 1]);
        const Frame t = relative(target, i, b.parent);
        const Quat rotation = b.parent < 0 ? fade(b.rotation_correction, remaining) :
            fading_joint_correction(b.rotation_correction, compose(inverse(t.rotation), b.source_rotation), remaining);
        Quat q = compose(t.rotation, rotation);
        normalize(q);
        Vec3 position{};
        if (b.parent < 0) {
            position = t.position + rotate(t.rotation, b.root_offset) * remaining;
        } else {
            const float live_length = length(t.position);
            if (!std::isfinite(live_length)) return false;
            Vec3 direction = b.source_direction;
            if (live_length > direction_epsilon) {
                const Vec3 live_direction = t.position * (1.f / live_length);
                direction = live_direction;
                if (b.source_length > direction_epsilon) {
                    const Quat current = swing(live_direction, b.source_direction, perpendicular(live_direction));
                    const Quat initial = b.initial_direction ? b.direction_correction : current;
                    direction = rotate(fading_joint_correction(initial, current, remaining), live_direction);
                }
            }
            position = direction * std::lerp(b.source_length, live_length, animation);
        }
        write(out.data() + 7 * i, position);
        write(out.data() + 7 * i + 3, q);
    }

    float output_lowest = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i < count; ++i) {
        const auto& b = bones_[i];
        auto* bone = out.data() + 7 * i;
        if (b.parent >= 0) {
            const auto* parent = out.data() + 7 * b.parent;
            const Quat p = read4(parent + 3);
            write(bone, read3(parent) + rotate(p, read3(bone)));
            Quat q = compose(p, read4(bone + 3));
            normalize(q);
            write(bone + 3, q);
        }
        if (b.contact) output_lowest = std::min(output_lowest, bone[1]);
    }
    // Articulating the legs can swing a foot below both observed
    // endpoints. Use only the clearance actually observed from their hands and
    // feet. A common vertical translation leaves every segment length intact.
    if (std::isfinite(output_lowest)) {
        const float lift = std::min(source_lowest_, target_lowest) - output_lowest;
        if (lift > 0.f)
            for (std::size_t i = 0; i < count; ++i) out[i * 7 + 1] += lift;
    }
    return true;
}

} // namespace sr2::pose
