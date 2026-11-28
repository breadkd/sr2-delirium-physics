#include "ground_rise.hpp"
#include <limits>

namespace sr2::pose {
namespace {
using namespace detail;
Quat inverse(Quat q) { return {-q.x, -q.y, -q.z, q.w}; }
Quat yaw(float angle) { return {0.f, 0.f, std::sin(angle * .5f), std::cos(angle * .5f)}; }
Vec3 at(const ExitJoints& pose, int joint) { return read3(pose[joint].data()); }
float area(Vec3 a, Vec3 b) { return a.x * b.y - a.y * b.x; }
float flat_dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y; }
// Keep the source twist around the anatomically corresponding limb segment.
constexpr int tip[]{4, 2, 3, 21, 5, 6, 22, 9, 9, 10, 11, 12, -1, 14, 15, 16, 23, 18, 19, 20, 24};
} // namespace

bool GroundRise::begin(const NmVehicleExits* clips, const Rig& rig, std::span<const float> fallen,
                       NmWorld* world) {
    clips_ = nullptr;
    world_ = world;
    hand_plants_ = {};
    hand_load_ = {};
    push_complete_ = false;
    const auto n = rig.names.size();
    if (!clips || !n || fallen.size() != 7 * n || rig.bind_frames.size() != 7 * n || rig.parts.size() != n ||
        rig.parents.size() != n || rig.hips < 0 ||
        nm_ground_rise_sample(clips, -1, 0, rest_.front().data(), 25, nullptr) != 25)
        return false;
    bones_.fill(-1);
    joints_ = rig.parts;
    for (std::size_t i = 0; i < n; ++i) {
        if (rig.parents[i] >= static_cast<int>(i))
            return false;
        if (rig.parts[i] >= 0 && rig.parts[i] < 21)
            bones_[rig.parts[i]] = static_cast<int>(i);
        for (const auto [name, k] :
             {std::pair{"L-Toe0", 21}, {"R-Toe0", 22}, {"L-Finger2", 23}, {"R-Finger2", 24}})
            if (rig.names[i] == name)
                bones_[k] = static_cast<int>(i);
        // SR2's solver is fitted at twist joints. Drive the adjacent deform
        // joints too so the short shoulder and elbow offsets follow the limb.
        for (const auto [name, k] :
             {std::pair{"L-UpperArm", 14}, {"R-UpperArm", 18}, {"L-Forearm", 15}, {"R-Forearm", 19}})
            if (rig.names[i] == name)
                joints_[i] = k;
    }
    for (int k : {0, 1, 2, 3, 4, 5, 6, 7, 9, 10, 11, 12, 14, 15, 16, 18, 19, 20})
        if (bones_[k] < 0)
            return false;
    const auto bind = [&](int k) { return read3(rig.bind_frames.data() + 7 * bones_[k]); };
    const auto lay = [&](int k) { return read3(fallen.data() + 7 * bones_[k]); };
    const Vec3 sr_right = bind(4) - bind(1), gta_right = at(rest_, 4) - at(rest_, 1);
    neutral_ = yaw(std::atan2(area(sr_right, gta_right), flat_dot(sr_right, gta_right)));
    const float leg = length(at(rest_, 1) - at(rest_, 2)) + length(at(rest_, 2) - at(rest_, 3));
    if (!(leg > .25f))
        return false;
    scale_ = (length(bind(1) - bind(2)) + length(bind(2) - bind(3))) / leg;
    float best = -std::numeric_limits<float>::infinity();
    for (int v = 0; v < 2; ++v) {
        ExitJoints first;
        float duration{};
        if (nm_ground_rise_sample(clips, v, 0, first.front().data(), 25, &duration) != 25 || duration <= 0.f)
            continue;
        // Fit one ground-plane rotation to both shoulders and spine. Heading
        // alone cannot distinguish front and back falls.
        const Vec3 src[]{unit(at(first, 18) - at(first, 14)), unit(at(first, 12) - at(first, 0))};
        const Vec3 dst[]{unit(lay(18) - lay(14)), unit(lay(12) - lay(0))};
        const Quat turn = yaw(std::atan2(area(src[0], dst[0]) + area(src[1], dst[1]),
                                         flat_dot(src[0], dst[0]) + flat_dot(src[1], dst[1])));
        const float score = dot(rotate(turn, src[0]), dst[0]) + dot(rotate(turn, src[1]), dst[1]);
        if (score > best) {
            best = score;
            heading_ = turn;
            variant_ = v;
            duration_ = duration;
            initial_hip_ = at(first, 0);
        }
    }
    if (!std::isfinite(best))
        return false;
    ExitJoints last;
    if (nm_ground_rise_sample(clips, variant_, duration_, last.front().data(), 25, nullptr) != 25)
        return false;
    source_floor_ = std::min(at(last, 21).z, at(last, 22).z);
    standing_hip_ = at(last, 0).z;
    fallen_.assign(fallen.begin(), fallen.end());
    clips_ = clips;
    return true;
}

void GroundRise::brace_hands(const Rig& rig, const ExitJoints& joints, float entry,
                             std::span<float> out) noexcept {
    hand_load_ = {};
    if (!world_)
        return;
    for (int side = 0; side < 2; ++side) {
        auto& plant = hand_plants_[side];
        const int hand = side == 0 ? 16 : 20;
        const Vec3 source = (at(joints, hand) + at(joints, 23 + side)) * .5f;
        const float reach = std::clamp((.19f - (source.z - source_floor_)) / .12f, 0.f, 1.f);
        const auto palm = palm_center(rig, out, side == 0);
        if (!palm || reach <= 0.f) {
            plant.reset();
            continue;
        }
        const auto here = read3(palm->data());
        const auto xy = plant.value_or(here);
        const float from[]{xy.x, xy.y, here.z + .28f}, down[]{0.f, 0.f, -1.f};
        float distance{}, normal[3]{};
        if (nm_world_raycast(world_, from, down, .9f, &distance, normal) != 1 || normal[2] < .65f) {
            plant.reset();
            continue;
        }
        const Vec3 surface{xy.x, xy.y, from[2] - distance + .025f};
        if (!plant && (reach < .55f || here.z - surface.z > .32f))
            continue;
        // Keep the support palm on its patch of ground as the shoulder moves
        // over it. A large external displacement releases the arm.
        if (plant && (std::hypot(here.x - xy.x, here.y - xy.y) > .40f || std::abs(surface.z - plant->z) > .18f)) {
            plant.reset();
            continue;
        }
        plant = surface;
        const float load = entry * reach * reach * (3.f - 2.f * reach);
        if (place_palm(rig, out, side == 0, {surface.x, surface.y, surface.z}, load))
            hand_load_[side] = load;
    }
}

bool GroundRise::sample(const Rig& rig, float seconds, std::span<float> out) noexcept {
    if (!clips_ || out.size() != fallen_.size() || rig.bind_frames.size() != out.size())
        return false;
    if (seconds <= 0.f) {
        std::copy(fallen_.begin(), fallen_.end(), out.begin());
        return true;
    }
    ExitJoints joints;
    if (nm_ground_rise_sample(clips_, variant_, seconds, joints.front().data(), 25, nullptr) != 25)
        return false;
    // Fit the first reach to wherever the hands and shoulders actually fell.
    const float t = std::clamp(seconds / .42f, 0.f, 1.f), weight = t * t * (3.f - 2.f * t);
    const auto bind = [&](int i) { return read3(rig.bind_frames.data() + 7 * i); };
    for (std::size_t i = 0; i < joints_.size(); ++i) {
        const int parent = rig.parents[i], part = joints_[i];
        const Quat parent_turn = parent >= 0 ? read4(out.data() + 7 * parent + 3) : compose(heading_, neutral_);
        const Vec3 p = parent >= 0
                           ? read3(out.data() + 7 * parent) + rotate(parent_turn, bind(int(i)) - bind(parent))
                           : Vec3{};
        auto turn = parent_turn;
        if (part >= 0 && part < 21) {
            const auto delta = compose(read4(joints[part].data() + 3), inverse(read4(rest_[part].data() + 3)));
            turn = compose(delta, neutral_);
            const int base = part == 0 ? 1 : part, end = tip[part];
            if (end >= 0 && bones_[base] >= 0 && bones_[end] >= 0) {
                const auto from = rotate(turn, bind(bones_[end]) - bind(bones_[base]));
                const auto to = at(joints, end) - at(joints, base);
                if (length(from) > .005f && length(to) > .005f)
                    turn = compose(swing(from, to, {0, 0, 1}), turn);
            }
            turn = compose(heading_, turn);
        }
        // Driven joints interpolate in world space. Unmapped joints retain
        // their fallen local rotation as the live parent moves underneath.
        Quat start = read4(fallen_.data() + 7 * i + 3);
        if (part < 0 && parent >= 0)
            start = compose(parent_turn, compose(inverse(read4(fallen_.data() + 7 * parent + 3)), start));
        float a[4], b[4];
        write(a, start);
        write(b, turn);
        write(out.data() + 7 * i, p);
        if (!blend_rotation(a, b, weight, out.data() + 7 * i + 3))
            return false;
    }
    const Vec3 hip =
        read3(fallen_.data() + 7 * rig.hips) + rotate(heading_, at(joints, 0) - initial_hip_) * (weight * scale_);
    const Vec3 offset = hip - read3(out.data() + 7 * rig.hips);
    for (std::size_t i = 0; i < joints_.size(); ++i)
        write(out.data() + 7 * i, read3(out.data() + 7 * i) + offset);
    brace_hands(rig, joints, weight, out);
    // The slow takes include a standing performance after the floor push.
    // Identify its start from the source's recovered height and free hands.
    const float rise = standing_hip_ - initial_hip_.z;
    push_complete_ = rise > .2f && at(joints, 0).z - initial_hip_.z >= .84f * rise &&
                     std::max(hand_load_[0], hand_load_[1]) < .05f;
    return true;
}
} // namespace sr2::pose
