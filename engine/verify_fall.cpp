#include "delirium_world.hpp"
#include "rig.hpp"
#include "../host/player_contact.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace {
using namespace sr2::player_contact;
using Frames = std::array<std::array<float, 7>, 21>;

void require(bool ok, const char* why) {
    if (!ok) throw std::runtime_error(why);
}

Vec read3(const float* p) { return {p[0], p[1], p[2]}; }

using Rotation = std::array<float, 4>;
Rotation compose(const Rotation& a, const float* b) {
    const Vec av = read3(a.data()), bv = read3(b);
    const Vec v = add(add(mul(bv, a[3]), mul(av, b[3])), cross(av, bv));
    return {v[0], v[1], v[2], a[3] * b[3] - dot(av, bv)};
}

std::vector<float> placed(const sr2::pose::Rig& rig, Vec at, const Rotation& orientation) {
    auto pose = rig.bind_frames;
    const Vec hip = read3(pose.data() + 7 * rig.hips);
    const auto axes = basis(orientation.data());
    for (std::size_t i = 0; i < pose.size(); i += 7) {
        const Vec pos = add(at, turn(axes, sub(read3(rig.bind_frames.data() + i), hip)));
        const auto rot = compose(orientation, rig.bind_frames.data() + i + 3);
        std::copy(pos.begin(), pos.end(), pose.data() + i);
        std::copy(rot.begin(), rot.end(), pose.data() + i + 3);
    }
    return pose;
}

struct Joint {
    int parent{};
    Vec local_parent{}, local_child{};
};

std::array<Joint, 21> joint_anchors(NmAgent* actor) {
    Frames frames{};
    std::array<Vec, 21> zero_pos{};
    std::array<std::array<float, 4>, 21> zero_rot{};
    require(nm_agent_get_zero_pose(actor, zero_pos[0].data(), zero_rot[0].data(), 21) == 0 &&
            nm_agent_get_part_transforms(actor, frames[0].data(), 21) == 21, "Missing fitted joint zero pose");
    std::array<Joint, 21> joints{};
    for (int k = 1; k < 21; ++k) {
        Vec pivot{};
        auto& j = joints[k];
        require(nm_agent_get_joint(actor, k, &j.parent, pivot.data(), nullptr, nullptr, nullptr) > 0,
                "Missing fitted parent joint");
        const auto* p = frames[j.parent].data();
        j.local_parent = unturn(basis(p + 3), sub(pivot, read3(p)));
        // The SDK constructs its zero pose with exactly coincident joint pivots.
        const Vec zero_pivot = add(zero_pos[j.parent], turn(basis(zero_rot[j.parent].data()), j.local_parent));
        j.local_child = unturn(basis(zero_rot[k].data()), sub(zero_pivot, zero_pos[k]));
    }
    return joints;
}

struct Measures {
    float lowest{100.f}, gap{}, speed{};
};

Measures measure(NmAgent* actor, std::span<const std::array<float, 2>> sizes,
                 const std::array<Joint, 21>& joints, float floor) {
    Frames frames{}, shapes{};
    require(nm_agent_get_part_transforms(actor, frames[0].data(), 21) == 21 &&
            nm_agent_get_capsule_transforms(actor, shapes[0].data(), 21) == 21, "Cannot inspect living fall");
    Measures m{};
    for (int k = 0; k < 21; ++k) {
        Vec half_box{}, vel{};
        const int shape = nm_agent_get_part_body(actor, k, nullptr, nullptr, half_box.data());
        require(shape > 0 && nm_agent_get_part_velocity(actor, k, vel.data(), nullptr) == 0 && finite(vel),
                "Fitted body state is invalid");
        m.speed = std::max(m.speed, length(vel));
        const auto* c = shapes[k].data();
        const Basis axes = basis(c + 3);
        const float lower = shape == 2 ? std::abs(axes[0][2]) * half_box[0] + std::abs(axes[1][2]) * half_box[1] +
                                         std::abs(axes[2][2]) * half_box[2] : sizes[k][0] + std::abs(axes[1][2]) * sizes[k][1];
        m.lowest = std::min(m.lowest, c[2] - lower - floor);
        if (k == 0) continue;
        auto point = [&](int part, Vec local) {
            const auto* f = frames[part].data();
            return add(read3(f), turn(basis(f + 3), local));
        };
        const auto& j = joints[k];
        m.gap = std::max(m.gap, length(sub(point(j.parent, j.local_parent), point(k, j.local_child))));
    }
    require(std::isfinite(m.lowest) && std::isfinite(m.gap), "Non-finite body in living fall");
    return m;
}
} // namespace

void verify_living_fall(sr2::engine::World& world, const sr2::pose::Rig& rig) {
    constexpr unsigned id = 512;
    constexpr int chunk = 518;
    constexpr float floor = -3.999f;
    const std::array<float, 12> plane{174,-48,floor, 191,-48,floor, 191,-30,floor, 174,-30,floor};
    const std::array<std::uint32_t, 6> triangles{0,1,2, 2,3,0};
    const auto set_floor = [&] {
        require(nm_world_set_mesh(world.scene(), chunk, plane.data(), 4, triangles.data(), 2, nullptr) == 0,
                "Cannot refresh living-fall pavement");
    };
    set_floor();
    const Vec release{182.544f, -38.542f, floor + 3.021f};
    const Vec initial_velocity{.94f, .33f, .55f};
    // A stripped rigid release at the observed pelvis orientation, speed and spin.
    // All other joint angles and skeleton dimensions come from the local rig.
    const Rotation facing{.12223328f, -.3644213f, .24879207f, .8890212f};
    const Vec spin{1.62f, -2.39f, .29f};
    const float angle = -.5f * length(spin) / 60.f;
    const Vec imaginary = mul(normalize(spin), std::sin(angle));
    const Rotation back{imaginary[0], imaginary[1], imaginary[2], std::cos(angle)};
    const auto now = placed(rig, release, facing);
    const auto previous = placed(rig, sub(release, mul(initial_velocity, 1.f/60.f)), compose(back, facing.data()));
    const sr2::engine::SkeletonView skeleton{rig.parents, rig.parts, rig.bind_frames};
    std::string error;
    if (!world.start(id, skeleton, now, previous, 1.f/60.f, sr2::engine::Reaction::catch_fall, error))
        throw std::runtime_error(error);
    auto* actor = world.actor(id);
    const auto joints = joint_anchors(actor);
    const auto sizes = world.capsules(id);
    int high_fall = 0;
    float deepest = 0, biggest_gap = 0, late_speed = 0, settled_speed = 0, settled_lowest = 0;
    int settled_run = 0, longest_settled = 0;
    for (int step = 1; step <= 720; ++step) {
        if (step % 35 == 0) set_floor();
        if (!world.advance(1.0/60, error)) throw std::runtime_error(error);
        Vec com{}, v{};
        require(nm_agent_get_com(actor, com.data(), v.data()) == 0, "Cannot sample fall velocity");
        if (!high_fall && v[2] < -6.f && nm_agent_task_running(actor) == 0) {
            require(nm_agent_task_high_fall(actor, world.scene(), nullptr, 0) == 0, "Cannot start the real high-fall task");
            high_fall = step;
        }
        const auto m = measure(actor, sizes, joints, floor);
        deepest = std::min(deepest, m.lowest);
        biggest_gap = std::max(biggest_gap, m.gap);
        if (step > 360) late_speed = std::max(late_speed, m.speed);
        // A living highFall can roll and use its hands before remaining prone.
        // Begin the settled measurement when the SDK itself reports lying still.
        if (nm_agent_get_lying(actor, nullptr, nullptr) >= 1.f && nm_agent_should_get_up(actor, 1.f)) {
            longest_settled = std::max(longest_settled, ++settled_run);
            settled_speed = std::max(settled_speed, m.speed);
            settled_lowest = std::min(settled_lowest, m.lowest);
        } else {
            settled_run = 0;
        }
    }
    std::printf("Living high-fall step %d, lowest fitted surface %.4f m (%.4f m settled), largest joint gap %.4f m, peak limb speed %.4f m/s late and %.4f m/s lying still for %d steps.\n",
                high_fall, deepest, settled_lowest, biggest_gap, late_speed, settled_speed, longest_settled);
    require(high_fall > 0 && high_fall < 65 && !nm_agent_is_dead(actor), "Living high fall did not reach the supported landing");
    require(longest_settled >= 120 && deepest > -.07f && settled_lowest > -.025f && biggest_gap < .06f &&
            late_speed < 2.f && settled_speed < .8f,
            "Living high fall penetrated, stretched or retained unstable limb velocity");
    Frames before{}, after{};
    require(nm_agent_get_part_transforms(actor, before[0].data(), 21) == 21, "Cannot sample landed limb");
    const Vec bump{17.f, 4.f, 14.f};
    require(nm_agent_apply_impulse(actor, 16, before[16].data(), bump.data()) == 0, "Cannot bump landed body");
    for (int i = 0; i < 12; ++i) if (!world.advance(1.0/60, error)) throw std::runtime_error(error);
    require(nm_agent_get_part_transforms(actor, after[0].data(), 21) == 21 &&
            length(sub(read3(before[16].data()), read3(after[16].data()))) > .025f, "A living landed limb failed to respond to another impact");
    require(world.stop(id), "Cannot release living fall fixture");

    const auto standing = placed(rig, {release[0], release[1], floor + rig.bind_frames[7 * rig.hips + 2]}, {0,0,0,1});
    if (!world.start(id, skeleton, standing, {}, 0.f, sr2::engine::Reaction::balance, error)) throw std::runtime_error(error);
    actor = world.actor(id);
    for (int i = 0; i < 15; ++i) if (!world.advance(1.0/60, error)) throw std::runtime_error(error);
    require(nm_agent_is_balancing(actor) == 1, "The death-transition fixture must start with active balance");
    if (!world.react(id, sr2::engine::Reaction::dead, error)) throw std::runtime_error(error);
    require(nm_agent_is_balancing(actor) == 0 && nm_agent_is_dead(actor) == 1, "Death left living balance drives active");
    require(world.stop(id) && nm_world_set_mesh(world.scene(), chunk, nullptr, 0, nullptr, 0, nullptr) == 0,
            "Cannot release death transition fixture");
}
