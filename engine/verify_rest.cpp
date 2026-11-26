#include "delirium_world.hpp"
#include "rig.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

namespace {
using sr2::engine::Reaction;
using sr2::engine::World;
using sr2::pose::Rig;
using Vec = std::array<float, 3>;
using Frames = std::array<float, 21 * 7>;

void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

std::vector<float> landing_pose(const Rig& rig, float y) {
    auto pose = rig.bind_frames;
    const auto hip = 7 * rig.hips;
    const float c = std::cos(1.14f), s = std::sin(1.14f);
    const float qc = std::cos(0.57f), qs = std::sin(0.57f);
    for (std::size_t i = 0; i < pose.size(); i += 7) {
        const auto* b = rig.bind_frames.data() + i;
        const float x = b[0] - rig.bind_frames[hip], z = b[2] - rig.bind_frames[hip + 2];
        pose[i] = 283.f + c * x + s * z;
        pose[i + 1] = y + b[1] - rig.bind_frames[hip + 1];
        pose[i + 2] = -1.89f - s * x + c * z;
        pose[i + 3] = qc * b[3] + qs * b[5];
        pose[i + 4] = qc * b[4] + qs * b[6];
        pose[i + 5] = qc * b[5] - qs * b[3];
        pose[i + 6] = qc * b[6] - qs * b[4];
    }
    return pose;
}

Frames frames(NmAgent* actor) {
    Frames result{};
    require(nm_agent_get_part_transforms(actor, result.data(), 21) == 21, "Cannot sample settled bones");
    return result;
}

float greatest_motion(const Frames& a, const Frames& b) {
    float greatest = 0.f;
    for (std::size_t i = 0; i < a.size(); i += 7)
        greatest = std::max(greatest, std::hypot(b[i] - a[i], b[i + 1] - a[i + 1], b[i + 2] - a[i + 2]));
    return greatest;
}
} // namespace

void verify_landing_and_rest(sr2::engine::World& world, const sr2::pose::Rig& rig) {
    constexpr unsigned a_id = 510, b_id = 511;
    constexpr int chunk = 517;
    constexpr float floor_z = -3.99f;
    constexpr float dry = std::numeric_limits<float>::quiet_NaN();
    const std::array<float,12> floor{267,-81,floor_z, 299,-81,floor_z, 299,-49,floor_z, 267,-49,floor_z};
    constexpr std::array<std::uint32_t,6> triangles[3]{{0,1,2, 2,3,0}, {3,0,2, 1,2,0}, {1,2,3, 3,0,1}};
    unsigned refreshes = 0;
    auto refresh = [&] {
        // Rebuilding a native patch can reorder triangles, choose the other
        // diagonal, or move a cast result a few ulps at city coordinates.
        const auto variant = refreshes++ % 3;
        auto vertices = floor;
        if (variant == 2) {
            for (std::size_t i = 0; i < vertices.size(); i += 3) {
                vertices[i] = std::nextafter(vertices[i], 1000.f);
                vertices[i + 2] += 0.00003f;
            }
        }
        require(nm_world_set_mesh(world.scene(), chunk, vertices.data(), 4, triangles[variant].data(), 2, nullptr) == 0,
                "Cannot refresh settled-body terrain");
    };
    const sr2::engine::SkeletonView skeleton{rig.parents, rig.parts, rig.bind_frames};
    std::string error;
    refresh();
    for (auto id : {a_id, b_id}) {
        const auto now = landing_pose(rig, id == a_id ? -65.f : -64.32f);
        auto previous = now;
        for (std::size_t i = 0; i < previous.size(); i += 7) {
            previous[i] -= 1.35f / 60.f;
            previous[i + 1] -= 0.7f / 60.f;
            previous[i + 2] += 4.4f / 60.f;
        }
        if (!world.start(id, skeleton, now, previous, 1.f/60.f, Reaction::dead, error))
            throw std::runtime_error(error);
    }
    auto* body = world.actor(a_id);
    auto* neighbour = world.actor(b_id);
    auto sizes = world.capsules(a_id);
    require(sizes.size() == 21 && std::all_of(sizes.begin(), sizes.end(),
            [](const auto& part){ return part[0] > 0.f && part[1] >= 0.f; }), "Missing fitted collider size");
    auto state = frames(body);
    Frames colliders{};
    require(nm_agent_get_capsule_transforms(body, colliders.data(), 21) == 21 &&
            greatest_motion(colliders, state) < 0.0001f && colliders != state,
            "The SDK must return the fitted collision frames independently of the bone orientations");
    auto tick = [&](bool refresh_mesh, int i) {
        if (refresh_mesh && i % 35 == 0) refresh();
        const std::array<float,13> car{295.f,-64.f + std::sin(i/60.f),-3.29f,0,0,0,1,
                                      1.9f,.8f,.62f,0,std::cos(i/60.f),0};
        require(nm_world_set_boxes(world.scene(), car.data(), 1) == 0, "Cannot update distant traffic");
        require(nm_agent_set_water(body, world.scene(), dry) == 0, "Cannot poll dry body");
        if (!world.advance(1.0/60, error)) throw std::runtime_error(error);
        require(nm_agent_car_hit(body, world.scene(), 150, 5, 0, nullptr, nullptr) == 0,
                "Distant traffic reported a physical collision");
    };
    for (int i = 0; i < 600; ++i) tick(true, i);
    require(nm_agent_is_resting(body, world.scene()) && nm_agent_is_resting(neighbour, world.scene()),
            "Grounded neighbouring corpses did not settle while the world continued updating");
    state = frames(body);
    for (int i = 0; i < 60; ++i) tick(true, i);
    require(frames(body) == state, "A settled body jittered beside a resting neighbour");

    Vec a{}, b{}, velocity{};
    nm_agent_get_com(body, a.data(), velocity.data());
    nm_agent_get_com(neighbour, b.data(), velocity.data());
    const float gap = std::hypot(a[0] - b[0], a[1] - b[1]);
    require(gap > .05f && gap < 1.7f, "The peer-impact fixture lost its neighbouring body");
    const Vec push{350.f*(a[0]-b[0])/gap, 350.f*(a[1]-b[1])/gap, 5.f};
    require(nm_agent_apply_impulse(neighbour, 0, b.data(), push.data()) == 0, "Cannot move neighbouring body");
    float movement = 0.f;
    for (int i = 0; i < 90; ++i) {
        tick(true, i);
        movement = std::max(movement, greatest_motion(state, frames(body)));
    }
    require(movement > .01f, "A moving peer failed to wake and physically displace the resting body");
    require(world.stop(b_id), "Cannot remove the neighbouring body");
    for (int i = 0; i < 500; ++i) tick(true, i);
    require(nm_agent_is_resting(body, world.scene()), "The body did not settle after the collision");
    const float previous_height = frames(body)[2];
    auto lowered = floor;
    for (std::size_t i = 2; i < lowered.size(); i += 3) lowered[i] -= .10f;
    require(nm_world_set_mesh(world.scene(), chunk, lowered.data(), 4, triangles[0].data(), 2, nullptr) == 0,
            "Cannot lower the supporting surface");
    for (int i = 0; i < 300; ++i) tick(false, i);
    const float supported = frames(body)[2];
    require(supported < previous_height - .05f && nm_agent_is_resting(body, world.scene()),
            "A real change in supporting height did not release the cached contact");
    require(nm_world_set_mesh(world.scene(), chunk, nullptr, 0, nullptr, 0, nullptr) == 0, "Cannot remove support");
    for (int i = 0; i < 90; ++i) tick(false, i);
    require(frames(body)[2] < supported - 2.f, "A settled body remained suspended after its floor disappeared");
    require(world.stop(a_id) && world.capsules(a_id).empty(), "Released collision geometry remained accessible");
    refresh();
    const auto living_pose = landing_pose(rig, -65.f);
    if (!world.start(a_id, skeleton, living_pose, {}, 0.f, Reaction::catch_fall, error))
        throw std::runtime_error(error);
    body = world.actor(a_id);
    for (int i = 0; i < 420; ++i) tick(true, i);
    require(!nm_agent_is_dead(body) && !nm_agent_is_resting(body, world.scene()) &&
            nm_agent_should_get_up(body, 1.f) == 1, "Environmental polling prevented living recovery");
    require(world.stop(a_id) && nm_world_set_mesh(world.scene(), chunk, nullptr, 0, nullptr, 0, nullptr) == 0,
            "Cannot remove living landing fixture");
    require(nm_world_set_boxes(world.scene(), nullptr, 0) == 0, "Cannot remove test traffic");
    std::printf("Neighbouring asymmetric landings settled without jitter. A peer impact moved a limb %.3f m, and removing support woke the body.\n", movement);
}
