#include "delirium_world.hpp"
#include "rig.hpp"
#include "../mod/armed_recoil.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <stdexcept>

namespace {
using sr2::engine::World;
using sr2::pose::Rig;
using Vec = std::array<float, 3>;
constexpr unsigned owner = 731;
constexpr int first_shot = 110;
using Pitches = std::array<float, 210>;

void check_canted_recoil(World& world, const Rig& rig) {
    // Compare mirrored kicks from the identical airborne pose. The change in
    // whole-body momentum isolates the impulse from the fitted joint limits.
    auto frames = rig.bind_frames;
    for (std::size_t i = 2; i < frames.size(); i += 7) frames[i] += 4.f;
    std::string error;
    for (const Vec barrel : {Vec{0,1,0}, Vec{0,0,1}}) {
        std::array<Vec, 2> velocity{};
        for (std::size_t side = 0; side < velocity.size(); ++side) {
            if (!world.start(owner, {rig.parents, rig.parts, rig.bind_frames}, frames, {}, 0,
                             sr2::engine::Reaction::catch_fall, error)) throw std::runtime_error(error);
            if (!world.advance(4.0 / 60.0, error)) throw std::runtime_error(error);
            auto* actor = world.actor(owner);
            const Vec top{side == 0 ? 1.f : -1.f, 0, 0};
            Vec center{};
            if (!sr2::armed_response::recoil(actor, 20, 2, barrel, top) ||
                !world.advance(2.0 / 60.0, error) ||
                nm_agent_get_com(actor, center.data(), velocity[side].data()) < 0 ||
                !world.stop(owner))
                throw std::runtime_error("Could not measure the canted gun hand");
        }
        const float delta = velocity[0][0] - velocity[1][0];
        std::printf("Mirrored recoil at bore Y %.0f Z %.0f changed lateral speed by %.3f m/s.\n",
                    barrel[1], barrel[2], delta);
        if (!(delta > .001f))
            throw std::runtime_error("A sideways or vertical grip lost the model-relative recoil direction");
    }
}

Pitches simulate(World& world, const Rig& rig, int kind, bool burst) {
    auto frames = rig.bind_frames;
    Vec offset{12.f, -8.f, .98f};
    for (int k = 0; k < 3; ++k) offset[k] -= frames[7 * rig.hips + k];
    for (std::size_t i = 0; i < frames.size(); i += 7)
        for (int k = 0; k < 3; ++k) frames[i+k] += offset[k];
    std::string error;
    if (!world.start(owner, {rig.parents, rig.parts, rig.bind_frames}, frames, {}, 0,
                     sr2::engine::Reaction::balance, error)) throw std::runtime_error(error);
    NmAgent* actor = world.actor(owner);
    Vec muzzle{};
    if (nm_agent_get_part_transform(actor, 20, muzzle.data(), nullptr) < 0)
        throw std::runtime_error("Missing fitted shooting hand");
    muzzle[1] += .23f;
    if (!world.begin_aim(owner, 20, muzzle, {0,1,0}, {12.f,-2.f,1.24f}, error))
        throw std::runtime_error(error);
    if (!world.aim_up(owner, {0,0,1})) throw std::runtime_error("Could not fit the original prop-up axis");
    Pitches output{};
    for (int tick = 0; tick < static_cast<int>(output.size()); ++tick) {
        sr2::engine::AimState aim{};
        if (!world.aim_state(owner, aim)) throw std::runtime_error("Recoil displaced the gun from its hand");
        output[tick] = std::asin(std::clamp(aim.forward[2], -1.f, 1.f)) * 180.f / std::numbers::pi_v<float>;
        const int since = tick - first_shot;
        if (kind >= 0 && (since == 0 || (burst && (since == 8 || since == 16))) &&
            (!aim.has_up || !sr2::armed_response::recoil(actor, aim.gun_hand, kind, aim.forward, aim.up)))
            throw std::runtime_error("Could not recoil the fitted gun arm");
        unsigned steps{};
        if (!world.advance(1.0 / 60.0, error, &steps) || steps != 1) throw std::runtime_error("Missed recoil tick");
    }
    if (!world.stop(owner)) throw std::runtime_error("Could not release the recoil fixture");
    return output;
}
}

void verify_armed_recoil(World& world, const Rig& rig) {
    constexpr int road = 523;
    const float floor[]{-30,-45,0, 55,-45,0, 55,28,0, -30,28,0};
    const std::uint32_t triangles[]{0,1,2,2,3,0};
    if (nm_world_set_mesh(world.scene(), road, floor, 4, triangles, 2, nullptr) != 0)
        throw std::runtime_error("Missing recoil fixture terrain");
    check_canted_recoil(world, rig);
    const auto idle = simulate(world, rig, -1, false);
    const auto pistol = simulate(world, rig, 0, false);
    const auto smg = simulate(world, rig, 1, false);
    const auto rifle = simulate(world, rig, 2, false);
    const auto shotgun = simulate(world, rig, 3, false);
    const auto burst = simulate(world, rig, 2, true);
    const auto excursion = [&](const Pitches& trace, int a, int b) {
        float max = 0.f;
        for (int i = a; i <= b; ++i) max = std::max(max, trace[first_shot+i] - idle[first_shot+i]);
        return max;
    };
    const float light = excursion(pistol, 1, 8), automatic = excursion(smg, 1, 8);
    const float heavy = excursion(rifle, 1, 8), pump = excursion(shotgun, 1, 8);
    const float repeated = excursion(burst, 9, 26);
    float settled = 0.f;
    for (int i = first_shot + 77; i <= first_shot + 94; ++i)
        settled = std::max(settled, std::abs(burst[i] - idle[i]));
    std::printf("Physical muzzle climb against idle, pistol %.2f deg, SMG %.2f, rifle %.2f, "
                "shotgun %.2f, rifle burst %.2f, recovered %.2f.\n", light, automatic, heavy, pump, repeated, settled);
    if (!(light > .3f && automatic > light && heavy > automatic && heavy > light * 1.5f &&
          pump > heavy && repeated > heavy && settled < heavy * .55f))
        throw std::runtime_error("Gun-arm recoil did not kick, accumulate and settle");
    if (nm_world_set_mesh(world.scene(), road, nullptr, 0, nullptr, 0, nullptr) != 0)
        throw std::runtime_error("Could not release recoil terrain");
}
