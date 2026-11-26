#include "delirium_world.hpp"
#include "rig.hpp"
#include "../mod/ragdoll_button.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <xmmintrin.h>

void verify_landing_and_rest(sr2::engine::World& world, const sr2::pose::Rig& rig);
void verify_living_fall(sr2::engine::World& world, const sr2::pose::Rig& rig);
void verify_vehicle_contacts(sr2::engine::World& world, const sr2::pose::Rig& rig);
void verify_wound_contacts(sr2::engine::World& world, const sr2::pose::Rig& rig);

namespace {

constexpr bool verify_button_edges() {
    sr2::RagdollKeyState key;
    if (key.pressed(true, 0) || !key.pressed(true, 0x8001))
        return false;
    // Hold past SR2's full get-up time, then release and press again.
    for (int i = 0; i < 900; ++i)
        if (key.pressed(true, 0x8000))
            return false;
    if (key.pressed(true, 0) || !key.pressed(true, 0x8001))
        return false;
    // A key held across focus changes must be released first. A complete
    // tap between two physics steps should still count once when reported.
    return !key.pressed(false, 0) && !key.pressed(true, 0x8001) && !key.pressed(true, 0) &&
           key.pressed(true, 1) && !key.pressed(true, 0);
}
static_assert(verify_button_edges());

using sr2::engine::ActorId;
using sr2::engine::Reaction;
using sr2::engine::SkeletonView;
using sr2::engine::World;
using sr2::pose::Rig;

void check(bool okay, const std::string& reason) {
    if (!okay) throw std::runtime_error(reason);
}

std::vector<float> at(const Rig& rig, float x, float z) {
    auto frames = rig.bind_frames;
    const auto hip = static_cast<std::size_t>(rig.hips) * 7;
    const float dx = x - frames[hip], dy = -frames[hip + 1], dz = z - frames[hip + 2];
    for (std::size_t i = 0; i < frames.size(); i += 7) {
        frames[i] += dx;
        frames[i + 1] += dy;
        frames[i + 2] += dz;
    }
    return frames;
}

std::array<float, 3> hips(const World& world, ActorId id, const Rig& rig) {
    std::vector<float> local(rig.parents.size() * 4 + 3), native(rig.parents.size() * 7);
    std::string error;
    int hip = world.pose(id, local, error);
    check(hip >= 0, error);
    check(sr2::pose::world_frames(rig, local.data(), local.size(), hip, native.data(), native.size()),
          "Delirium's result could not be mapped to SR2 world frames.");
    const auto i = static_cast<std::size_t>(hip) * 7;
    return {native[i], native[i + 2], native[i + 1]}; // native Y is up
}

void run(World& world, int frames, double dt) {
    std::string error;
    for (int i = 0; i < frames; ++i) check(world.advance(dt, error), error);
}

void verify_pose_cadence(World& world, const Rig& rig, const SkeletonView& skeleton) {
    std::string error;
    check(world.start(81, skeleton, at(rig, 0.f, 3.f), {}, 0, Reaction::dead, error), error);
    static unsigned batches, consumed, pose_samples;
    batches = consumed = pose_samples = 0;
    const auto before_steps = +[](unsigned count) { ++batches; consumed += count; };
    const auto before_tick = +[] { ++pose_samples; };
    unsigned ticks = 0;
    check(world.advance(1.0/120, error, &ticks, before_steps, before_tick), error);
    check(ticks == 0 && batches == 0 && pose_samples == 0 && std::abs(world.interpolation_fraction() - .5f) < 1.e-6f,
          "A partial 120 Hz host step consumed a player contact or lost its intermediate pose.");
    check(world.advance(1.0/120, error, &ticks, before_steps, before_tick), error);
    check(ticks == 1 && batches == 1 && consumed == 1 && pose_samples == 1 && world.interpolation_fraction() < 1.e-6f,
          "Two 120 Hz updates did not produce exactly one contact sample and physics step.");
    check(world.advance(1.0/30, error, &ticks, before_steps, before_tick), error);
    check(ticks == 2 && batches == 2 && consumed == 3 && pose_samples == 3 && world.interpolation_fraction() < 1.e-6f,
          "A 30 Hz batch did not sample the pose per tick and the player movement once.");
    world.stop(81);

    const float start[4]{0,0,0,1}, end[4]{0,-std::sqrt(.75f),0,-.5f};
    float half[4]{};
    check(sr2::pose::blend_rotation(start, end, .5f, half) && std::abs(half[1] - .5f) < 1.e-6f &&
          std::abs(half[3] - std::sqrt(.75f)) < 1.e-6f,
          "A sign change in a physics quaternion made the limb interpolate the long way around.");
    std::cout << "60 Hz pose interpolation and player-contact cadence passed at 120 and 30 Hz.\n";
}

void verify_fit_modes(World& world, const Rig& rig, const SkeletonView& skeleton) {
    std::string error;
    const auto saved_mxcsr = _mm_getcsr();
    unsigned short previous_control = 0;
    __asm fnstcw previous_control
    constexpr std::array<unsigned,5> modes{0x1fbfu, 0x9fc0u, 0xbfc0u, 0xdfc0u, 0xffc0u};
    for (const auto mode : modes) {
        __asm fninit
        // First reproduce the observed SR2 simulation thread. Then exercise
        // denormals-as-zero, flush-to-zero and all four SSE rounding modes.
        _mm_setcsr(mode);
        const bool fitted = world.start(80, skeleton, rig.bind_frames, {}, 0, Reaction::dead, error);
        _mm_setcsr(saved_mxcsr);
        __asm fldcw previous_control
        check(fitted, error);
        world.stop(80);
    }
    auto collapsed = rig.bind_frames;
    for (std::size_t i = 0; i < collapsed.size(); i += 7) collapsed[i] = collapsed[i + 1] = collapsed[i + 2] = 0.f;
    const SkeletonView broken{rig.parents, rig.parts, collapsed};
    check(!world.start(90, broken, rig.bind_frames, {}, 0, Reaction::dead, error) &&
          error.find("joint=") != std::string::npos && error.find("parent=") != std::string::npos,
          "A collapsed skeleton did not return the offending joints.");
    std::cout << "Collapsed-rig diagnostic: " << error << '\n';
}

} // namespace

int wmain(int argc, wchar_t** argv) {
    if (argc != 4) {
        std::cerr << "Usage: verify_delirium <GTAIV.exe or directory> <private export directory> <SR2 meshes.vpp_pc>\n";
        return 2;
    }
    try {
        const Rig rig = sr2::pose::read_archive_rig(argv[3]);
        const SkeletonView skeleton{rig.parents, rig.parts, rig.bind_frames};
        std::string error;
        auto world = World::open(argv[1], argv[2], error);
        check(world != nullptr, error);
        nm_set_carry_pushes(1);
        verify_fit_modes(*world, rig, skeleton);
        verify_pose_cadence(*world, rig, skeleton);
        const float floor[] = {-8,-8,0, 8,-8,0, 8,8,0, -8,8,0};
        const std::uint32_t triangles[] = {0,1,2, 2,3,0};
        check(nm_world_set_mesh(world->scene(), 0, floor, 4, triangles, 2, nullptr) == 0, "Could not set floor mesh.");

        std::vector<float> bind_positions(3 * rig.parents.size());
        for (std::size_t i = 0; i < rig.parents.size(); ++i)
            std::copy_n(rig.bind_frames.data() + 7*i, 3, bind_positions.data() + 3*i);
        std::array<char, 2048> fit_message{};
        int fit_issues = nm_rig_check(static_cast<int>(rig.parents.size()), rig.parents.data(),
                                      bind_positions.data(), rig.parts.data(), fit_message.data(),
                                      static_cast<int>(fit_message.size()));
        std::cout << "SR2 fit diagnostics " << fit_issues << ": " << fit_message.data() << '\n';
        check(fit_issues == 0, "The SR2 skeleton failed the SDK's humanoid fit checks.");
        check(world->start(37, skeleton, rig.bind_frames, {}, 0, Reaction::balance, error), error);
        run(*world, 120, 1.0 / 60);
        float head[3], head_rotation[4];
        check(nm_agent_get_part_transform(world->actor(37), 12, head, head_rotation) == 0,
              "Could not sample the balancing head.");
        const float standing_hip = hips(*world, 37, rig)[2];
        std::cout << "Two-second active balance with the SR2 standing rig: hip " << standing_hip
                  << " m, head " << head[2] << " m.\n";
        check(standing_hip > 0.65f && head[2] > standing_hip + 0.4f,
              "A standing, unhurt character collapsed during the balance task.");
        float chest_position[3], chest_orientation[4];
        constexpr float sideways_push[3] = {7.f, 0.f, 0.f};
        auto* balancing_actor = world->actor(37);
        check(nm_agent_get_part_transform(balancing_actor, 10, chest_position, chest_orientation) == 0 &&
              nm_agent_apply_impulse(balancing_actor, 10, chest_position, sideways_push) == 0,
              "Could not deliver the balance test's lateral push.");
        float lowest_hip = standing_hip;
        for (int step = 0; step < 240; step += 12) {
            run(*world, 12, 1.0 / 60);
            lowest_hip = std::min(lowest_hip, hips(*world, 37, rig)[2]);
        }
        check(lowest_hip > 0.65f && nm_agent_is_balancing(balancing_actor) == 1,
              "The F10 balance task lost its stance after a small push.");
        std::cout << "Six-second balance check with a lateral push: lowest hip " << lowest_hip << " m.\n";
        world->stop(37);

        const auto first = at(rig, -1.5f, 2.f), second = at(rig, 1.5f, 2.f);
        const auto previous = at(rig, -1.5f - 1.f / 60.f, 2.f);
        check(world->start(1, skeleton, first, previous, 1.f / 60, Reaction::dead, error), error);
        check(world->start(2, skeleton, second, {}, 0, Reaction::catch_fall, error), error);
        check(!world->start(1, skeleton, first, {}, 0, Reaction::dead, error), "Duplicate actor replaced the existing ragdoll.");
        check(world->actor_count() == 2 && nm_agent_get_mode(world->actor(1)) == NM_MODE_LEAD &&
              nm_agent_get_mode(world->actor(2)) == NM_MODE_LEAD, "The crowd did not enter LEAD simulation.");
        float v[3], spin[3];
        check(nm_agent_get_part_velocity(world->actor(1), 0, v, spin) == 0 && std::abs(v[0] - 1.f) < .002f,
              "Animation momentum was lost on ragdoll takeover.");
        const auto initial = hips(*world, 1, rig);
        check(std::abs(initial[2] - 2.f) < .001f && std::abs(initial[0] + 1.5f) < .001f,
              "Pelvis jumped during takeover.");
        run(*world, 1, 0);
        run(*world, 1, 1.0 / 120);
        check(initial == hips(*world, 1, rig), "A paused or half-tick frame advanced the character.");
        run(*world, 1, 1.0 / 120);
        float chest[3], rotation[4];
        const float impulse[] = {0, 20, 0};
        check(nm_agent_get_part_transform(world->actor(2), 10, chest, rotation) == 0 &&
              nm_agent_apply_impulse(world->actor(2), 10, chest, impulse) == 0, "Chest impact failed.");
        run(*world, 60, 1.0 / 30);
        const auto supported = hips(*world, 1, rig);
        check(supported[2] > -.05f && supported[2] < 1.3f, "Body failed to land on the collision mesh.");
        const auto second_pose = hips(*world, 2, rig);
        check(std::isfinite(second_pose[2]), "Second ragdoll failed during the shared world step.");
        check(nm_world_set_mesh(world->scene(), 0, nullptr, 0, nullptr, 0, nullptr) == 0, "Could not unload floor.");
        check(nm_agent_get_part_transform(world->actor(1), 0, chest, rotation) == 0 &&
              nm_agent_apply_impulse(world->actor(1), 0, chest, impulse) == 0, "Could not wake the ragdoll.");
        run(*world, 60, 1.0 / 60);
        const auto unsupported = hips(*world, 1, rig);
        check(unsupported[2] < supported[2] - 1.f, "The character still collided with the unloaded floor.");
        check(world->stop(2) && world->actor(2) == nullptr && world->stop(1) && world->actor_count() == 0,
              "Stale actor remained after despawn.");
        check(world->start(1, skeleton, first, {}, 0, Reaction::balance, error), error);
        check(std::abs(hips(*world, 1, rig)[2] - 2.f) < .001f, "Reused handle kept the old corpse pose.");
        world->stop(1);
        verify_living_fall(*world, rig);
        verify_landing_and_rest(*world, rig);
        verify_vehicle_contacts(*world, rig);
        verify_wound_contacts(*world, rig);
        check(nm_world_set_mesh(world->scene(), 0, floor, 4, triangles, 2, nullptr) == 0, "Could not restore the test floor.");
        for (ActorId i = 0; i < 12; ++i) {
            auto frame = at(rig, static_cast<float>(i % 4) * 1.8f - 2.7f, 1.8f);
            for (std::size_t j = 1; j < frame.size(); j += 7) frame[j] += static_cast<float>(i / 4) * 1.8f - 1.8f;
            const auto reaction = i % 2 ? Reaction::catch_fall : Reaction::dead;
            check(world->start(i + 10, skeleton, frame, {}, 0, reaction, error), error);
        }
        const auto begin = std::chrono::steady_clock::now();
        run(*world, 120, 1.0 / 60);
        const auto elapsed = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin);
        for (ActorId i = 0; i < 12; ++i) {
            const auto hip = hips(*world, i + 10, rig);
            check(hip[2] > -.15f && hip[2] < 1.8f, "A simulated crowd member left the floor.");
            check(world->stop(i + 10), "A crowd member lost its host handle.");
        }
        std::cout << "PASS: " << rig.parents.size() << " SR2 bones, 2 LEAD agents, transferred X velocity "
                  << v[0] << " m/s. Hip height " << initial[2] << " m at takeover, " << supported[2]
                  << " m on floor, " << unsupported[2] << " m after floor removal. Handle reuse passed. "
                  << "12 simultaneous ragdolls, 120 simulation ticks, " << elapsed.count() / 120 << " ms/tick.\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "FAIL: " << ex.what() << '\n';
        return 1;
    }
}
