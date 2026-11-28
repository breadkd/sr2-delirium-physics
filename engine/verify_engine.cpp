#include "delirium_world.hpp"
#include "rig.hpp"
#include "../mod/bump_response.hpp"
#include "../mod/ragdoll_button.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <xmmintrin.h>

void verify_landing_and_rest(sr2::engine::World& world, const sr2::pose::Rig& rig);
void verify_living_fall(sr2::engine::World& world, const sr2::pose::Rig& rig);
void verify_vehicle_contacts(sr2::engine::World& world, const sr2::pose::Rig& rig);
void verify_bailout_contacts(sr2::engine::World& world, const sr2::pose::Rig& rig);
void verify_vehicle_animation(std::filesystem::path gta, const sr2::pose::Rig& rig);
void verify_wound_contacts(sr2::engine::World& world, const sr2::pose::Rig& rig);
void verify_armed_recoil(sr2::engine::World& world, const sr2::pose::Rig& rig);
void verify_car_doors(sr2::engine::World& world, const sr2::pose::Rig& rig);
void verify_physical_rise(sr2::engine::World& world, const sr2::pose::Rig& rig, std::filesystem::path gta);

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

struct BumpMotion {
    float impulse{}, shared{}, peak_speed{}, com_quarter{}, com_half{}, hip_quarter{}, chest_half{};
    float foot_travel{}, foot_lift{}, furthest{};
    unsigned lean_ticks{}, stable_tick{}, fall_tick{};
};

BumpMotion measure_bump(World& world, const Rig& rig, const SkeletonView& skeleton, int struck,
                        sr2::player_contact::Vec offset, sr2::player_contact::Vec direction,
                        float closing) {
    using namespace sr2::player_contact;
    constexpr ActorId id = 39;
    std::string error;
    check(world.start(id, skeleton, rig.bind_frames, {}, 0, Reaction::balance, error), error);
    auto* actor = world.actor(id);
    const auto position = [actor](int part) {
        Vec point{};
        check(nm_agent_get_part_transform(actor, part, point.data(), nullptr) == 0, "Missing bump test part.");
        return point;
    };

    const Vec normal = normalize(direction);
    const Vec point = add(position(struck), offset);
    const Vec hip = position(0), chest = position(10);
    const std::array<Vec, 2> feet{position(3), position(6)};
    Vec start{}, before{};
    check(nm_agent_get_com(actor, start.data(), before.data()) == 0, "Missing initial bump velocity.");
    const float mass = nm_agent_get_mass(actor);
    int part = -1;
    BumpMotion motion;
    motion.impulse = sr2::bump_response::apply(actor, point, direction, closing, &part, &motion.shared);
    check(part == struck && motion.shared > 0.f && motion.impulse > motion.shared &&
          motion.impulse - motion.shared <= 30.001f && motion.impulse <= mass * 2.81f,
          "Invalid local or shared impulse for a fitted standing contact.");
    Vec center{}, velocity{};
    check(nm_agent_get_com(actor, center.data(), velocity.data()) == 0 &&
          length(sub(center, start)) < .00001f &&
          length(sub(sub(velocity, before), mul(normal, motion.shared / mass))) < .0001f,
          "A shared standing impulse changed position instantly or transferred the wrong momentum.");
    motion.lean_ticks = sr2::bump_response::begin_lean(actor, world.scene(), direction, closing);

    for (unsigned tick = 1; tick <= 180; ++tick) {
        run(world, 1, 1.0 / 60);
        if (tick == motion.lean_ticks)
            sr2::bump_response::end_lean(actor, world.scene());
        check(nm_agent_get_com(actor, center.data(), velocity.data()) == 0, "Missing bump motion.");
        const float displacement = dot(sub(center, start), normal);
        motion.furthest = std::max(motion.furthest, displacement);
        if (tick <= 3)
            motion.peak_speed = std::max(motion.peak_speed, dot(sub(velocity, before), normal));
        if (tick == 15) {
            motion.com_quarter = displacement;
            motion.hip_quarter = dot(sub(position(0), hip), normal);
        }
        if (tick == 30) {
            motion.com_half = displacement;
            motion.chest_half = dot(sub(position(10), chest), normal);
        }
        if (tick <= 60) {
            for (unsigned k = 0; k < feet.size(); ++k) {
                const Vec step = sub(position(k ? 6 : 3), feet[k]);
                if (tick <= 30)
                    motion.foot_travel = std::max(motion.foot_travel, std::hypot(step[0], step[1]));
                motion.foot_lift = std::max(motion.foot_lift, step[2]);
            }
        }
        sr2::engine::RiseState state{};
        check(world.rise_state(id, state), "Missing standing response posture.");
        if (!motion.stable_tick && tick >= 24 && state.stable && nm_agent_is_settled(actor) == 1)
            motion.stable_tick = tick;
        if (!motion.fall_tick && nm_agent_has_fallen(actor) == 1)
            motion.fall_tick = tick;
    }
    std::cout << "Standing bump part " << part << " at " << closing << " m/s: " << motion.impulse
              << " N s (" << motion.shared << " shared), early COM " << motion.peak_speed
              << " m/s, COM at 0.25/0.50 s " << motion.com_quarter << '/' << motion.com_half
              << " m, hip at 0.25 s " << motion.hip_quarter << " m, chest at 0.50 s "
              << motion.chest_half << " m, foot travel (0.5 s)/lift (1 s) " << motion.foot_travel << '/' << motion.foot_lift
              << " m, settled/fell at ticks " << motion.stable_tick << '/' << motion.fall_tick << ".\n";
    world.stop(id);
    return motion;
}

void verify_standing_bump(World& world, const Rig& rig, const SkeletonView& skeleton) {
    using Vec = sr2::player_contact::Vec;
    constexpr ActorId id = 39;
    constexpr Vec front{0.f, -2.f, 0.f}; // non-unit inward normal
    constexpr Vec shoulder{-.13f, .06f, .07f}, hand{.14f, .06f, .07f}, chest_mark{0.f, .1f, 0.f};
    std::string error;

    // These are normal closing speeds. A fast player brushing a fingertip
    // may close at just 0.7 m/s. Matching each part and point across gaits
    // isolates whole-body transfer from the struck limb's angular response.
    const auto graze = measure_bump(world, rig, skeleton, 20, hand, front, .7f);
    const auto walk = measure_bump(world, rig, skeleton, 10, chest_mark, front, 1.4f);
    const auto hand_jog = measure_bump(world, rig, skeleton, 20, hand, front, 2.62f);
    const auto jog = measure_bump(world, rig, skeleton, 14, shoulder, front, 3.5f);
    const auto run_bump = measure_bump(world, rig, skeleton, 14, shoulder, front, 5.67f);
    const auto side = measure_bump(world, rig, skeleton, 10, {-.14f, 0.f, .015f}, {1.f, 0.f, 0.f}, 5.67f);
    const auto sprint = measure_bump(world, rig, skeleton, 10, chest_mark, front, 10.53f);

    check(graze.lean_ticks == 0 && graze.furthest < .12f && graze.stable_tick &&
          walk.lean_ticks == 0 && walk.peak_speed > .25f && walk.chest_half > .07f &&
          walk.furthest < .25f && walk.stable_tick && !walk.fall_tick,
          "A glancing bump drifted away, or ordinary walking failed to jostle and recover upright.");
    check(hand_jog.impulse - hand_jog.shared < .5f && hand_jog.com_quarter > .10f &&
          hand_jog.com_half > .2f && hand_jog.foot_lift > .06f && hand_jog.stable_tick,
          "A small local hand impulse swallowed the body collision or failed to produce a step.");
    check(jog.lean_ticks > hand_jog.lean_ticks && run_bump.lean_ticks > jog.lean_ticks &&
          sprint.lean_ticks > run_bump.lean_ticks && sprint.lean_ticks <= 12 &&
          jog.peak_speed > walk.peak_speed * 1.6f && run_bump.peak_speed > jog.peak_speed * 1.3f &&
          jog.stable_tick && !jog.fall_tick && run_bump.stable_tick && !run_bump.fall_tick,
          "Jog and run did not produce distinct steps followed by a supported recovery.");
    check(run_bump.com_quarter > .28f && run_bump.com_half > .48f && run_bump.hip_quarter > .27f &&
          run_bump.chest_half > .45f && run_bump.foot_travel > .35f && run_bump.foot_lift > .06f &&
          side.hip_quarter > .25f && side.chest_half > .48f && side.foot_travel > .35f &&
          sprint.com_quarter > run_bump.com_quarter && sprint.com_half > run_bump.com_half,
          "A direct frontal or side impact failed to displace the torso and step within half a second.");

    // A native controller mark can be more than 45 cm from the nearest
    // fitted part's centre, while the genuine inward normal still hits skin
    // within the standing controller's own 42.5 cm radius.
    check(world.start(id, skeleton, rig.bind_frames, {}, 0, Reaction::balance, error), error);
    auto* actor = world.actor(id);
    Vec chest{}, center{};
    check(nm_agent_get_part_transform(actor, 10, chest.data(), nullptr) == 0, "Missing chest for shell contact.");
    const Vec stale{chest[0] + 8.f, chest[1], chest[2]};
    int hit_part = 99;
    float shared = 99.f;
    check(sr2::bump_response::apply(actor, stale, front, 5.f, &hit_part, &shared) == 0.f &&
          hit_part == -1 && shared == 0.f && sr2::bump_response::apply(actor, chest, {}, 5.f) == 0.f &&
          sr2::bump_response::apply(actor, chest, front, 0.f) == 0.f &&
          sr2::bump_response::apply(actor, chest, front, -1.f) == 0.f &&
          sr2::bump_response::apply(actor, chest, front, std::numeric_limits<float>::infinity()) == 0.f &&
          sr2::bump_response::begin_lean(actor, world.scene(), {0.f, 0.f, 1.f}, 5.f) == 0 &&
          sr2::bump_response::begin_lean(actor, world.scene(), front, 2.49f) == 0,
          "An invalid, stationary or receding contact started a standing response.");
    const Vec mark{chest[0], chest[1] - .49f, chest[2]};
    const int nearest = nm_agent_nearest_part(actor, mark.data());
    check(nm_agent_get_part_transform(actor, nearest, center.data(), nullptr) == 0 &&
          sr2::player_contact::length(sr2::player_contact::sub(mark, center)) > .45f,
          "The standing shell fixture must exceed the old centre cutoff.");
    const Vec end{mark[0], mark[1] + .425f, mark[2]};
    Vec surface{};
    const int expected_part = nm_agent_raycast(actor, mark.data(), end.data(), surface.data(), nullptr);
    check(expected_part >= 0 && sr2::bump_response::apply(actor, mark, {0.f, -1.f, 0.f}, 4.076f, &hit_part) == 0.f &&
          hit_part == -1, "An outward or missed native shell ray pushed the body.");
    const Vec inherited{.4f, -.2f, 0.f};
    check(nm_agent_add_velocity(actor, inherited.data()) == 0, "Missing inherited standing motion.");
    Vec before{}, after{};
    check(nm_agent_get_com(actor, nullptr, before.data()) == 0, "Missing pre-contact velocity.");
    const float delivered = sr2::bump_response::apply(actor, mark, {0.f, 1.f, 0.f}, 4.076f, &hit_part, &shared);
    check(delivered > 0.f && hit_part == expected_part && nm_agent_get_com(actor, nullptr, after.data()) == 0 &&
          std::abs(after[0] - before[0]) < .0001f &&
          std::abs(after[1] - before[1] - shared / nm_agent_get_mass(actor)) < .0001f &&
          std::abs(after[2] - before[2]) < .0001f,
          "The native shell's inward contact missed the body or replaced its existing movement.");
    std::cout << "Standing controller shell reached fitted part " << hit_part << " at "
              << sr2::player_contact::length(sr2::player_contact::sub(mark, surface))
              << " m and delivered " << delivered << " N s.\n";
    world.stop(id);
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
        if (world) verify_vehicle_animation(argv[1], rig);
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
        verify_standing_bump(*world, rig, skeleton);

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
        verify_armed_recoil(*world, rig);
        verify_car_doors(*world, rig);
        verify_physical_rise(*world, rig, argv[1]);
        verify_bailout_contacts(*world, rig);
        const auto door_frame = at(rig, -1.5f - 9.f / 60.f, 2.f);
        check(world->start(77, skeleton, first, {}, 0, Reaction::catch_fall, error), error);
        check(world->take_animation(77, first, door_frame, 1.f / 60, error), error);
        auto* driver = world->actor(77);
        float door_speed[3]{};
        check(nm_agent_get_part_velocity(driver, 0, door_speed, nullptr) == 0 && std::abs(door_speed[0] - 9.f) < .002f,
              "The calibrated player lost the moving door's release velocity");
        check(nm_agent_task_jump_roll(driver, world->scene()) == 0 && nm_agent_is_catching_fall(driver) == 1,
              "The GTA IV road-vehicle task did not begin bracing");
        bool directional_roll = false;
        for (int tick = 0; tick < 180 && !directional_roll; ++tick) {
            run(*world, 1, 1.0 / 60);
            float use_direction{};
            directional_roll = nm_agent_get_param(driver, "rollDownStairs", "useCustomRollDir", &use_direction) == 1 &&
                               use_direction > 0.f;
        }
        float direction[3]{};
        check(directional_roll && nm_agent_get_param(driver, "rollDownStairs", "customRollDir", direction) == 3 &&
              direction[0] > .99f, "The GTA IV roll did not follow the car's travel");
        check(world->stop(77), "Could not release the test driver");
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
