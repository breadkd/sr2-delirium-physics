#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "delirium_physics.h"
#include "rise_control.hpp"

namespace sr2::engine {

using ActorId = std::uint32_t; // The host's generation-aware character handle.
inline constexpr float car_contact_speed_limit = 16.f; // metres per second

// Parent indices precede children. Each frame is world xyz and quaternion xyzw
// in Delirium's right-handed, Z-up metre space.
struct SkeletonView {
    std::span<const std::int32_t> parents;
    std::span<const std::int32_t> parts;
    std::span<const float> bind_frames;
};

enum class Reaction { catch_fall, balance, dead };

// Physical measurements of the animated prop and the independent wound arm.
// Vectors use SDK world coordinates. Absent wounds have part and hand -1.
struct AimState {
    int gun_hand{-1}, wound_part{-1}, wound_hand{-1};
    std::array<float, 3> muzzle{}, forward{}, target{}, wound{}, palm{};
    float angle_degrees{}, wound_gap{};
    bool withdrawn{};
    std::array<float, 3> up{};
    bool has_up{};
};

// Physical measurements in SDK world metres. Heights are above sampled support.
// Ground is the feet's midpoint projected onto their actual floor. Forward is
// the horizontal facing direction of the physical shoulders.
struct RiseState {
    std::array<float, 3> ground{}, forward{};
    std::array<float, 2> foot_height{};
    float hip_height{}, head_height{}, torso_up{}, speed{};
    bool active{}, grounded{}, supported{}, over_feet{}, upright{}, stable{}, ready{}, balance_check{};
};

// Owned and called on the game's simulation thread. A world spans all active
// characters in one level and must be destroyed when that level is unloaded.
class World {
public:
    static std::unique_ptr<World> open(const std::filesystem::path& gta_iv,
                                       const std::filesystem::path& private_data,
                                       std::string& error);
    World(const World&) = delete;
    World& operator=(const World&) = delete;
    ~World();

    // previous_frames may be empty if the game has no preceding animation sample.
    bool start(ActorId id, const SkeletonView& skeleton, std::span<const float> now,
               std::span<const float> previous_frames, float sample_seconds,
               Reaction reaction, std::string& error);
    // After calibrating native proxies, release the body from the last animated pose.
    bool take_animation(ActorId id, std::span<const float> now, std::span<const float> previous,
                        float seconds, std::string& error);
    bool stop(ActorId id);
    bool react(ActorId id, Reaction reaction, std::string& error);
    bool begin_aim(ActorId id, int gun_hand, const std::array<float, 3>& muzzle,
                   const std::array<float, 3>& forward, const std::array<float, 3>& target,
                   std::string& error);
    bool aim_target(ActorId id, const std::array<float, 3>& target);
    bool aim_up(ActorId id, const std::array<float, 3>& native_up);
    bool aim_state(ActorId id, AimState& out) const;
    void stop_aim(ActorId id);
    bool rise_state(ActorId id, RiseState& out) const;
    bool begin_rise(ActorId id, std::string& error, bool contact_driven = false);
    bool rise_target(ActorId id, std::span<const float> world_sdk_frames, std::string& error,
                     bool allow_standing_balance = true, std::array<float, 2> hand_load = {});
    void cancel_rise(ActorId id);
    // The first callback samples host contacts once for the elapsed interval.
    // The second observes the current solver pose before each fixed tick.
    bool advance(double game_seconds, std::string& error, unsigned* completed_ticks = nullptr,
                 void (*before_steps)(unsigned ticks) = nullptr, void (*before_tick)() = nullptr);
    float interpolation_fraction() const noexcept;

    // Returns the hip bone index or -1. Output is 4 local-rotation floats per
    // bone followed by the pelvis world position (3 floats).
    int pose(ActorId id, std::span<float> output, std::string& error) const;

    // Valid while the world or character is alive. The host supplies actual level
    // collision via nm_world_set_mesh/boxes and dispatches hits to the SDK here.
    NmWorld* scene() const { return world_.get(); }
    NmAgent* actor(ActorId id) const;
    // Fitted capsule radius and half length in metres, in SDK part order.
    std::span<const std::array<float, 2>> capsules(ActorId id) const;
    std::size_t actor_count() const { return actors_.size(); }

private:
    World() = default;
    struct Actor {
        std::unique_ptr<NmAgent, decltype(&nm_agent_destroy)> agent{nullptr, nm_agent_destroy};
        std::unique_ptr<NmRig, decltype(&nm_rig_destroy)> rig{nullptr, nm_rig_destroy};
        std::array<std::array<float, 2>, 21> capsules{};
        std::size_t bones = 0;
        float standing_hip{}, standing_head{};
        bool rising{}, balancing_rise{}, allow_standing_balance = true;
        unsigned stable_steps{};
        RiseControl rise;
    };
    bool observe_rise(ActorId id, Actor& entry);
    std::unique_ptr<NmBuild, decltype(&nm_build_destroy)> base_{nullptr, nm_build_destroy};
    std::unique_ptr<NmWorld, decltype(&nm_world_destroy)> world_{nullptr, nm_world_destroy};
    std::map<ActorId, Actor> actors_;
    std::vector<NmAgent*> step_agents_;
    double remainder_ = 0;
    bool step_failed_ = false;
};

} // namespace sr2::engine
