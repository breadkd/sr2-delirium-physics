#pragma once

#include "ragdoll_host.hpp"

#include <array>
#include <cstdint>
#include <memory>
#include <span>

struct NmWorld;
struct NmAgent;

namespace sr2 {

struct CollisionFocus {
    std::uint32_t owner;
    std::array<float, 3> position; // Native SR2 world x, y (up), z, in metres.
};

struct PlayerTouch {
    std::uint32_t player{};
    int part{-1};
    float speed{}, closing_speed{}, impulse{}, penetration{}; // m/s, m/s, N s, metres.
    const char *source{"controller"};
};

// Sample the same streamed water volume and wave height as SR2's rigid bodies.
// The result is the native surface height in metres, or NaN on dry land.
float update_water(HMODULE game, NmWorld *world, NmAgent *agent, const CollisionFocus &pelvis,
                   float previous_level) noexcept;

// Confirm an upward native static surface still supports the destination X/Z.
bool crossed_static_floor(HMODULE game, std::array<float, 3> previous, std::array<float, 3> proposed,
                          float &surface_y) noexcept;

class WorldCollision {
  public:
    WorldCollision() noexcept;
    ~WorldCollision();
    WorldCollision(const WorldCollision &) = delete;
    WorldCollision &operator=(const WorldCollision &) = delete;

    // Call on the game simulation thread after its Havok jobs finish. Actors
    // are all owned ragdolls in this world, including a prospective new one.
    bool update(HMODULE game, NmWorld *world, std::span<const CollisionFocus> actors,
                float elapsed_seconds = 0.0f) noexcept;
    // Sample the on-foot player's live Havok shape after its movement step.
    void sample_player(HMODULE game, float elapsed_seconds) noexcept;
    // Apply contact to the fitted body before stepping Delirium. Capsule sizes
    // are {radius, half length}, in metres, one entry per Delirium body part.
    PlayerTouch touch_player(NmAgent *agent, std::uint32_t owner,
                             std::span<const std::array<float, 2>> capsules, float elapsed_seconds) const noexcept;
    // The stable SDK contact index resolves to the game's generation-bearing
    // vehicle handle. Speed is the native OBB centre's velocity in m/s.
    std::uint32_t vehicle_for_box(int index, float *speed = nullptr) const noexcept;
    // Door constraints can attach only to a vehicle submitted in the current update.
    int active_box_for_vehicle(std::uint32_t vehicle) const noexcept;
    // Discard cached samples when the game unloads a level.
    void reset() noexcept;

  private:
    struct State;
    std::unique_ptr<State> state_;
};

} // namespace sr2
