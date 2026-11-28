#pragma once

#include "native_ragdoll.hpp"
#include "world_collision.hpp"
#include <optional>

struct NmVehicleExits;

namespace sr2::player_bailout {

struct Departure {
    std::uint32_t vehicle{};
    native::Vec velocity{}; // Native SR2 world velocity at the driver's position.
    std::span<const float> pose, previous_pose;
    float pose_interval{};
    bool authored{};
    int variant{};
    unsigned draws{};
    float clip_seconds{};
    native::Vec spin{}, pivot{};
};

void set_animations(const NmVehicleExits* installed) noexcept;
bool animating(std::uint32_t owner) noexcept;
std::optional<CollisionFocus> collision_focus() noexcept;
void render(native::Object human) noexcept;
void sample(float seconds) noexcept;
std::optional<Departure> pending(const native::Ragdoll& doll, const pose::Rig& rig) noexcept;
void clear() noexcept;

} // namespace sr2::player_bailout
