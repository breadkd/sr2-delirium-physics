#pragma once

#include "native_ragdoll.hpp"
#include <cstdint>

namespace sr2::armed_native {

enum class Trigger : int { unknown = -1, single, burst, rapid, continuous };

struct Weapon {
    std::uint32_t owner{}, target{}, item{};
    int kind{-1};
    bool left{};
    float range{};
    Trigger trigger{Trigger::unknown};
    // Seconds. A negative NPC delay means the retail weapon has no NPC override.
    float refire{}, npc_refire_min{-1.f}, npc_refire_max{-1.f};
};

bool supported() noexcept;
bool install() noexcept;
bool uninstall() noexcept;
void clear() noexcept;
void note_firearm_target(native::Object human) noexcept;

// Positions and directions are in SR2's native Y-up world. Optional opponent
// landmarks are pelvis, spine, chest and head, or all zero when unavailable.
bool observe(const native::Ragdoll& doll, Weapon& weapon, native::Vec& player_target,
             std::array<native::Vec, 4>* opponent_bones = nullptr) noexcept;
// Forward comes from the muzzle tag. Up is the drawn primary weapon's top axis.
bool muzzle(const native::Ragdoll& doll, const Weapon& weapon, native::Vec& origin,
            native::Vec& forward, native::Vec* up = nullptr) noexcept;
bool fire(const native::Ragdoll& doll, const Weapon& weapon, native::Vec muzzle_origin, native::Vec world_aim) noexcept;

} // namespace sr2::armed_native
