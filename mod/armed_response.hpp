#pragma once

#include "armed_native.hpp"
#include "armed_cadence.hpp"
#include <random>

namespace sr2 {
namespace engine { class World; }

namespace armed_response {

// Lives in the same generation-checked slot as the NPC's physical body.
struct Response {
    armed_native::Weapon weapon{};
    std::uint64_t rising_item{};
    std::minstd_rand random;
    Cadence cadence{};
    bool supporting_torso{};
    unsigned shots{}, ticks{};
};

void prepare(Response& response, engine::World& world, const native::Ragdoll& doll, bool eligible);
void shoot(Response& response, engine::World& world, const native::Ragdoll& doll, unsigned ticks,
           const float* game_head);
void begin_rise(Response& response, engine::World& world) noexcept;
void stop(Response& response, engine::World& world) noexcept;
bool draw_held_weapon(native::Object human) noexcept;

} // namespace armed_response
} // namespace sr2
