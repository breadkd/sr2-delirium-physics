#pragma once

#include "native_ragdoll.hpp"
#include <span>

namespace sr2 {
class WorldCollision;
namespace engine { class World; }
namespace pose { struct Rig; }

namespace door_grip {
void update(engine::World& world, const WorldCollision& contacts, std::span<const native::Ragdoll> dolls,
            float seconds) noexcept;
bool attached(std::uint32_t owner) noexcept;
void interrupt(engine::World& world, std::uint32_t owner, const char* reason) noexcept;
void reset(engine::World& world) noexcept;
native::Vec render_offset(std::uint32_t owner, unsigned ticks, float interpolation) noexcept;
native::Vec publication_offset(std::uint32_t owner) noexcept;
void align_palms(engine::World& world, std::uint32_t owner, const pose::Rig& rig, std::span<float> frames,
                 const native::Frame& left_hand, const native::Frame& right_hand) noexcept;
void observe_pose(std::uint32_t owner, const pose::Rig& rig, std::span<const float> frames,
                  const native::Frame& left_hand, const native::Frame& right_hand) noexcept;
} // namespace door_grip
} // namespace sr2
