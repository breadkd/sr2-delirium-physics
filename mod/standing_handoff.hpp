#pragma once

#include "native_ragdoll.hpp"

namespace sr2::standing_handoff {

void begin(unsigned index, const native::Ragdoll& doll, const pose::Rig& rig,
           std::span<const float> last_native_world, native::Vec presentation_offset) noexcept;
void render(native::Object human) noexcept;
void advance(float game_seconds) noexcept;
void clear() noexcept;

} // namespace sr2::standing_handoff
