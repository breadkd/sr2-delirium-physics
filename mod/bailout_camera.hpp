#pragma once

#include "native_ragdoll.hpp"

namespace sr2::bailout_camera {

void begin(std::uint32_t player, std::uint32_t vehicle, native::Vec torso, float speed) noexcept;
void track(std::uint32_t player, native::Vec torso) noexcept;
void reset() noexcept;
void update_view() noexcept;

} // namespace sr2::bailout_camera
