#pragma once

#include "rig.hpp"

namespace sr2::pose {

// A muscle target in SDK world space. Fit the standing legs and torso over the
// current support, carrying the arms from the end of the character's own clip.
bool supported_stance(const Rig& rig, std::span<const float> clip, std::array<float, 3> ground,
                      std::array<float, 3> forward, std::span<float> output) noexcept;

} // namespace sr2::pose
