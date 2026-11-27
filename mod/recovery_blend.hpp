#pragma once
#include "native_ragdoll.hpp"

namespace sr2::recovery_blend {

void seed(unsigned native_slot, const native::Ragdoll& doll) noexcept;
void forget(unsigned native_slot) noexcept;
void prune() noexcept;

// The game thread enters this scope around SR2's get-up palette evaluation.
struct Track;
Track** scope_address() noexcept;
void begin(native::Object human, float ragdoll_weight) noexcept;
void apply_bone(native::Object model_bone, const float* source, const float* destination,
                float animation_weight, float* result) noexcept;

} // namespace sr2::recovery_blend
