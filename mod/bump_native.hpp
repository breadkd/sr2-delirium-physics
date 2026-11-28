#pragma once

#include "native_ragdoll.hpp"

namespace sr2::bump_native {

struct Contact {
    std::uint32_t owner{}, player{};
    native::Object human{};
    native::Vec point{}, direction{}; // Delirium world, Z up; direction from player to recipient.
    float closing{};                  // Metres per second along the contact normal.
    std::uint64_t order{};
    native::Vec incoming{};           // Measured pre-contact locomotion, Z up.
};

void sample(float seconds) noexcept;
native::Vec recent_velocity(native::Object human) noexcept;
bool next(Contact& contact) noexcept;
void clear() noexcept;
bool supported() noexcept;
bool install() noexcept;
bool uninstall() noexcept;

} // namespace sr2::bump_native
