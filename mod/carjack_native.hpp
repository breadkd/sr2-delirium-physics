#pragma once

#include "native_ragdoll.hpp"

#include <cstdint>
#include <optional>

namespace sr2::carjack_native {

struct Attempt {
    std::uint32_t owner{}, vehicle{};
    native::Object human{};
    int seat{};
};

std::optional<Attempt> attempt() noexcept;
// Returns the animated door attachment in SR2 world coordinates (Y up) and speed in m/s.
bool handle_for_driver(const Attempt& attempt, native::Vec& handle, float& horizontal_speed) noexcept;
bool request_ragdoll(const Attempt& attempt, int duration_ms) noexcept;

} // namespace sr2::carjack_native
