#pragma once

#include "native_ragdoll.hpp"

#include <cstdint>
#include <optional>

namespace sr2::carjack_native {

struct Attempt {
    std::uint32_t owner{}, vehicle{};
    native::Object human{}, interaction{};
    int seat{};

    bool operator==(const Attempt&) const = default;
};

struct Reach {
    Attempt attempt;
    native::Vec handle;
};

std::optional<Reach> reachable_attempt() noexcept;
// Returns the animated door attachment in SR2 world coordinates (Y up) and speed in m/s.
bool handle_for_driver(const Attempt& attempt, native::Vec& handle, float& horizontal_speed) noexcept;
bool request_ragdoll(const Attempt& attempt, int duration_ms) noexcept;

} // namespace sr2::carjack_native
