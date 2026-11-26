#pragma once

#include "native_ragdoll.hpp"

struct NmAgent;
struct NmWorld;

namespace sr2::impact_context {

enum class Kind { melee, explosion };

struct Event {
    Kind kind{};
    std::uint32_t owner{}, source_owner{};
    native::Object human{};
    native::Vec point{}, direction{}, source{}; // World positions and direction in SDK coordinates.
    float radius{}; // Explosion radius, in metres.
    bool was_ragdolled{};
    std::uint64_t order{};
};

bool supported() noexcept;
bool install() noexcept;
bool uninstall() noexcept;
bool next(Event& event) noexcept;
bool react(const Event& event, NmAgent* agent, const NmWorld* scene) noexcept;

} // namespace sr2::impact_context
