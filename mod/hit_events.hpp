#pragma once

#include "native_ragdoll.hpp"
#include <array>
#include <filesystem>

struct NmAgent;
struct NmWorld;

namespace sr2::hit_events {

struct Binding {
    int part{-1};
    float mass{};
};
using BodyMap = std::array<Binding, 11>;

struct Report {
    unsigned linear{}, point{}, skipped{}, errors{};
    float impulse{}; // Sum of the magnitudes delivered, in N s.
    int first_part{-1};
    native::Vec first_at{}, first_impulse{};
};

struct Gunshot {
    std::uint32_t owner{};
    native::Object human{};
    native::Vec at{}, direction{}; // Actual SR2 ray, in SDK coordinates.
    float health{}, weapon_force{};
    const char* set{};
    bool was_ragdolled{};
    float task_force{50.f};
    std::uint64_t order{};
    int part{-1}, region{};
    // Impact offset (metres) and outward direction in the struck SR2 bone's axes.
    native::Vec bone_local{}, normal_local{};
    // Anatomical landmark in the shot reader's part map, or -1 when unavailable.
    int bone{-1};
    native::Vec normal{};
};

struct ShotLocation {
    int part{-1};
    native::Vec at{}, local{}, normal{};
    const char* source{};
    bool moving_balance{};
};

inline bool is_leg_hit(const Gunshot& shot) noexcept { return shot.part >= 1 && shot.part <= 6; }

bool supported() noexcept;
bool install() noexcept;
bool load_weapon_tasks(const std::filesystem::path& gta_iv) noexcept;
bool next_shot(Gunshot& out) noexcept;
// Supply the Playroom point impulse only for the exact shot that caused this
// mod to request a new SR2 ragdoll after the native shot had already finished.
bool react(const Gunshot& shot, NmAgent* agent, const NmWorld* scene,
           bool supply_point_push = false, ShotLocation* location = nullptr,
           std::span<const std::array<float, 2>> fitted_capsules = {}, native::Vec incoming = {}) noexcept;

// Snapshot the original dynamic mass before changing the body's motion type.
Binding capture(native::Object body, int part) noexcept;
void attach(const native::Ragdoll& doll, const BodyMap& map) noexcept;
void detach(const native::Ragdoll& doll) noexcept;
// Returns the current SR2 owner handle of a Delirium-driven body, or zero.
std::uint32_t owned_keyframed_proxy(native::Object body) noexcept;
// Forward each discarded whole-body or contact impulse once, for any gameplay
// source. Dynamic native velocity changes are independently read by the driver.
Report apply(const native::Ragdoll& doll, NmAgent* agent) noexcept;

} // namespace sr2::hit_events
