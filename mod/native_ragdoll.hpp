#pragma once

#include "rig.hpp"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>

namespace sr2::native {

using Object = std::byte*;
using Vec = std::array<float, 3>;
using Frame = std::array<float, 7>;
using Bodies = std::array<Object, 11>;
struct alignas(16) Transform {
    float axis[4][4];
};

struct Ragdoll {
    std::uint32_t owner{};
    Object human{}, record{};
    Bodies bodies{};
};

// Damage can arrive from several game callbacks between two physics substeps.
inline std::uint64_t next_hit_order() noexcept {
    static std::atomic<std::uint64_t> order{};
    return order.fetch_add(1, std::memory_order_relaxed);
}

void use_image(Object image) noexcept;
Object address(std::uintptr_t preferred) noexcept;
Ragdoll active_slot(unsigned index) noexcept;
bool same_instance(const Ragdoll& a, const Ragdoll& b) noexcept;
pose::Rig bind_rig(const Ragdoll& doll);
bool sample_skeleton(const Ragdoll& doll, const pose::Rig& rig, std::span<float> frames) noexcept;
int start_bone(const Ragdoll& doll, int shape) noexcept;
bool dead(const Ragdoll& doll) noexcept;
bool burning(const Ragdoll& doll) noexcept;
bool local_player(const Ragdoll& doll) noexcept;
bool can_hold_wound(Object human) noexcept;
Object human_for_owner(std::uint32_t owner) noexcept;
bool request_hit_ragdoll(Object human, int duration_ms) noexcept;
void allow_leg_wound_time(Object human, int duration_ms) noexcept;
std::uint32_t request_player_ragdoll() noexcept;
float health_fraction(const Ragdoll& doll) noexcept;
Vec hip_position(const Ragdoll& doll) noexcept;
Transform body_transform(Object body) noexcept;
Vec linear_velocity(Object body) noexcept;
Vec angular_velocity(Object body) noexcept;
Vec center_of_mass(Object body) noexcept;
unsigned motion_type(Object body) noexcept;
bool set_motion_type(Object body, unsigned type) noexcept;
void set_body_state(Object body, const Transform& transform, Vec velocity, Vec spin) noexcept;

Transform native_transform(const Frame& sdk);
Transform compose(const Transform& parent, const Transform& child) noexcept;
Transform relative_to(const Transform& parent, const Transform& child) noexcept;
Vec to_sdk(Vec v) noexcept;
Vec to_sdk_spin(Vec v) noexcept;
Vec add(Vec a, Vec b) noexcept;
Vec subtract(Vec a, Vec b) noexcept;
Vec cross(Vec a, Vec b) noexcept;
bool finite(Vec a) noexcept;
} // namespace sr2::native
