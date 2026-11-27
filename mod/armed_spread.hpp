#pragma once

#include "rig_math.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <random>

namespace sr2::armed_response {

using Vector = std::array<float, 3>;

// SR2's fitted Head bone faces along local +Z. A character can still see a
// target at their shoulder, including while lying on either side.
inline bool head_can_see(const float* game_head, Vector game_target) noexcept {
    using namespace pose::detail;
    if (!game_head) return false;
    auto rotation = read4(game_head + 3);
    if (!normalize(rotation)) return false;
    const auto toward = unit(read3(game_target.data()) - read3(game_head));
    const auto forward = rotate(rotation, {0,0,1});
    constexpr float peripheral_limit = -.08716f; // 95 degrees from the face
    return dot(toward, toward) > .5f && dot(toward, forward) >= peripheral_limit;
}

// The fitted SR2 shoulders, chest and pelvis define anatomical forward even
// after falling. A prone character can aim sideways. An upright character
// must turn before shooting over their back.
inline bool torso_can_aim(Vector pelvis, Vector chest, Vector left_shoulder,
                         Vector right_shoulder, Vector target, Vector gun_up) noexcept {
    using namespace pose::detail;
    const auto up = unit(read3(chest.data()) - read3(pelvis.data()));
    const auto front = unit(cross(up, read3(right_shoulder.data()) - read3(left_shoulder.data())));
    const auto toward = unit(read3(target.data()) - read3(chest.data()));
    const auto grip = unit(read3(gun_up.data()));
    if (dot(front, front) < .5f || dot(toward, toward) < .5f || dot(grip, grip) < .5f) return false;
    const float upright = std::clamp((up.z - .4f) / .4f, 0.f, 1.f);
    // Leave room for a fallen character to cant the gun with their arm. While
    // standing, wait for the wrist to bring an overturned weapon back around.
    return dot(front, toward) >= std::lerp(-.87f, -.40f, upright) &&
           grip.z >= std::lerp(-1.f, -.36f, upright);
}

// The gun's movement relative to the character widens the game spread.
// Rotating around the barrel leaves its direction unchanged.
inline float spread_degrees(Vector muzzle_forward, Vector hand_velocity, Vector body_velocity,
                            Vector hand_spin) noexcept {
    using namespace pose::detail;
    const float sway = length(cross(read3(hand_spin.data()), unit(read3(muzzle_forward.data()))));
    const float reach = length(read3(hand_velocity.data()) - read3(body_velocity.data()));
    return 2.f + 8.f * std::clamp(sway / 9.f + reach / 6.f, 0.f, 1.f);
}

// Draw uniformly over a cone about the current barrel, including when it is vertical.
inline Vector spread_direction(Vector forward, float degrees, std::minstd_rand& random) noexcept {
    using namespace pose::detail;
    const auto axis = unit(read3(forward.data()));
    if (!(dot(axis, axis) >= .5f) || !std::isfinite(degrees)) return {};
    const float limit = std::clamp(degrees, 0.f, 89.f) * std::numbers::pi_v<float> / 180.f;
    const float depth = std::lerp(1.f, std::cos(limit), std::generate_canonical<float, 24>(random));
    const float turn = 2.f * std::numbers::pi_v<float> * std::generate_canonical<float, 24>(random);
    const auto right = perpendicular(axis);
    const auto up = cross(axis, right);
    const float radius = std::sqrt(std::max(0.f, 1.f - depth * depth));
    const auto direction = axis * depth + (right * std::cos(turn) + up * std::sin(turn)) * radius;
    return {direction.x, direction.y, direction.z};
}

} // namespace sr2::armed_response
