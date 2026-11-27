#pragma once

#include "delirium_physics.h"
#include "rig_math.hpp"
#include <array>

namespace sr2::armed_response {

// One impulse per confirmed SR2 discharge. The fitted hand and forearm take
// the kick through their joints, and the existing aim muscles bring them back.
inline bool recoil(NmAgent* actor, int hand, int kind, const std::array<float, 3>& forward,
                   const std::array<float, 3>& gun_up) noexcept {
    using namespace pose::detail;
    constexpr std::array kick{1.15f, 1.60f, 3.50f, 3.90f}; // pistol, SMG, rifle, shotgun
    if (!actor || (hand != 16 && hand != 20) || kind < 0 || kind >= static_cast<int>(kick.size())) return false;
    const auto barrel = unit(read3(forward.data()));
    if (!(dot(barrel, barrel) > .5f)) return false;
    const auto up = read3(gun_up.data());
    const auto rise = unit(up - barrel * dot(up, barrel));
    if (!(dot(rise, rise) > .5f)) return false;
    std::array<float, 3> wrist{}, forearm{};
    float hand_mass{}, arm_mass{};
    if (nm_agent_get_part_transform(actor, hand, wrist.data(), nullptr) < 0 ||
        nm_agent_get_part_transform(actor, hand - 1, forearm.data(), nullptr) < 0 ||
        nm_agent_get_part_body(actor, hand, &hand_mass, nullptr, nullptr) < 0 ||
        nm_agent_get_part_body(actor, hand - 1, &arm_mass, nullptr, nullptr) < 0 ||
        !(hand_mass > 0.f && arm_mass > 0.f)) return false;

    const auto wrist_pos = read3(wrist.data()), arm_pos = read3(forearm.data());
    const auto hand_kick = (rise - barrel * .65f) * (hand_mass * kick[kind]);
    const auto arm_kick = (rise * .32f - barrel * .42f) * (arm_mass * kick[kind]);
    std::array<float, 3> hand_at, arm_at, hand_impulse, arm_impulse;
    // A short lever on the hand pitches the actual barrel upwards. The arm
    // also folds backwards instead of just rotating the weapon at the wrist.
    write(hand_at.data(), wrist_pos + barrel * .085f);
    write(arm_at.data(), arm_pos + (wrist_pos - arm_pos) * .55f);
    write(hand_impulse.data(), hand_kick);
    write(arm_impulse.data(), arm_kick);
    return nm_agent_apply_impulse(actor, hand, hand_at.data(), hand_impulse.data()) == 0 &&
           nm_agent_apply_impulse(actor, hand - 1, arm_at.data(), arm_impulse.data()) == 0;
}

} // namespace sr2::armed_response
