#pragma once

#include "player_contact.hpp"

#include <cstdint>

namespace sr2::player_contact {

struct FootRig {
    std::uintptr_t animation{}, asset{}, layout{}, buffer{};
    int handle{-1};
    std::array<short, 6> compact{};
    bool operator==(const FootRig &) const = default;
};

// Native model-space points in left/right knee, ankle, toe order. The entity
// axes and origin put them into SR2's Y-up world, including customization scale.
using FootPoints = std::array<Vec, 6>;
struct FootPalette {
    FootRig rig;
    FootPoints local{};
    Basis axes{};
    Vec origin{};
};

struct FootShapes {
    std::array<Capsule, 4> shapes{}; // left shoe/shin, then right shoe/shin
    bool present{}, continuous{};
};

struct FootHistory {
    FootRig rig;
    FootPoints target{}, shown{};
    float since_sample{}, remaining{}, walking{};
};

inline float foot_change(const FootPoints &a, const FootPoints &b) {
    float largest = 0.f;
    for (std::size_t i = 0; i < a.size(); ++i) {
        const Vec delta = sub(a[i], b[i]);
        largest = std::max(largest, dot(delta, delta));
    }
    return std::sqrt(largest);
}

inline FootShapes sample_feet(FootHistory &history, const FootPalette &palette, float seconds,
                              float root_speed, bool same_controller) {
    FootShapes result{};
    if (palette.rig.handle < 0 || !(seconds > 0.f && seconds <= .15f) || !std::isfinite(root_speed)) {
        history = {};
        return result;
    }
    bool continuous = same_controller && history.rig == palette.rig;
    const float elapsed = history.since_sample + seconds;
    const float change = foot_change(palette.local, history.target);
    if (continuous && change > .00035f && (elapsed > .15f || change > .025f + 13.f * elapsed))
        continuous = false; // A stale pose or animation cut is a new starting point.
    if (!continuous) {
        history = {};
        history.rig = palette.rig;
        history.target = history.shown = palette.local;
    } else if (change > .00035f) {
        // A 30 Hz palette can be read on two successive 60 Hz physics ticks.
        // Consume its displacement over the measured animation interval.
        history.remaining = elapsed;
        history.since_sample = 0;
        history.target = palette.local;
    } else {
        history.since_sample = std::min(elapsed, .25f);
    }
    if (history.remaining > 0.f) {
        const float fraction = std::min(1.f, seconds / history.remaining);
        for (std::size_t i = 0; i < history.shown.size(); ++i)
            history.shown[i] = mix(history.shown[i], history.target[i], fraction);
        history.remaining = std::max(0.f, history.remaining - seconds);
    }
    // Rendering and the native controller can publish on different ticks.
    // A short motion window covers the last step, then idle foot animation
    // stops applying impulses to a parked NPC.
    history.walking = root_speed > .15f ? .10f : std::max(0.f, history.walking - seconds);
    FootPoints world{};
    for (std::size_t i = 0; i < world.size(); ++i) {
        const Vec native = add(palette.origin, turn(palette.axes, history.shown[i]));
        world[i] = {native[0], native[2], native[1]};
        if (!finite(world[i]))
            return {};
    }
    for (int side = 0; side < 2; ++side) {
        const auto knee = world[3 * side], ankle = world[3 * side + 1], toe = world[3 * side + 2];
        const float shin = length(sub(knee, ankle)), foot = length(sub(ankle, toe));
        if (!(shin >= .18f && shin <= .8f && foot >= .065f && foot <= .34f))
            return {};
        // A stock SR2 fit has a 0.40 m shin with radius 0.072 m, and a
        // 0.166 m ankle-to-toe span with foot half-height 0.039 m. Apply
        // the proportions to this player's actual animated segment lengths.
        result.shapes[2 * side] = {ankle, toe, .24f * foot};
        result.shapes[2 * side + 1] = {mix(knee, ankle, .17f), mix(knee, ankle, .83f), .17f * shin};
    }
    result.present = true;
    result.continuous = continuous && history.walking > 0.f;
    return result;
}

} // namespace sr2::player_contact
