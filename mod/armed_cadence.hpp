#pragma once

#include <algorithm>
#include <cmath>
#include <random>

namespace sr2::armed_response {

// NPC trigger decisions run on Delirium's fixed 60 Hz clock. The game can
// still reject any one of them for refire, ammo, range or line of sight.
struct Cadence {
    unsigned wait{}, next_pull{}, sight{}, remaining{}, off_target{};

    bool ready(unsigned ticks, bool aligned) noexcept {
        if (!ticks) return false;
        wait -= std::min(wait, ticks);
        next_pull -= std::min(next_pull, ticks);
        off_target = aligned ? 0 : off_target + std::min(ticks, 26u - off_target);
        if (off_target >= 26) remaining = 0;
        sight = aligned ? sight + std::min(ticks, 12u - sight) : 0;
        return !wait && (remaining || !next_pull) && sight >= (remaining ? 2u : 6u);
    }

    void blocked() noexcept {
        // Cover, an empty magazine or another native veto interrupts the pull.
        remaining = sight = 0;
    }

    void discharged(int kind, bool automatic, float refire, float native_min, float native_max,
                    float spread, std::minstd_rand& random) {
        const auto between = [&](float low, float high) {
            return std::uniform_real_distribution<float>(low, high)(random);
        };
        const float sway = std::clamp((spread - 2.f) / 8.f, 0.f, 1.f);
        float recovery;
        if (automatic) {
            if (!remaining) {
                // A character struggling to hold their aim uses a shorter burst.
                remaining = sway > .75f ? 2u : std::uniform_int_distribution<unsigned>(2, 3)(random);
            }
            --remaining;
            recovery = between(.72f, 1.12f) + .26f * sway;
        } else if (kind == 3 || kind == 2) {
            recovery = between(.70f, 1.08f) + .14f * sway;
        } else {
            recovery = between(.42f, .66f) + .12f * sway;
        }
        // SR2 uses the NPC window between trigger pulls and a 1–2 second
        // fallback for an unset entry. An interrupted burst owes this pause
        // from its last actual round, even if its next round was already due.
        const bool configured = std::isfinite(native_min) && std::isfinite(native_max) &&
                                native_min >= 0.f && native_max >= native_min;
        const float npc_pause = configured ? between(native_min, native_max) : between(1.f, 2.f);
        const auto ticks = [](float s) { return static_cast<unsigned>(std::ceil(std::min(s, 3600.f) * 60.f)); };
        next_pull = ticks(std::max(recovery, npc_pause));
        const float mechanical = std::isfinite(refire) ? std::max(0.f, refire) : 0.f;
        wait = ticks(remaining ? std::max(mechanical, between(.15f, .21f)) : mechanical);
        sight = off_target = 0;
    }
};

} // namespace sr2::armed_response
