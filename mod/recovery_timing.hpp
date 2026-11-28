#pragma once

#include <algorithm>

namespace sr2 {

// Count simulated time under continuous support. A single missed contact
// manifold may bridge two quiet samples but can never authorize a get-up.
struct RecoveryTiming {
    enum class Posture { moving, down, standing };
    static constexpr unsigned required_ticks = 12; // 0.20 s at the solver's 60 Hz
    Posture posture{Posture::moving};
    unsigned quiet_ticks{}, missed_ground{};
    bool supported{};

    void sample(unsigned ticks, bool still, bool grounded, bool upright, bool standing) noexcept {
        supported = grounded;
        if (!still || (upright && !standing)) {
            *this = {};
            return;
        }
        if (!grounded) {
            missed_ground += ticks;
            if (missed_ground > 2) *this = {};
            return;
        }
        missed_ground = 0;
        const auto next = standing ? Posture::standing : Posture::down;
        if (posture != next) quiet_ticks = 0;
        posture = next;
        quiet_ticks = std::min(required_ticks, quiet_ticks + std::min(ticks, 2u));
    }

    bool ready() const noexcept { return supported && quiet_ticks >= required_ticks; }
};

} // namespace sr2
