#include "armed_cadence.hpp"
#include <array>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace {
using sr2::armed_response::Cadence;

void check(bool ok, const char* message) {
    if (!ok) { std::fprintf(stderr, "%s\n", message); std::exit(1); }
}

std::vector<unsigned> firing_times(int kind, bool automatic, float refire, float low, float high, unsigned hz) {
    Cadence cadence;
    std::minstd_rand rng(4321);
    std::vector<unsigned> fired;
    unsigned previous = 0;
    for (unsigned frame = 1; frame <= 12 * hz; ++frame) {
        const unsigned now = frame * 60 / hz;
        if (cadence.ready(now - previous, true)) {
            fired.push_back(now);
            cadence.discharged(kind, automatic, refire, low, high, 3.f, rng);
        }
        previous = now;
    }
    return fired;
}
}

int main() {
    for (const unsigned hz : {30u,60u,120u}) {
        const auto pistol = firing_times(0, false, .150f, .400f, .900f, hz);
        check(pistol.size() >= 12 && pistol.size() <= 25, "Unexpected pistol cadence");
        for (std::size_t i = 1; i < pistol.size(); ++i)
            check(pistol[i]-pistol[i-1] >= 24 && pistol[i]-pistol[i-1] <= 55, "Pistol lost its NPC refire timing");
        const auto ak = firing_times(2, true, .125f, -1.f, -1.f, hz);
        unsigned in_burst = 1, pauses = 0;
        for (std::size_t i = 1; i < ak.size(); ++i) {
            const unsigned gap = ak[i] - ak[i-1];
            if (gap > 25) {
                check(gap >= 60 && gap <= 121 && in_burst >= 2 && in_burst <= 3, "Missing stock NPC pause between rifle bursts");
                in_burst = 1;
                ++pauses;
            } else {
                check(gap >= 9 && ++in_burst <= 3, "Rifle ran away within a burst");
            }
        }
        check(pauses >= 4 && ak.size() < 27, "Rifle emptied at its mechanical refire rate");
        const auto pump = firing_times(3, false, .500f, 1.600f, 2.500f, hz);
        check(pump.size() >= 4, "No pump shotgun attempts");
        for (std::size_t i = 1; i < pump.size(); ++i)
            check(pump[i]-pump[i-1] >= 96, "Slow NPC weapon setting was lost");
    }
    Cadence interrupted;
    std::minstd_rand rng(123);
    check(!interrupted.ready(5, true) && interrupted.ready(1,true), "No acquisition time");
    interrupted.discharged(2, true, .125f, 1.5f, 1.5f, 2.f, rng);
    check(!interrupted.ready(26, false) && !interrupted.remaining, "Lost aim kept an open burst");
    check(!interrupted.ready(0, true) && !interrupted.ready(63, true) && interrupted.ready(1, true),
          "Interrupted burst skipped its configured trigger pause");
    interrupted.discharged(2, true, .125f, 1.5f, 1.5f, 2.f, rng);
    check(interrupted.ready(13, true), "Second round of clear burst was delayed");
    interrupted.blocked();
    check(!interrupted.ready(76, true) && interrupted.ready(1, true), "Clearing cover bypassed trigger recovery");
    interrupted.discharged(2, true, .6f, 1.5f, 1.5f, 2.f, rng);
    check(!interrupted.ready(35, true) && interrupted.ready(2, true) && interrupted.remaining,
          "Long mechanical cycle was treated as a loss of aim");
    std::puts("PASS: wounded NPC singles, native delays, short bursts, recovery pauses and reacquisition at 30/60/120 Hz.");
}
