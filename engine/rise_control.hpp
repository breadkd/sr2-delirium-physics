#pragma once

#include "delirium_physics.h"
#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace sr2::engine {

// Fitted anatomical landmarks feed the Playroom's joint motors and close the
// trunk/limb position error against parts that can actually push on the floor.
struct RiseControl {
    using Vec = std::array<float, 3>;
    struct Landmark {
        int bone = -1;
        Vec offset{}, goal{};
    };
    std::array<Landmark, 21> landmarks{};
    std::vector<float> frames;
    float mass{}, support_weight{};
    unsigned steps{}, unsteady_steps{};
    bool incoming{}, contact_driven{};
    std::array<float, 2> hand_load{};
    Vec target_offset{};

    void fit(NmAgent* actor, std::span<const std::int32_t> parts, std::span<const float> bind);
    void target(std::span<const float> pose);
    void clear();
    void place_retry(Vec hip, float floor);
    bool drive(NmAgent* actor, NmRig* rig, NmWorld* world, bool stable);
};

} // namespace sr2::engine
