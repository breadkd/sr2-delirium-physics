#pragma once

#include "rig.hpp"
#include "rig_math.hpp"

namespace sr2::pose {

// One standing character's transition from its final physical pose to SR2's
// moving animation. All poses are in asset bone order, native world metres
// (Y up), packed xyz + xyzw, including any final procedural hand corrections.
class StandingPose {
public:
    bool begin(const Rig& rig, std::span<const float> displayed_source,
               std::span<const float> first_native_target);

    // progress is elapsed/duration. Supported in-place when target and output
    // are the same span. An invalid input leaves a false result for the host.
    bool sample(std::span<const float> live_native_target, float progress,
                std::span<float> output) const noexcept;

private:
    struct Bone {
        int parent{};
        detail::Quat source_rotation{}, rotation_correction{}, direction_correction{};
        detail::Vec3 source_direction{}, root_offset{};
        float source_length{};
        bool contact{}, initial_direction{};
    };
    std::vector<Bone> bones_;
    std::vector<float> displayed_source_;
    float source_lowest_{};
};

} // namespace sr2::pose
