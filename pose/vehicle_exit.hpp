#pragma once

#include "rig.hpp"
#include <delirium_physics.h>

namespace sr2::pose {

using ExitFrame = std::array<float, 7>;
using ExitJoints = std::array<ExitFrame, 25>;

class VehicleExit {
  public:
    bool begin(const NmVehicleExits* clips, const Rig& rig, std::span<const float> seated,
               const ExitFrame& chassis, bool passenger_side);
    bool sample(const Rig& rig, const ExitFrame& chassis, float seconds, std::span<float> sdk_world) const noexcept;
    float marker() const noexcept { return marker_; }
    int variant() const noexcept { return variant_; }

  private:
    const NmVehicleExits* clips_{};
    int variant_{};
    float marker_{};
    std::array<int, 25> bones_{};
    ExitJoints first_{};
    std::vector<ExitFrame> seat_, local_;
};

} // namespace sr2::pose
