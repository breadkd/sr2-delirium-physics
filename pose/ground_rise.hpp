#pragma once

#include "rig_math.hpp"
#include "vehicle_exit.hpp"

namespace sr2::pose {

// Model-space GTA poses and physical input use metres, Z up. The results
// are muscle targets; Delirium simulates and renders the character.
class GroundRise {
public:
    bool begin(const NmVehicleExits* clips, const Rig& rig, std::span<const float> fallen_sdk, NmWorld* world);
    bool sample(const Rig& rig, float seconds, std::span<float> target) noexcept;
    bool active() const noexcept { return clips_ != nullptr; }
    float duration() const noexcept { return duration_; }
    bool on_back() const noexcept { return variant_ == 1; }
    bool push_complete() const noexcept { return push_complete_; }
    const std::array<float, 2>& hand_load() const noexcept { return hand_load_; }

private:
    const NmVehicleExits* clips_{};
    int variant_{};
    float duration_{}, scale_{};
    std::array<int, 25> bones_{};
    std::vector<int> joints_;
    std::vector<float> fallen_;
    ExitJoints rest_{};
    detail::Quat neutral_{}, heading_{};
    detail::Vec3 initial_hip_{};
    NmWorld* world_{};
    float source_floor_{}, standing_hip_{};
    bool push_complete_{};
    std::array<std::optional<detail::Vec3>, 2> hand_plants_;
    std::array<float, 2> hand_load_{};
    void brace_hands(const Rig& rig, const ExitJoints& joints, float weight, std::span<float> out) noexcept;
};

} // namespace sr2::pose
