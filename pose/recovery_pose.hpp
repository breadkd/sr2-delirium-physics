#pragma once

#include <array>

namespace sr2::pose {

// One native asset bone, for one character's current get-up. Call after SR2's
// original quaternion interpolation. The inputs are its original xyzw controls.
// The host owns the character, rig, clip and bone identity.
class RecoveryRotation {
  public:
    void reset() noexcept;

    // Returns true only when a continuous destination branch requires a
    // different rotation. Otherwise the original result is left untouched.
    bool interpolate(const float source[4], const float destination[4], float weight,
                     float result[4]) noexcept;

  private:
    std::array<float, 4> source_{}, destination_{}, tangent_{};
    float weight_ = -1.f;
    double angle_ = 0.;
    bool has_tangent_ = false;
};

} // namespace sr2::pose
