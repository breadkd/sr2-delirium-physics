#include "recovery_pose.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace sr2::pose {
namespace {
using Quaternion = std::array<float, 4>;
constexpr double pi = std::numbers::pi_v<double>;

double dot(const Quaternion& a, const Quaternion& b) noexcept {
    double sum = 0.;
    for (unsigned i = 0; i < 4; ++i)
        sum += double(a[i]) * b[i];
    return sum;
}

bool normalize(Quaternion& value) noexcept {
    const double squared = dot(value, value);
    if (!std::isfinite(squared) || squared < 1.e-16)
        return false;
    const double inverse = 1. / std::sqrt(squared);
    for (float& component : value)
        component = static_cast<float>(component * inverse);
    return true;
}

void negate(Quaternion& value) noexcept {
    for (float& component : value)
        component = -component;
}
} // namespace

void RecoveryRotation::reset() noexcept {
    weight_ = -1.f;
    angle_ = 0.;
    has_tangent_ = false;
}

bool RecoveryRotation::interpolate(const float source[4], const float destination[4], float weight,
                                   float result[4]) noexcept {
    if (!source || !destination || !result || !std::isfinite(weight) || weight < 0.f || weight > 1.f) {
        reset();
        return false;
    }
    Quaternion a, b;
    std::copy_n(source, 4, a.begin());
    std::copy_n(destination, 4, b.begin());
    if (!normalize(a) || !normalize(b)) {
        reset();
        return false;
    }

    // SR2 captures one source orientation for the duration of a get-up. A
    // different source or a restarted weight belongs to a new interpolation.
    const double source_agreement = dot(source_, a);
    if (weight_ >= 0.f && (weight + .0001f < weight_ || std::abs(source_agreement) < .9999))
        reset();
    const bool flip_source = weight_ >= 0.f && source_agreement < 0.;
    if (flip_source)
        negate(a);
    const double source_dot = dot(a, b);
    const double adjacent_dot = dot(destination_, b);
    // At an exactly half-turn step between observations, the samples do not
    // identify which way the animation passed. Re-seed at SR2's current arc.
    if (weight_ >= 0.f && std::abs(adjacent_dot) < 1.e-6)
        reset();
    const bool flip_target = weight_ < 0.f ? source_dot < 0. : adjacent_dot < 0.;
    if (flip_target)
        negate(b);

    const double cosine = std::clamp(dot(a, b), -1., 1.);
    Quaternion pole;
    for (unsigned i = 0; i < 4; ++i)
        pole[i] = static_cast<float>(b[i] - cosine * a[i]);
    const double sine = std::sqrt(dot(pole, pole));
    double angle = std::atan2(sine, cosine);
    if (sine > 1.e-5) {
        normalize(pole);
        if (has_tangent_ && dot(tangent_, pole) < 0.) {
            negate(pole);
            angle = -angle;
        }
        tangent_ = pole;
        has_tangent_ = true;
    } else if (has_tangent_) {
        // At the antipode there is no unique interpolation plane. The
        // preceding moving target supplies it, including during a reversal.
        const double axial = dot(tangent_, a);
        for (unsigned i = 0; i < 4; ++i)
            pole[i] = static_cast<float>(tangent_[i] - axial * a[i]);
        if (!normalize(pole)) {
            reset();
            return false;
        }
        tangent_ = pole;
        angle = std::copysign(angle, angle_);
    }
    if (weight_ >= 0.f)
        angle += 2. * pi * std::round((angle_ - angle) / (2. * pi));
    weight_ = weight;
    source_ = a;
    destination_ = b;
    angle_ = angle;

    // Native SLERP chooses its destination sign relative to the frozen
    // source. Keep its exact result whenever that is the same path. Compare
    // representatives explicitly so a true 180-degree tie is deterministic.
    const bool stock_flip = ((flip_source ? -source_dot : source_dot) < 0.) != flip_source;
    if (weight == 0.f || weight == 1.f || !has_tangent_ ||
        (flip_target == stock_flip && std::abs(angle) <= pi))
        return false;

    const double c = std::cos(angle * weight), s = std::sin(angle * weight);
    Quaternion corrected;
    for (unsigned i = 0; i < 4; ++i)
        corrected[i] = static_cast<float>(c * a[i] + s * tangent_[i]);
    if (!normalize(corrected)) {
        reset();
        return false;
    }
    if (flip_source)
        negate(corrected);
    std::copy(corrected.begin(), corrected.end(), result);
    return true;
}

} // namespace sr2::pose
