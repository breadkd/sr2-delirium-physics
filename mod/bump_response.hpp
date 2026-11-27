#pragma once

#include "delirium_physics.h"
#include "../host/player_contact.hpp"

namespace sr2::bump_response {

// Supply the first standing contact once, after the NPC's incoming motion is
// fitted. Both vectors are SDK world-space. The normal points into the NPC and
// closing_mps already includes both characters' motion along that normal. The
// returned impulse and its optional shared-body component are in newton-seconds.
inline float apply(NmAgent* actor, const std::array<float, 3>& contact,
                   const std::array<float, 3>& direction, float closing_mps,
                   int* hit_part = nullptr, float* body_impulse = nullptr) noexcept {
    using namespace player_contact;
    if (hit_part) *hit_part = -1;
    if (body_impulse) *body_impulse = 0.f;
    if (!actor || !finite(contact) || !finite(direction) || !std::isfinite(closing_mps) ||
        closing_mps <= 0.f || nm_agent_get_mode(actor) != NM_MODE_LEAD || nm_agent_is_dead(actor) != 0)
        return 0.f;

    const Vec normal = normalize(direction);
    if (normal == Vec{}) return 0.f;
    int part = nm_agent_nearest_part(actor, contact.data());
    Vec center{}, point = contact;
    if (part < 0 || nm_agent_get_part_transform(actor, part, center.data(), nullptr) < 0 ||
        !finite(center))
        return 0.f;

    // SR2 reports the standing controller's surface. When its contact is
    // distant from the nearest part's centre, follow the native inward
    // normal through at most one controller radius to the first fitted limb.
    if (length(sub(point, center)) > .45f) {
        constexpr float controller_radius = .425f;
        const Vec end = add(contact, mul(normal, controller_radius));
        part = nm_agent_raycast(actor, contact.data(), end.data(), point.data(), nullptr);
        if (part < 0 || !finite(point) || nm_agent_get_part_transform(actor, part, center.data(), nullptr) < 0 ||
            !finite(center))
            return 0.f;
    }

    Vec inertia{};
    float mass{};
    if (nm_agent_get_part_body(actor, part, &mass, inertia.data(), nullptr) < 1 ||
        !finite(inertia) || !std::isfinite(mass) || mass <= 0.f)
        return 0.f;
    Vec lever = sub(point, center);
    const float distance = length(lever);
    if (distance > .28f) lever = mul(lever, .28f / distance);

    // Keep the actual struck limb's point impulse and angular response bounded.
    const float min_inertia = std::min({inertia[0], inertia[1], inertia[2]});
    if (min_inertia <= 0.f) return 0.f;
    const Vec moment = cross(lever, normal);
    const float inverse_mass = 1.f / mass + dot(moment, moment) / min_inertia;
    const float local = std::min(30.f, closing_mps / inverse_mass);
    if (!(local > 0.f)) return 0.f;

    // SR2's standing player is kinematic. Approximate the mass behind the
    // body check with a peer's fitted pelvis and trunk. Its swinging limbs
    // and planted feet do not arrive as a single rigid mass. For an inelastic
    // collision, impulse is reduced mass times the measured normal speed.
    const float recipient_mass = nm_agent_get_mass(actor);
    if (!std::isfinite(recipient_mass) || recipient_mass <= 0.f) return 0.f;
    float incoming_mass = 0.f;
    for (int trunk_part : {0, 7, 8, 9, 10}) {
        float part_mass{};
        if (nm_agent_get_part_body(actor, trunk_part, &part_mass, nullptr, nullptr) < 1 ||
            !std::isfinite(part_mass) || part_mass <= 0.f)
            return 0.f;
        incoming_mass += part_mass;
    }
    const Vec planar{normal[0], normal[1], 0.f};
    const float horizontal = length(planar);
    const float reduced_mass = recipient_mass * (incoming_mass / (incoming_mass + recipient_mass));
    const float target = std::min(reduced_mass * closing_mps * horizontal, recipient_mass * 2.8f);
    const float shared = std::max(0.f, target - local * horizontal);

    point = add(center, lever);
    const Vec impulse = mul(normal, local);
    if (nm_agent_apply_impulse(actor, part, point.data(), impulse.data()) != 0) return 0.f;
    if (hit_part) *hit_part = part;
    if (shared > 0.f) {
        // kick adds this same velocity to each rigid part, transferring m*dv
        // per part at its centre. The local impulse above is already counted.
        const Vec delta = mul(planar, shared / (recipient_mass * horizontal));
        if (nm_agent_add_velocity(actor, delta.data()) != 0) return local;
    }
    if (body_impulse) *body_impulse = shared;
    return local + shared;
}

// The owner ends this lean after the returned number of 60 Hz ticks, or as
// soon as a competing reaction takes over.
inline unsigned begin_lean(NmAgent* actor, const NmWorld* scene, const std::array<float, 3>& direction,
                           float closing_mps) noexcept {
    using namespace player_contact;
    if (!actor || !scene || !finite(direction) || !std::isfinite(closing_mps) ||
        nm_agent_is_dead(actor) != 0 || nm_agent_is_balancing(actor) != 1)
        return 0;

    Vec horizontal = normalize(direction);
    horizontal[2] = 0.f;
    // The Playroom's running bump starts at 2.5 m/s. Use actual closing
    // speed here so a fast glancing pass receives only its measured push.
    const float closing = closing_mps * length(horizontal);
    if (closing < 2.5f) return 0;
    const float strength = std::clamp((closing - 2.5f) / 5.5f, 0.f, 1.f);
    const float amount = .12f + .15f * strength;
    const unsigned ticks = 5u + static_cast<unsigned>(std::lround(6.f * strength));
    horizontal = normalize(horizontal);
    if (nm_msg_begin(actor, "leanInDirection") != 0) return 0;
    if (nm_msg_set_bool(actor, "start", 1) != 0 || nm_msg_set_bool(actor, "applyAsForce", 1) != 0 ||
        nm_msg_set_float(actor, "leanAmount", amount) != 0 ||
        nm_msg_set_vec3(actor, "dir", horizontal.data()) != 0) {
        nm_msg_cancel(actor);
        return 0;
    }
    return nm_msg_send(actor, scene) >= 0 ? ticks : 0u;
}

inline void end_lean(NmAgent* actor, const NmWorld* scene) noexcept {
    if (actor && scene) nm_msg_send_text(actor, scene, "leanInDirection start=false leanAmount=0");
}

} // namespace sr2::bump_response
