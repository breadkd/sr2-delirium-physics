#include "rise_control.hpp"

#include <algorithm>
#include <cmath>

namespace sr2::engine {
namespace {

using Vec = RiseControl::Vec;
Vec add(Vec a, Vec b) {
    return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
Vec sub(Vec a, Vec b) {
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
Vec mul(Vec a, float k) {
    return {a[0] * k, a[1] * k, a[2] * k};
}
Vec cross(Vec a, Vec b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
float length(Vec a) {
    return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
}
Vec limit(Vec a, float maximum) {
    return mul(a, std::min(1.f, maximum / std::max(.0001f, length(a))));
}
Vec rotate(const float* q, Vec point, bool inverse = false) {
    Vec axis{q[0], q[1], q[2]};
    const Vec twice = mul(cross(axis, point), 2.f);
    return add(point, add(mul(twice, inverse ? -q[3] : q[3]), cross(axis, twice)));
}

constexpr int effectors[]{0, 2, 3, 5, 6, 10, 16, 20};
constexpr int support_parts[]{0, 1, 2, 3, 4, 5, 6, 9, 10, 16, 20};
constexpr float gravity = 9.81f;

bool bearing(NmAgent* actor, NmWorld* world, int part, Vec position) {
    if ((nm_agent_get_part_contact(actor, part) & 0x0c) == 0)
        return false;
    constexpr float down[]{0, 0, -1};
    Vec normal{};
    float distance{};
    position[2] += .10f;
    return nm_world_raycast(world, position.data(), down, .36f, &distance, normal.data()) == 1 &&
           normal[2] > .60f;
}

bool impulse(NmAgent* actor, NmWorld* world, int part, Vec point, Vec impulse) {
    // applyImpulse at zero equalization is precisely the given impulse. The
    // generic hit helper also starts a head-look, unwanted at each foot press.
    return nm_msg_begin(actor, "applyImpulse") == 0 && nm_msg_set_int(actor, "partIndex", part) == 0 &&
           nm_msg_set_float(actor, "equalizeAmount", 0.f) == 0 &&
           nm_msg_set_vec3(actor, "hitPoint", point.data()) == 0 &&
           nm_msg_set_vec3(actor, "impulse", impulse.data()) == 0 && nm_msg_send(actor, world) >= 0;
}

} // namespace

void RiseControl::fit(NmAgent* actor, std::span<const std::int32_t> parts, std::span<const float> bind) {
    mass = nm_agent_get_mass(actor);
    for (const int part : effectors) {
        const auto it = std::find(parts.begin(), parts.end(), part);
        if (it == parts.end())
            continue;
        auto& mark = landmarks[part];
        mark.bone = static_cast<int>(it - parts.begin());
        const auto* bone = &bind[7 * mark.bone];
        Vec center{};
        nm_agent_get_part_transform(actor, part, center.data(), nullptr);
        mark.offset = rotate(bone + 3, sub(center, {bone[0], bone[1], bone[2]}), true);
    }
}

void RiseControl::clear() {
    frames.clear();
    steps = unsteady_steps = 0;
    support_weight = 0.f;
    contact_driven = false;
    hand_load = {};
    incoming = false;
    target_offset = {};
}

void RiseControl::target(std::span<const float> pose) {
    frames.assign(pose.begin(), pose.end());
    for (std::size_t i = 0; i < frames.size(); i += 7) {
        for (int j = 0; j < 3; ++j)
            frames[i + j] += target_offset[j];
    }
    incoming = false;
    for (const int part : effectors) {
        auto& mark = landmarks[part];
        if (mark.bone < 0)
            continue;
        const auto* bone = &frames[7 * mark.bone];
        mark.goal = add({bone[0], bone[1], bone[2]}, rotate(bone + 3, mark.offset));
    }
}

void RiseControl::place_retry(Vec hip, float floor) {
    if (frames.empty())
        return;
    support_weight = 0.f;
    const Vec& old = landmarks[0].goal;
    const Vec delta{hip[0] - old[0], hip[1] - old[1],
                    floor + .065f - std::min(landmarks[3].goal[2], landmarks[6].goal[2])};
    target_offset = add(target_offset, delta);
    for (std::size_t i = 0; i < frames.size(); i += 7) {
        for (int j = 0; j < 3; ++j)
            frames[i + j] += delta[j];
    }
    for (const int k : effectors)
        landmarks[k].goal = add(landmarks[k].goal, delta);
}

bool RiseControl::drive(NmAgent* actor, NmRig* rig, NmWorld* world, bool stable) {
    if (frames.empty())
        return true;
    std::array<Vec, 21> position{}, velocity{}, pushes{};
    std::array<bool, 21> touches{};
    std::array<float, 21> load{};
    for (const int part : support_parts) {
        if (nm_agent_get_part_transform(actor, part, position[part].data(), nullptr) < 0)
            return false;
        touches[part] = bearing(actor, world, part, position[part]);
    }
    float total = 0.f;
    for (const int part : {3, 6, 2, 5, 16, 20}) {
        if (!touches[part])
            continue;
        const bool hand = part == 16 || part == 20;
        load[part] = (part == 3 || part == 6) ? 1.f : hand ? .4f : .55f;
        if (contact_driven && hand) {
            // The lowered hand in the GTA take is the arm the chest presses
            // through. Gradually offload it when its target leaves the floor.
            load[part] += 1.45f * hand_load[part == 16 ? 0 : 1];
        }
        total += load[part];
    }
    // Build load over several physics steps as a palm, shin or foot finds
    // purchase. A fleeting contact should not immediately lift the pelvis.
    support_weight = std::clamp(support_weight + (total > 0.f ? 1.f / 15.f : -1.f / 8.f), 0.f, 1.f);
    // A flat or side-lying person first rolls/pushes off the contacted trunk
    // and thighs. Prefer hands, knees and feet as soon as they bear weight.
    if (total == 0.f) {
        for (const int part : {0, 1, 4, 9, 10}) {
            if (!touches[part])
                continue;
            load[part] = 1.f;
            total += 1.f;
        }
    }
    if (total == 0.f) {
        incoming = false;
        return nm_rig_incoming(rig, actor, nullptr) == 0;
    }
    if (!incoming) {
        if (nm_rig_incoming(rig, actor, frames.data()) < 0)
            return false;
        incoming = true;
    }
    ++steps;
    if (stable)
        return true;
    for (const int part : effectors) {
        if (nm_agent_get_part_velocity(actor, part, velocity[part].data(), nullptr) < 0)
            return false;
    }
    // The trunk presses on the actual supporting shapes. The equal reaction
    // travels through the contact solver, including friction on ramps/steps.
    const float progress = std::min(1.f, steps / 18.f);
    const float buildup = progress * progress * (3.f - 2.f * progress);
    for (const int part : {0, 10}) {
        if (landmarks[part].bone < 0)
            continue;
        const float share = part == 10 ? .40f : .30f;
        const Vec error = sub(landmarks[part].goal, position[part]);
        Vec effort = mul(sub(mul(error, 125.f), mul(velocity[part], 13.f)), share);
        effort[2] += 3.f * share;
        if (part == 0 && effort[2] > 0.f) {
            // Someone lying flat can have both heels touching without being
            // ready to stand. Let the shoulders roll or press off first.
            const float chest_lead = std::clamp((position[10][2] - position[0][2]) / .24f, 0.f, 1.f);
            const float transfer = touches[0] || touches[9] || touches[10] ? chest_lead : 1.f;
            effort[2] *= std::lerp(.32f, 1.f, support_weight * transfer);
        }
        effort = limit(effort, gravity * (part == 10 ? .82f : .70f) * buildup);
        pushes[part] = add(pushes[part], effort);
        for (const int contact : support_parts) {
            if (load[contact] > 0.f)
                pushes[contact] = sub(pushes[contact], mul(effort, load[contact] / total));
        }
    }
    // Bring each unplanted hand, knee and foot into the pose relative to its
    // own trunk. These pairs add no net linear impulse to the character.
    for (const int part : {2, 3, 5, 6, 16, 20}) {
        const bool hand = part == 16 || part == 20;
        const int root = hand ? 10 : 0;
        if (landmarks[part].bone < 0 || landmarks[root].bone < 0)
            continue;
        const Vec error =
            sub(sub(landmarks[part].goal, landmarks[root].goal), sub(position[part], position[root]));
        const Vec speed = sub(velocity[part], velocity[root]);
        const float max_effort = gravity * (hand ? .12f : .25f) * buildup;
        Vec effort = limit(mul(sub(mul(error, 85.f), mul(speed, 9.f)), hand ? .05f : .12f), max_effort);
        if (touches[part]) {
            // A planted palm, knee or foot carries weight while the trunk
            // moves over it. Release it progressively when the clip lifts it.
            const float lift = landmarks[part].goal[2] - position[part][2];
            const float planted = support_weight * std::clamp(1.f - lift / .12f, 0.f, 1.f);
            const Vec resist = limit({-velocity[part][0] * 6.f, -velocity[part][1] * 6.f, 0.f}, max_effort);
            for (int axis = 0; axis < 2; ++axis)
                effort[axis] = std::lerp(effort[axis], resist[axis], planted);
            effort = limit(effort, max_effort);
        }
        if (hand && contact_driven) {
            // A supporting arm presses down and back against its planted
            // palm. The opposite force acts on the chest through the shoulder.
            const float load_fraction = hand_load[part == 16 ? 0 : 1];
            Vec press = sub(mul(sub(landmarks[part].goal, position[part]), 24.f), mul(velocity[part], 2.2f));
            press[2] -= .13f * gravity;
            press = limit(press, gravity * .26f * buildup);
            for (int axis=0; axis<3; ++axis) effort[axis]=std::lerp(effort[axis],press[axis],load_fraction);
        }
        pushes[part] = add(pushes[part], effort);
        pushes[root] = sub(pushes[root], effort);
    }
    for (const int part : support_parts) {
        if (length(pushes[part]) > .001f &&
            !impulse(actor, world, part, position[part], mul(pushes[part], mass / 60.f)))
            return false;
    }
    return true;
}

} // namespace sr2::engine
