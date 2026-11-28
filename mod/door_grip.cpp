#include "door_grip.hpp"
#include "carjack_native.hpp"
#include "delirium_world.hpp"
#include "ragdoll_host.hpp"
#include "world_collision.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>

namespace sr2::door_grip {
namespace {
using native::Vec;
constexpr float departure_speed = .18f;
constexpr float release_speed = 12.f;
constexpr float reach_memory = .28f;
constexpr float reach_travel = .52f;
constexpr float render_blend = .30f;
enum class Phase { reaching, requested, attached };
struct Grip {
    carjack_native::Attempt attempt;
    Phase phase = Phase::reaching;
    int box = -1;
    float since_reach{}, wait{}, retry{}, held{}, next_sample{.25f}, speed{};
    std::optional<Vec> last_handle, previous_sample, current_sample, display_handle;
    Vec reached_handle{}, start{};
};
std::optional<Grip> grip;

float distance(Vec a, Vec b) noexcept {
    return std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

float smooth(float value) noexcept {
    const float t = std::clamp(value, 0.f, 1.f);
    return t * t * (3.f - 2.f * t);
}

void end(engine::World& world, const char* reason) noexcept {
    if (grip && grip->phase == Phase::attached) {
        const auto owner = grip->attempt.owner;
        if (auto* actor = world.actor(owner))
            nm_agent_car_door_release(actor, world.scene());
        char line[208];
        std::snprintf(line, sizeof(line), "Delirium door grip released owner=%08X vehicle=%08X held_s=%.2f reason=%s",
                      owner, grip->attempt.vehicle, grip->held, reason);
        host_log(line);
    }
    grip.reset();
}

void observe_reach(float seconds) noexcept {
    if (grip && grip->phase != Phase::reaching) return;
    if (const auto reach = carjack_native::reachable_attempt()) {
        if (!grip || grip->attempt != reach->attempt) grip.emplace(Grip{reach->attempt});
        grip->reached_handle = reach->handle;
        grip->since_reach = 0.f;
    } else if (grip) {
        // SR2 can cancel its entry animation on the exact frame the car pulls away.
        grip->since_reach += seconds;
        if (grip->since_reach > reach_memory) grip.reset();
    }
}
} // namespace

void update(engine::World& world, const WorldCollision& contacts, std::span<const native::Ragdoll> dolls,
            float seconds) noexcept {
    observe_reach(seconds);
    if (!grip) return;
    auto& g = *grip;
    const auto& a = g.attempt;
    Vec handle{};
    if (native::human_for_owner(a.owner) != a.human || !carjack_native::handle_for_driver(a, handle, g.speed) ||
        !native::finite(handle) || !std::isfinite(g.speed)) {
        end(world, "driver, handle or NPC changed");
        return;
    }
    if (g.last_handle && distance(*g.last_handle, handle) > .75f + 2.f * g.speed * std::min(seconds, .1f)) {
        end(world, "door moved discontinuously");
        return;
    }
    g.last_handle = handle;
    const auto doll = std::find_if(dolls.begin(), dolls.end(), [&](const native::Ragdoll& d) {
        return d.owner == a.owner && d.human == a.human;
    });
    auto* actor = world.actor(a.owner);
    if (doll != dolls.end() && (native::dead(*doll) || native::burning(*doll) ||
                                (actor && nm_agent_in_water(actor) == 1))) {
        end(world, "NPC incapacitated");
        return;
    }
    if (g.phase == Phase::reaching) {
        // The car can break the native approach on the same tick it starts moving.
        // Keep the last reachable grab only while that door is still close enough to catch.
        if (distance(g.reached_handle, handle) > reach_travel) { end(world, "door out of reach"); return; }
        if (g.speed < departure_speed || g.speed >= release_speed) return;
        if (doll == dolls.end()) {
            g.retry -= seconds;
            if (g.retry > 0.f) return;
            if (!carjack_native::request_ragdoll(a, 1600)) {
                g.retry = .035f;
                return;
            }
        }
        g.phase = Phase::requested;
    }
    const int box = contacts.active_box_for_vehicle(a.vehicle);
    const Vec target = native::to_sdk(handle);
    if (g.phase == Phase::requested) {
        // SR2 may create the ragdoll later in this substep; use its fitted animated pose.
        g.wait += seconds;
        if (g.wait > .4f || g.speed >= release_speed) { end(world, "takeover expired"); return; }
        if (!actor || doll == dolls.end() || box < 0) return;
        if (distance(native::hip_position(*doll), handle) > 1.85f ||
            nm_agent_task_car_door(actor, world.scene(), box, target.data()) != 0) {
            end(world, "handle outside reach");
            return;
        }
        g.box = box;
        g.start = handle;
        g.phase = Phase::attached;
        char line[280];
        std::snprintf(line, sizeof(line),
                      "Delirium door grip started owner=%08X vehicle=%08X seat=%d box=%d speed_m_s=%.2f "
                      "handle=(%.3f,%.3f,%.3f) reach_age_s=%.3f",
                      a.owner, a.vehicle, a.seat, box, g.speed, handle[0], handle[1], handle[2], g.since_reach);
        host_log(line);
    } else {
        if (!actor || doll == dolls.end() || box != g.box) { end(world, "ragdoll or vehicle removed"); return; }
        if (!native::can_hold_pose(a.human)) { end(world, "native recovery or ownership change"); return; }
        if (nm_agent_car_door_state(actor, nullptr, nullptr, nullptr) != 1) {
            end(world, "Delirium let go");
            return;
        }
        // The chassis can stop again before the SDK's first moving tick.
        // Do not leave that actor waiting indefinitely for a second departure.
        if (g.held > 6.25f) { end(world, "hold elapsed"); return; }
        if (nm_agent_car_door_target(actor, world.scene(), box, target.data()) != 0) {
            end(world, "door constraint unavailable");
            return;
        }
    }
    native::keep_knockdown_for(a.human, 1000);
    g.held += seconds;
}

bool attached(std::uint32_t owner) noexcept {
    return grip && grip->phase == Phase::attached && grip->attempt.owner == owner;
}
void interrupt(engine::World& world, std::uint32_t owner, const char* reason) noexcept {
    if (grip && grip->attempt.owner == owner) end(world, reason);
}
void reset(engine::World& world) noexcept { end(world, "world unavailable"); }

Vec render_offset(std::uint32_t owner, unsigned ticks, float interpolation) noexcept {
    if (!attached(owner) || !grip->last_handle) return {};
    auto& g = *grip;
    g.display_handle.reset();
    if (ticks) {
        g.previous_sample = g.current_sample.value_or(*g.last_handle);
        g.current_sample = g.last_handle;
    }
    if (!g.previous_sample || !g.current_sample) return {};
    Vec handle{};
    float speed{};
    if (!carjack_native::handle_for_driver(g.attempt, handle, speed)) return {};
    // The skinned character and Havok proxies interpolate completed solver poses.
    // Interpolate them relative to the moving door, which SR2 already shows at its current position.
    Vec correction{};
    for (int k = 0; k < 3; ++k)
        correction[k] = handle[k] - std::lerp((*g.previous_sample)[k], (*g.current_sample)[k], interpolation);
    if (distance(correction, {}) > .75f) return {};
    g.display_handle = handle;
    const float blend = smooth(g.held / render_blend);
    for (float& v : correction) v *= blend;
    return native::to_sdk(correction);
}

Vec publication_offset(std::uint32_t owner) noexcept {
    if (!attached(owner) || !grip->display_handle) return {};
    Vec handle{};
    float speed{};
    if (!carjack_native::handle_for_driver(grip->attempt, handle, speed)) return {};
    // The game can advance the car again before it publishes the character palette.
    // Carry the completed pose by the measured door motion for this draw only.
    auto shift = native::subtract(handle, *grip->display_handle);
    if (distance(shift, {}) > .75f) return {};
    const float blend = smooth(grip->held / render_blend);
    for (float& v : shift) v *= blend;
    return shift;
}

void align_palms(engine::World& world, std::uint32_t owner, const pose::Rig& rig, std::span<float> frames,
                 const native::Frame& left_hand, const native::Frame& right_hand) noexcept {
    if (!attached(owner) || !grip->display_handle || grip->held < .22f) return;
    std::array<Vec, 2> pins{};
    if (nm_agent_car_door_pins(world.actor(owner), world.scene(), pins[0].data(), pins[1].data()) != 1) return;
    Vec center{};
    for (int k = 0; k < 3; ++k) center[k] = .5f * (pins[0][k] + pins[1][k]);
    const native::Frame* hands[]{&left_hand, &right_hand};
    const float acquisition = smooth((grip->held - .22f) / .18f);
    for (int i = 0; i < 2; ++i) {
        const auto& hand = *hands[i];
        const float gap = distance({hand[0], hand[1], hand[2]}, pins[i]);
        if (gap >= .20f) continue;
        const auto palm = pose::palm_center(rig, frames, i == 0);
        if (!palm) continue;
        // Use the real task's distinct left/right points, carried to the rendered door.
        // Only correct the skin on a hand whose underlying physics is still gripping.
        const auto target = native::add(*grip->display_handle, native::to_sdk(native::subtract(pins[i], center)));
        const float error = distance(*palm, target);
        if (error < .001f) continue;
        const float strength = acquisition * smooth((.20f - gap) / .10f) * std::min(1.f, .14f / error);
        pose::place_palm(rig, frames, i == 0, target, strength);
    }
}

void observe_pose(std::uint32_t owner, const pose::Rig& rig, std::span<const float> frames,
                  const native::Frame& left_hand, const native::Frame& right_hand) noexcept {
    if (!attached(owner) || grip->held < grip->next_sample) return;
    grip->next_sample += 1.f;
    const auto left = pose::palm_center(rig, frames, true);
    const auto right = pose::palm_center(rig, frames, false);
    Vec handle{};
    float speed{};
    if (!left || !right || !carjack_native::handle_for_driver(grip->attempt, handle, speed)) return;
    const auto displacement = [&](const native::Frame& hand) {
        return native::subtract(native::to_sdk({hand[0], hand[1], hand[2]}), handle);
    };
    const auto lp = displacement(left_hand), rp = displacement(right_hand);
    const auto ls = native::subtract(*left, handle), rs = native::subtract(*right, handle);
    char line[520];
    std::snprintf(line, sizeof(line),
                  "Delirium door grip sample owner=%08X vehicle=%08X held_s=%.2f speed_m_s=%.2f travel_m=%.2f "
                  "handle=(%.3f,%.3f,%.3f) left_palm_m=%.3f right_palm_m=%.3f "
                  "physical_delta_L=(%.3f,%.3f,%.3f) R=(%.3f,%.3f,%.3f) skin_delta_L=(%.3f,%.3f,%.3f) R=(%.3f,%.3f,%.3f)",
                  owner, grip->attempt.vehicle, grip->held, speed, distance(handle, grip->start),
                  handle[0], handle[1], handle[2], distance(*left, handle), distance(*right, handle),
                  lp[0], lp[1], lp[2], rp[0], rp[1], rp[2], ls[0], ls[1], ls[2], rs[0], rs[1], rs[2]);
    host_log(line);
}
} // namespace sr2::door_grip
