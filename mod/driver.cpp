#include "driver.hpp"
#include "armed_response.hpp"
#include "bump_native.hpp"
#include "bump_response.hpp"
#include "door_grip.hpp"
#include "hit_events.hpp"
#include "impact_context.hpp"
#include "ragdoll_button.hpp"
#include "native_ragdoll.hpp"
#include "ragdoll_host.hpp"
#include "recovery_blend.hpp"
#include "standing_handoff.hpp"
#include "supported_stance.hpp"
#include "world_collision.hpp"
#include "vehicle_contacts.hpp"
#include "render_pose.hpp"
#include "delirium_world.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <numeric>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <variant>

namespace sr2 {
namespace {
using namespace native;
namespace fs = std::filesystem;

struct Proxy {
    Transform offset{};
    Vec local_com{}, linear{}, angular{};
    int part{-1};
    unsigned original_motion{};
};
struct PoseSample {
    std::array<Frame, 21> parts{};
    std::vector<float> local_pose;
};
struct WoundMark {
    int bone{-1}, midpoint{-1};
    Vec offset{}, normal{};
};
struct SurfacePoint {
    Vec at{}, normal{};
};
struct WoundReach {
    int hand{-1};
    Vec offset{};
};
enum class RisePhase { none, awaiting_clip, lifting, interrupted };
struct Slot {
    Ragdoll instance{};
    std::array<Proxy, 11> proxies{};
    Vec previous_pelvis{};
    int pelvis_body{-1};
    bool controlled{}, dead{}, in_water{}, high_fall{}, on_fire{};
    bool skip_initial_player_contact{};
    std::optional<unsigned> bump_lean_ticks;
    unsigned floor_corrections{};
    bool reported_chassis{}, reported_wheel_ray{}, reported_wheel_cast{};
    unsigned steps{}, rendered{}, wound_ticks{};
    float retry_after{};
    float contact_log_delay{};
    float reported_velocity_change{};
    float water_level = std::numeric_limits<float>::quiet_NaN();
    std::string last_error;
    pose::Rig rig;
    PoseSample previous, current;
    unsigned sample_ticks{1};
    std::vector<float> local_pose, world_pose, wound_frames;
    std::vector<float> displayed_pose;
    Vec displayed_offset{};
    float seconds_since_draw{};
    RisePhase rise = RisePhase::none;
    bool entered_getup{}, clip_completed{};
    unsigned rise_targets{};
    float rise_seconds{}, reaction_seconds{}, stance_started = -1.f;
    std::vector<float> rise_clip, standing_clip, supported_goal;
    std::array<int, 3> rise_landmarks{-1, -1, -1};
    WoundMark wound_mark;
    WoundReach wound_reach;
    armed_response::Response armed;
};
constexpr std::array<int, 21> source_part{0,  1,  2,  2,  4,  5,  5,  9,  9,  9, 9,
                                          12, 12, 14, 14, 15, 15, 18, 18, 19, 19};

std::array<Slot, 12> slots;
std::unique_ptr<engine::World> solver;
WorldCollision contacts;
HMODULE game_image;
bool stopped;
std::atomic_bool armed_world_ready{};
bool dumped_first_step;

struct RagdollButton {
    int key{VK_F10};
    RagdollKeyState state;
    ULONGLONG last_poll{};
    std::uint32_t owner{};
    float pending_seconds{};
} ragdoll_button;

using Hit = std::variant<hit_events::Gunshot, impact_context::Event, bump_native::Contact>;
struct PendingHits {
    Object human{};
    std::vector<Hit> hits;
    std::optional<std::uint64_t> admitted_by;
    bool native_started{};
    bool requested{};
    float elapsed{};
};
std::map<std::uint32_t, PendingHits> hits_by_owner;

// A shin can be out of reach until the hips and knees have folded.
constexpr int leg_wound_ms = 4300;
constexpr int upper_wound_ms = 2300;
constexpr float high_fall_vertical_speed = -6.f;

void note(const char* event, const Slot& slot, const char* detail = "") noexcept {
    char line[512];
    std::snprintf(line, sizeof(line), "%s owner=%08X ticks=%u %s", event, slot.instance.owner, slot.steps,
                  detail);
    host_log(line);
}

void end_bump_lean(Slot& slot) noexcept {
    if (!slot.bump_lean_ticks) return;
    bump_response::end_lean(solver->actor(slot.instance.owner), solver->scene());
    slot.bump_lean_ticks.reset();
}

void report_vehicle_contact(Slot& slot) noexcept {
    vehicle_contacts::Report r{};
    if (!vehicle_contacts::take_report(slot.instance.owner, r))
        return;
    if ((!r.chassis || slot.reported_chassis) && (!r.wheel_rays || slot.reported_wheel_ray) &&
        (!r.wheel_casts || slot.reported_wheel_cast))
        return;
    slot.reported_chassis |= r.chassis != 0;
    slot.reported_wheel_ray |= r.wheel_rays != 0;
    slot.reported_wheel_cast |= r.wheel_casts != 0;
    char detail[140];
    std::snprintf(detail, sizeof(detail), "vehicle=%08X chassis=%u wheel_rays=%u wheel_casts=%u chassis_speed_m_s=%.3f",
                  r.vehicle, r.chassis, r.wheel_rays, r.wheel_casts, r.chassis_speed_mps);
    note("Delirium vehicle contact", slot, detail);
}

void forget(Slot& slot, bool restore) noexcept {
    if (slot.controlled) {
        armed_response::stop(slot.armed, *solver);
        door_grip::interrupt(*solver, slot.instance.owner, "ragdoll released");
        hit_events::detach(slot.instance);
        report_vehicle_contact(slot);
        // A released/reused slot already belongs to the game. Its old pointers
        // may have been freed. Only restore motion on a still-matching instance.
        if (restore) {
            for (std::size_t i = 0; i < slot.proxies.size(); ++i) {
                auto b = slot.instance.bodies[i];
                if (motion_type(b) == 6)
                    set_motion_type(b, slot.proxies[i].original_motion);
            }
        }
        solver->stop(slot.instance.owner);
        note(restore ? "Returned physics to SR2" : "SR2 released ragdoll", slot);
    }
    slot = {};
}

Slot* living_physics_npc(Object human) noexcept {
    if (stopped || !solver || !native::npc(human))
        return nullptr;
    for (unsigned i = 0; i < slots.size(); ++i) {
        auto& slot = slots[i];
        if (slot.controlled && slot.instance.human == human && !slot.dead &&
            same_instance(active_slot(i), slot.instance) && !native::dead(slot.instance))
            return &slot;
    }
    return nullptr;
}

void report_rise(const char* event, const Slot& slot, const engine::RiseState& state) noexcept {
    char detail[230];
    std::snprintf(detail, sizeof(detail),
                  "time_s=%.2f targets=%u hip_m=%.3f head_m=%.3f feet_m=%.3f/%.3f torso_up=%.3f speed_m_s=%.3f supported=%d ready=%d clip_done=%d standing_goal=%d",
                  slot.rise_seconds, slot.rise_targets, state.hip_height, state.head_height,
                  state.foot_height[0], state.foot_height[1], state.torso_up, state.speed,
                  int(state.supported), int(state.ready), int(slot.clip_completed), int(slot.stance_started >= 0.f));
    note(event, slot, detail);
}

void interrupt_rise(Slot& slot, const char* reason) {
    if (slot.rise == RisePhase::none)
        return;
    solver->cancel_rise(slot.instance.owner);
    slot.rise = native::getting_up(slot.instance.human) ? RisePhase::interrupted : RisePhase::none;
    slot.reaction_seconds = 0.f;
    slot.stance_started = -1.f;
    note("Delirium physical get-up interrupted", slot, reason);
}
void stop_driver(const char* reason) noexcept {
    stopped = true;
    armed_world_ready.store(false, std::memory_order_relaxed);
    host_log(reason);
    armed_native::clear();
    standing_handoff::clear();
    for (unsigned i = 0; i < slots.size(); ++i) {
        recovery_blend::forget(i);
        forget(slots[i], same_instance(active_slot(i), slots[i].instance));
    }
}

void retry_actor(Slot& slot, const Ragdoll& current, const char* reason) {
    note("Delirium actor suspended", slot, reason);
    forget(slot, same_instance(current, slot.instance));
    slot.instance = current;
    slot.last_error = reason;
    slot.retry_after = 0.25f;
}
Frame part_frame(NmAgent* actor, int part) {
    Frame f{};
    if (nm_agent_get_part_transform(actor, part, f.data(), f.data() + 3) < 0)
        throw std::runtime_error("Delirium did not return the part transform");
    return f;
}
Vec point(const Transform& t) { return {t.axis[3][0], t.axis[3][1], t.axis[3][2]}; }
Vec apply_axes(const Transform& t, Vec local, Vec result = {}) {
    for (int j = 0; j < 3; ++j)
        for (int i = 0; i < 3; ++i)
            result[i] += t.axis[j][i] * local[j];
    return result;
}
Vec point_in_world(const Transform& t, Vec local) { return apply_axes(t, local, point(t)); }

void set_part_velocity(NmAgent* actor, int part, const Frame& frame, Vec velocity, Vec spin) {
    if (!finite(velocity) || !finite(spin) ||
        nm_agent_set_part_state(actor, part, frame.data(), frame.data() + 3, velocity.data(), spin.data()) < 0)
        throw std::runtime_error("Delirium rejected the incoming body velocity");
}

void sample_pose(Slot& slot, NmAgent* actor, bool check_floor);

void poll_ragdoll_button(float seconds) noexcept {
    if (ragdoll_button.owner) {
        ragdoll_button.pending_seconds -= seconds;
        if (ragdoll_button.pending_seconds <= 0.f)
            ragdoll_button.owner = 0;
    }
    if (!ragdoll_button.key)
        return;
    DWORD foreground_process{};
    GetWindowThreadProcessId(GetForegroundWindow(), &foreground_process);
    const bool focused = foreground_process == GetCurrentProcessId();
    const auto now = GetTickCount64();
    // During menus and loads the physics clock can stop. Discard keys left
    // over from that interval just as we do on a window focus change.
    if (now - ragdoll_button.last_poll > 500)
        ragdoll_button.state.pressed(false, 0);
    ragdoll_button.last_poll = now;
    const auto sample = focused ? static_cast<std::uint16_t>(GetAsyncKeyState(ragdoll_button.key)) : 0u;
    if (ragdoll_button.state.pressed(focused, static_cast<std::uint16_t>(sample))) {
        const auto owner = native::request_player_ragdoll();
        if (owner) {
            ragdoll_button.owner = owner;
            ragdoll_button.pending_seconds = 0.5f;
            host_log("Player ragdoll button pressed.");
        }
    }
}

bool take(Slot& slot, std::string& error) {
    const auto& doll = slot.instance;
    auto rig = bind_rig(doll);
    std::vector<float> frames(7 * rig.names.size());
    if (!sample_skeleton(doll, rig, frames)) {
        error = "The animated bone pose could not be sampled";
        return false;
    }
    std::array<int, 21> shape_for_part;
    hit_events::BodyMap hit_bodies{};
    shape_for_part.fill(-1);
    for (int i = 0; i < 11; ++i) {
        int part = pose::proxy_part(rig, start_bone(doll, i));
        const auto motion = motion_type(doll.bodies[i]);
        if (part < 0 || part >= 21 || shape_for_part[part] != -1 || motion == 0 || motion >= 6) {
            error = "Unrecognized native ragdoll body layout or motion type";
            return false;
        }
        slot.proxies[i].part = part;
        slot.proxies[i].original_motion = motion;
        hit_bodies[i] = hit_events::capture(doll.bodies[i], part);
        shape_for_part[part] = i;
    }
    for (int part : source_part)
        if (shape_for_part[part] < 0) {
            error = "A required collision body is absent from the native rig";
            return false;
        }
    slot.pelvis_body = shape_for_part[0];
    slot.previous_pelvis = point(body_transform(doll.bodies[slot.pelvis_body]));
    slot.dead = native::dead(doll);
    auto reaction = engine::Reaction::catch_fall;
    if (slot.dead) {
        reaction = engine::Reaction::dead;
    } else {
        // Start the Playroom's balancing task when a standing character loses control.
        // The same test applies to F10. A prone or airborne character braces for a fall.
        const auto head = std::find(rig.parts.begin(), rig.parts.end(), 12);
        const float* hip = frames.data() + 7 * rig.hips;
        constexpr Vec down{0.f, 0.f, -1.f};
        float floor_distance = 0.f;
        if (head != rig.parts.end() && frames[7 * (head - rig.parts.begin()) + 2] - hip[2] > 0.35f &&
            nm_world_raycast(solver->scene(), hip, down.data(), 1.55f, &floor_distance, nullptr) == 1)
            reaction = engine::Reaction::balance;
    }
    if (!solver->start(doll.owner, {rig.parents, rig.parts, rig.bind_frames}, frames, {}, 0.0f, reaction,
                       error))
        return false;
    auto* actor = solver->actor(doll.owner);
    try {
        slot.rig = std::move(rig);
        slot.local_pose.resize(4 * slot.rig.names.size() + 3);
        slot.world_pose.resize(7 * slot.rig.names.size());
        if (!slot.dead && native::npc(doll.human)) {
            slot.displayed_pose.resize(slot.world_pose.size());
            slot.rise_clip.resize(frames.size());
            const int parts[]{12, 3, 6}; // head and both feet
            for (unsigned i = 0; i < slot.rise_landmarks.size(); ++i) {
                const auto at = std::find(slot.rig.parts.begin(), slot.rig.parts.end(), parts[i]);
                if (at != slot.rig.parts.end())
                    slot.rise_landmarks[i] = static_cast<int>(at - slot.rig.parts.begin());
            }
        }
        slot.current.local_pose.resize(slot.local_pose.size());
        if (nm_agent_get_mode(actor) != NM_MODE_LEAD)
            throw std::runtime_error("Delirium did not enter LEAD mode");
        for (int i = 0; i < 11; ++i) {
            auto& proxy = slot.proxies[i];
            const auto b = doll.bodies[i];
            const auto body = body_transform(b);
            proxy.offset = relative_to(native_transform(part_frame(actor, proxy.part)), body);
            auto com = body;
            const auto pos = center_of_mass(b);
            std::copy(pos.begin(), pos.end(), com.axis[3]);
            proxy.local_com = point(relative_to(body, com));
            proxy.linear = linear_velocity(b);
            proxy.angular = angular_velocity(b);
        }
        // Preserve gameplay impulses delivered between native ragdoll creation
        // and the first physics step, including each limb's angular velocity.
        for (int part = 0; part < 21; ++part) {
            const int i = shape_for_part[source_part[part]];
            auto f = part_frame(actor, part);
            Vec speed = to_sdk(slot.proxies[i].linear), spin = to_sdk_spin(slot.proxies[i].angular);
            const Vec centre = to_sdk(center_of_mass(doll.bodies[i]));
            const Vec delta = subtract({f[0], f[1], f[2]}, centre);
            set_part_velocity(actor, part, f, add(speed, cross(spin, delta)), spin);
        }
        // Changing motion type can refresh existing Havok contacts immediately.
        // Publish ownership first. The vehicle filter additionally requires type 6.
        hit_events::attach(doll, hit_bodies);
        for (auto body : doll.bodies) {
            if (!set_motion_type(body, 6))
                throw std::runtime_error("Havok declined keyframed ownership");
        }
        for (int i = 0; i < 11; ++i) {
            slot.proxies[i].linear = linear_velocity(doll.bodies[i]);
            slot.proxies[i].angular = angular_velocity(doll.bodies[i]);
        }
        sample_pose(slot, actor, false);
        slot.previous = slot.current;
    } catch (...) {
        hit_events::detach(doll);
        for (std::size_t i = 0; i < slot.proxies.size(); ++i) {
            auto body = doll.bodies[i];
            if (motion_type(body) == 6)
                set_motion_type(body, slot.proxies[i].original_motion);
        }
        solver->stop(doll.owner);
        throw;
    }
    slot.controlled = true;
    if (doll.owner == ragdoll_button.owner) {
        ragdoll_button.owner = 0;
        note("Player ragdoll button activated", slot);
    }
    const char* task = slot.dead                               ? "LEAD proxies=11 dead"
                       : reaction == engine::Reaction::balance ? "LEAD proxies=11 alive task=balance"
                                                               : "LEAD proxies=11 alive task=catchFall";
    note("Delirium takeover", slot, task);
    return true;
}

void read_game_impulses(Slot& slot) {
    auto* actor = solver->actor(slot.instance.owner);
    const bool now_dead = slot.dead || native::dead(slot.instance);
    const float health = now_dead ? 0.f : 100.f + 100.f * health_fraction(slot.instance);
    const auto hits = hit_events::apply(slot.instance, actor);
    if (hits.linear || hits.point || hits.errors) {
        char detail[145];
        std::snprintf(detail, sizeof(detail), "linear=%u point=%u skipped=%u errors=%u impulse_Ns=%.3f part=%d",
                      hits.linear, hits.point, hits.skipped, hits.errors, hits.impulse, hits.first_part);
        note("Delirium received SR2 body impulses", slot, detail);
    }
    float largest_change = 0.f;
    int changed_bodies = 0;
    // SR2's recovery code clears every linear and angular velocity at once.
    // That is a reset of its proxies. Replaying those zeros as counter-impulses
    // cancels the entire Delirium body's motion during a fall.
    bool all_zero = true;
    std::array<Vec, 11> velocities, spins;
    for (int i = 0; i < 11; ++i) {
        const auto body = slot.instance.bodies[i];
        if (motion_type(body) != 6)
            throw std::runtime_error("SR2 changed a controlled body's motion type");
        velocities[i] = linear_velocity(body);
        spins[i] = angular_velocity(body);
        if (!finite(velocities[i]) || !finite(spins[i]))
            throw std::runtime_error("SR2 supplied an invalid limb velocity");
        all_zero &= velocities[i] == Vec{} && spins[i] == Vec{};
    }
    for (int i = 0; !all_zero && i < 11; ++i) {
        const auto& proxy = slot.proxies[i];
        const auto v = to_sdk(subtract(velocities[i], proxy.linear));
        const auto w = to_sdk_spin(subtract(spins[i], proxy.angular));
        auto changed = [](Vec value) {
            return std::any_of(value.begin(), value.end(), [](float x) { return std::abs(x) > 0.0001f; });
        };
        if (!changed(v) && !changed(w))
            continue;
        const Vec native_center = to_sdk(center_of_mass(slot.instance.bodies[i]));
        // SR2's single hand/forearm or spine proxy can represent several SDK
        // parts. Carry the native change at its center of mass to each part.
        for (int part = 0; part < static_cast<int>(source_part.size()); ++part) {
            if (source_part[part] != proxy.part)
                continue;
            const auto f = part_frame(actor, part);
            const auto offset = subtract({f[0], f[1], f[2]}, native_center);
            Vec current{}, spin{};
            if (nm_agent_get_part_velocity(actor, part, current.data(), spin.data()) < 0)
                throw std::runtime_error("Could not read solver velocity");
            set_part_velocity(actor, part, f, add(current, add(v, cross(w, offset))), add(spin, w));
        }
        largest_change = std::max(largest_change, std::hypot(v[0], v[1], v[2]));
        ++changed_bodies;
    }
    if (largest_change > std::max(0.25f, 2.f * slot.reported_velocity_change)) {
        slot.reported_velocity_change = largest_change;
        char detail[90];
        std::snprintf(detail, sizeof(detail), "bodies=%d largest_velocity_change_m_s=%.3f", changed_bodies,
                      largest_change);
        note("Relayed SR2 limb velocities to Delirium", slot, detail);
    }
    const bool burning_now = !now_dead && native::burning(slot.instance);
    if (now_dead || burning_now) end_bump_lean(slot);
    if (burning_now && !slot.on_fire) {
        interrupt_rise(slot, "fire");
        door_grip::interrupt(*solver, slot.instance.owner, "fire");
        if (nm_agent_task_on_fire(actor, solver->scene(), health) < 0)
            throw std::runtime_error("Delirium rejected the fire reaction");
        nm_agent_hold_wound(actor, nullptr, 0, nullptr, nullptr, 0.f);
        note("Delirium fire reaction", slot);
    } else if (slot.on_fire) {
        nm_agent_set_on_fire(actor, burning_now, health);
    }
    slot.on_fire = burning_now;
    if (!slot.dead && now_dead) {
        interrupt_rise(slot, "death");
        door_grip::interrupt(*solver, slot.instance.owner, "death");
        std::string error;
        if (!solver->react(slot.instance.owner, engine::Reaction::dead, error))
            throw std::runtime_error(error);
        slot.dead = true;
        note("Delirium death reaction", slot);
    }
}

WoundMark mark_for(const pose::Rig& rig, const hit_events::Gunshot& shot) {
    if (shot.bone < 0 || shot.bone >= 21) return {};
    const auto index = [&](int part) {
        const auto bone = std::find(rig.parts.begin(), rig.parts.end(), part);
        return bone == rig.parts.end() ? -1 : static_cast<int>(bone - rig.parts.begin());
    };
    // The shot reader locates virtual spine part 8 between Spine and Spine1,
    // using Spine's axes. The other marks attach directly to a named bone.
    return {index(shot.bone == 8 ? 7 : shot.bone), shot.bone == 8 ? index(9) : -1,
            shot.bone_local, shot.normal_local};
}

bool sample_current_frames(Slot& slot, std::span<float> frames) {
    std::string error;
    const int hip = solver->pose(slot.instance.owner, slot.local_pose, error);
    return hip >= 0 && pose::world_frames(slot.rig, slot.local_pose.data(), slot.local_pose.size(), hip,
                                         frames.data(), frames.size());
}

std::array<std::optional<Vec>, 2> fitted_palms(const pose::Rig& rig, std::span<const float> frames) {
    // SR2 skins the arms at their original bone lengths. Give the solver the
    // actual palms from the same completed physics pose as its two hand bodies.
    auto left = pose::palm_center(rig, frames, true);
    auto right = pose::palm_center(rig, frames, false);
    if (left) *left = to_sdk(*left);
    if (right) *right = to_sdk(*right);
    return {left, right};
}

void update_fitted_palms(NmAgent* actor, const pose::Rig& rig, std::span<const float> frames) {
    const auto [left, right] = fitted_palms(rig, frames);
    nm_agent_set_wound_palms(actor, left ? left->data() : nullptr, right ? right->data() : nullptr);
}

std::optional<SurfacePoint> wound_surface(const WoundMark& mark, std::span<const float> frames) {
    const int count = static_cast<int>(frames.size() / 7);
    if (mark.bone < 0 || mark.bone >= count || mark.midpoint >= count) return std::nullopt;
    Frame sdk_frame;
    pose::change_frame_basis(frames.data() + 7 * mark.bone, sdk_frame.data());
    auto transform = native_transform(sdk_frame);
    if (mark.midpoint >= 0) {
        const auto* other = frames.data() + 7 * mark.midpoint;
        for (int axis = 0; axis < 3; ++axis)
            transform.axis[3][axis] = std::lerp(transform.axis[3][axis], other[axis], .5f);
    }
    return SurfacePoint{to_sdk(point_in_world(transform, mark.offset)),
                        to_sdk(apply_axes(transform, mark.normal))};
}

std::optional<SurfacePoint> sample_wound_pose(Slot& slot, NmAgent* actor) {
    slot.wound_frames.resize(slot.world_pose.size());
    if (!sample_current_frames(slot, slot.wound_frames)) return std::nullopt;
    update_fitted_palms(actor, slot.rig, slot.wound_frames);
    return wound_surface(slot.wound_mark, slot.wound_frames);
}

void track_reaches() {
    for (auto& slot : slots) {
        if (!slot.controlled || slot.dead) continue;
        auto* actor = solver->actor(slot.instance.owner);
        // This callback runs once before every solver tick, including both
        // ticks in a 30 Hz game frame. Zero ends the lean before the next tick.
        if (slot.bump_lean_ticks) {
            if (*slot.bump_lean_ticks == 0 || slot.in_water || door_grip::attached(slot.instance.owner) ||
                nm_agent_is_balancing(actor) != 1)
                end_bump_lean(slot);
            else
                --*slot.bump_lean_ticks;
        }
        if (door_grip::attached(slot.instance.owner) && sample_current_frames(slot, slot.world_pose)) {
            const auto [left, right] = fitted_palms(slot.rig, slot.world_pose);
            nm_agent_car_door_palms(actor, left ? left->data() : nullptr, right ? right->data() : nullptr);
        }
        if (slot.wound_frames.empty()) {
            // The equipped prop stays attached to the fitted hand when the
            // NPC is knocked down without a wound, or the wound expires first.
            if (slot.armed.weapon.owner && sample_current_frames(slot, slot.world_pose))
                update_fitted_palms(actor, slot.rig, slot.world_pose);
            continue;
        }
        if (!native::can_hold_pose(slot.instance.human))
            nm_agent_hold_wound(actor, nullptr, 0, nullptr, nullptr, 0.f);
        if (nm_agent_wound_state(actor, nullptr, nullptr, nullptr, nullptr) != 1) {
            if (slot.wound_ticks) {
                char detail[48];
                std::snprintf(detail, sizeof(detail), "solver_ticks=%u", slot.wound_ticks);
                note("Delirium wound released", slot, detail);
            }
            slot.wound_ticks = 0;
            slot.wound_frames.clear();
            slot.wound_mark = {};
            continue;
        }
        if (auto mark = sample_wound_pose(slot, actor))
            nm_agent_set_wound_target(actor, mark->at.data(), mark->normal.data());
        ++slot.wound_ticks;
        if (slot.wound_ticks == 60 || slot.wound_ticks == 120) {
            Vec at{}, palm{};
            int hand = -1;
            if (nm_agent_wound_state(actor, nullptr, &hand, at.data(), palm.data()) == 1) {
                const auto gap = subtract(palm, at);
                char detail[96];
                std::snprintf(detail, sizeof(detail), "solver_ticks=%u hand=%d palm_gap_m=%.3f",
                              slot.wound_ticks, hand, std::hypot(gap[0], gap[1], gap[2]));
                note("Delirium wound hold", slot, detail);
            }
        }
    }
}

void play_hit(Slot& slot, const Hit& hit, std::optional<std::uint64_t> admitted_by) {
    auto* actor = solver->actor(slot.instance.owner);
    if (const auto* contact = std::get_if<bump_native::Contact>(&hit)) {
        // A stock knockdown has already transferred its incoming velocity.
        // Supply the player's initial contact only when this bump created the body.
        if (admitted_by != contact->order) return;
        int part = -1;
        float body_impulse = 0.f;
        const float impulse = bump_response::apply(actor, contact->point, contact->direction, contact->closing,
                                                   &part, &body_impulse);
        slot.skip_initial_player_contact = impulse > 0.f;
        if (impulse > 0.f) {
            const auto ticks = bump_response::begin_lean(actor, solver->scene(), contact->direction, contact->closing);
            if (ticks) slot.bump_lean_ticks = ticks;
        }
        char detail[160];
        std::snprintf(detail, sizeof(detail),
                      "player=%08X part=%d closing_m_s=%.3f impulse_Ns=%.3f lean_ticks=%u local_Ns=%.3f shared_Ns=%.3f",
                      contact->player, part, contact->closing, impulse, slot.bump_lean_ticks.value_or(0),
                      impulse - body_impulse, body_impulse);
        note("Delirium standing bump", slot, detail);
        return;
    }
    end_bump_lean(slot);
    interrupt_rise(slot, "new hit");
    door_grip::interrupt(*solver, slot.instance.owner, "new hit");
    if (const auto* shot = std::get_if<hit_events::Gunshot>(&hit)) {
        const bool supply_push = admitted_by == shot->order;
        hit_events::ShotLocation location{};
        if (!hit_events::react(*shot, actor, solver->scene(), supply_push, &location,
                               solver->capsules(slot.instance.owner)))
            return;
        bool holding = false;
        int hand = -1;
        int wound_part = location.part;
        SurfacePoint wound{location.at, location.normal};
        Vec center{}, speed{};
        if (location.part >= 0 && native::can_hold_pose(slot.instance.human) && !native::burning(slot.instance) &&
            nm_agent_is_burning(actor) == 0 && nm_agent_in_water(actor) == 0 &&
            nm_agent_get_com(actor, center.data(), speed.data()) == 0 && speed[2] >= high_fall_vertical_speed) {
            slot.wound_mark = mark_for(slot.rig, *shot);
            if (auto mark = sample_wound_pose(slot, actor)) {
                wound = *mark;
                wound_part = shot->bone;
            }
            const bool leg = wound_part >= 1 && wound_part <= 6;
            const float seconds = (leg ? leg_wound_ms : upper_wound_ms) / 1000.f;
            holding = nm_agent_hold_wound(actor, solver->scene(), wound_part, wound.at.data(),
                                          wound.normal.data(), seconds) == 0;
            if (holding) {
                slot.wound_ticks = 0;
                nm_agent_wound_state(actor, nullptr, &hand, nullptr, nullptr);
            }
            if (holding && leg)
                native::keep_knockdown_for(slot.instance.human, leg_wound_ms);
        }
        char detail[224];
        std::snprintf(detail, sizeof(detail),
                      "set=%s standing_point_push_Ns=%.3f part=%d region=%d source=%s hold=%d wound=(%.3f,%.3f,%.3f) mark_part=%d hand=%d",
                      shot->set, supply_push ? shot->task_force : 0.f, location.part, shot->region,
                      location.source ? location.source : "unknown", int(holding),
                      wound.at[0], wound.at[1], wound.at[2], wound_part, hand);
        note("Delirium gunshot reaction", slot, detail);
    } else {
        const auto& impact = std::get<impact_context::Event>(hit);
        if (impact_context::react(impact, actor, solver->scene())) {
            nm_agent_hold_wound(actor, nullptr, 0, nullptr, nullptr, 0.f);
            note(impact.kind == impact_context::Kind::melee ? "Delirium melee reaction"
                                                            : "Delirium explosion reaction",
                 slot);
        }
    }
}

void deliver_hits(const std::array<Ragdoll, 12>& snapshots, float seconds) {
    auto collect = [](const auto& hit, bool native_started) {
        if (!hit.human || native::human_for_owner(hit.owner) != hit.human)
            return;
        auto& pending = hits_by_owner[hit.owner];
        if (pending.human != hit.human) {
            pending = {};
            pending.human = hit.human;
        }
        pending.native_started |= native_started;
        pending.hits.emplace_back(hit);
    };
    hit_events::Gunshot shot{};
    while (hit_events::next_shot(shot))
        collect(shot, shot.was_ragdolled);
    impact_context::Event impact{};
    while (impact_context::next(impact))
        collect(impact, impact.was_ragdolled);
    bump_native::sample(seconds);
    bump_native::Contact bump{};
    while (bump_native::next(bump)) {
        // A real weapon hit in the same substep owns the original admission.
        if (!hits_by_owner.contains(bump.owner) && native::human_for_owner(bump.owner) == bump.human &&
            native::animated_on_foot(bump.human))
            collect(bump, false);
    }

    for (auto it = hits_by_owner.begin(); it != hits_by_owner.end();) {
        auto& pending = it->second;
        const auto human = native::human_for_owner(it->first);
        if (!human || human != pending.human || pending.elapsed > 0.5f) {
            it = hits_by_owner.erase(it);
            continue;
        }
        auto order = [](const Hit& hit) {
            return std::visit([](const auto& value) { return value.order; }, hit);
        };
        std::sort(pending.hits.begin(), pending.hits.end(),
                  [&](const Hit& a, const Hit& b) { return order(a) < order(b); });
        const auto current = std::find_if(slots.begin(), slots.end(), [&](const Slot& s) {
            return s.controlled && s.instance.owner == it->first && s.instance.human == human;
        });
        if (current != slots.end()) {
            if (!current->dead && !native::dead(current->instance)) {
                for (const auto& hit : pending.hits)
                    play_hit(*current, hit, pending.admitted_by);
            }
            it = hits_by_owner.erase(it);
            continue;
        }
        if (!pending.requested) {
            const bool native_started =
                pending.native_started ||
                std::any_of(snapshots.begin(), snapshots.end(), [&](const Ragdoll& doll) {
                    return doll.human == human && doll.owner == it->first;
                });
            if (!native_started) {
                // A bump gives the balance task time to respond. The usual
                // Delirium recovery can hand a steady NPC straight back to walking.
                int duration_ms = std::holds_alternative<bump_native::Contact>(pending.hits.front()) ? 900 : 1600;
                for (const auto& hit : pending.hits) {
                    if (const auto* queued_shot = std::get_if<hit_events::Gunshot>(&hit)) {
                        const int wound_ms = hit_events::is_leg_hit(*queued_shot) ? leg_wound_ms : upper_wound_ms;
                        duration_ms = std::max(duration_ms, wound_ms + 200);
                    }
                }
                if (!native::request_hit_ragdoll(human, duration_ms)) {
                    it = hits_by_owner.erase(it);
                    continue;
                }
                pending.admitted_by = order(pending.hits.front());
            }
            pending.requested = true;
        }
        pending.elapsed += seconds;
        ++it;
    }
}

void discard_hits() noexcept {
    hits_by_owner.clear();
    bump_native::clear();
    hit_events::Gunshot shot{};
    while (hit_events::next_shot(shot)) {
    }
    impact_context::Event event{};
    while (impact_context::next(event)) {
    }
}

void keep_pelvis_above_floor(Slot& slot, NmAgent* actor, std::array<Frame, 21>& frames) {
    const auto& pelvis = slot.proxies[slot.pelvis_body];
    auto next = point(compose(native_transform(frames[pelvis.part]), pelvis.offset));
    float ground = 0.f;
    if (next[1] < slot.previous_pelvis[1] &&
        crossed_static_floor(game_image, slot.previous_pelvis, next, ground)) {
        // A continuous cast hit an actual upward-facing SR2 surface between the
        // last two poses. Keep joint offsets and the actor's relative velocities.
        const float shift = ground + 0.10f - next[1];
        Vec velocity{}, spin{};
        if (nm_agent_get_part_velocity(actor, pelvis.part, velocity.data(), spin.data()) < 0)
            throw std::runtime_error("Could not read pelvis velocity at floor contact");
        const float remove_fall = std::min(velocity[2], 0.f);
        for (int i = 0; i < static_cast<int>(frames.size()); ++i) {
            if (nm_agent_get_part_velocity(actor, i, velocity.data(), spin.data()) < 0)
                throw std::runtime_error("Could not resolve continuous floor contact");
            frames[i][2] += shift;
            velocity[2] -= remove_fall;
            set_part_velocity(actor, i, frames[i], velocity, spin);
        }
        next[1] += shift;
        if (slot.floor_corrections++ == 0)
            note("Delirium resolved a swept SR2 floor contact", slot);
    }
    slot.previous_pelvis = next;
}

void sample_pose(Slot& slot, NmAgent* actor, bool check_floor) {
    auto& sample = slot.current;
    if (nm_agent_get_part_transforms(actor, sample.parts.front().data(), 21) != 21)
        throw std::runtime_error("No Delirium pose after stepping");
    if (check_floor)
        keep_pelvis_above_floor(slot, actor, sample.parts);
    std::string error;
    if (solver->pose(slot.instance.owner, sample.local_pose, error) != slot.rig.hips)
        throw std::runtime_error(error.empty() ? "Missing Delirium pelvis" : error);
}

void fit_armed_wound_palm(Slot& slot, float seconds) {
    slot.armed.supporting_torso = false;
    auto& reach = slot.wound_reach;
    if (reach.hand < 0 && (!slot.armed.weapon.owner || slot.wound_frames.empty())) return;
    engine::AimState aim{};
    Vec wanted{};
    const bool armed = slot.armed.weapon.owner && solver->aim_state(slot.instance.owner, aim);
    if (armed && reach.hand == aim.gun_hand) reach = {};
    const bool holding = armed && !aim.withdrawn && aim.wound_part >= 0 &&
        aim.wound_hand != aim.gun_hand && (aim.wound_hand == 16 || aim.wound_hand == 20);
    if (holding && reach.hand != aim.wound_hand) reach = {aim.wound_hand, {}};
    if (reach.hand < 0) return;
    const bool left = reach.hand == 16;
    const auto palm = pose::palm_center(slot.rig, slot.world_pose, left);
    if (!palm) { reach = {}; return; }
    const auto mark = holding ? wound_surface(slot.wound_mark, slot.world_pose) : std::nullopt;
    const bool torso = holding && aim.wound_part >= 7 && aim.wound_part <= 10;
    const Vec normal = mark ? to_sdk(mark->normal) : Vec{};
    // The muscles reach with the free arm. The skin uses the model's original
    // segment lengths, which can leave the palm just off a crossed thigh.
    if (holding) {
        const Vec delta = subtract(to_sdk(mark ? mark->at : aim.wound), *palm);
        const float gap = std::hypot(delta[0], delta[1], delta[2]);
        const bool leg = aim.wound_part >= 1 && aim.wound_part <= 6;
        // Fit an approaching palm as a leg folds or once the hand is on the
        // outside of the struck torso surface. A hand still in front of a
        // back wound must go around the ribcage under physical control.
        const bool outside = torso && mark &&
            std::inner_product(delta.begin(), delta.end(), normal.begin(), 0.f) <= .035f;
        const float capture_distance = leg || outside ? .40f : .28f;
        if (gap > .001f && gap < capture_distance) {
            const float reach_weight = std::clamp((capture_distance - gap) / .10f, 0.f, 1.f);
            const float weight = reach_weight * std::min(1.f, .12f / gap);
            for (int k = 0; k < 3; ++k) wanted[k] = delta[k] * weight;
        }
    }
    // Ease both entry and release. A new wound, a lost gun or a fast fold
    // must not snap the wrist to or away from a contact point in one frame.
    const Vec change = subtract(wanted, reach.offset);
    const float length = std::hypot(change[0], change[1], change[2]);
    if (length > 0.f) {
        const float weight = std::min(1.f, .90f * std::clamp(seconds, 0.f, .05f) / length);
        for (int k = 0; k < 3; ++k) reach.offset[k] += weight * change[k];
    }
    if (std::hypot(reach.offset[0], reach.offset[1], reach.offset[2]) < .001f) {
        reach = {};
        return;
    }
    if (pose::place_palm(slot.rig, slot.world_pose, left, add(*palm, reach.offset), 1.f) && torso && mark) {
        if (const auto fitted = pose::palm_center(slot.rig, slot.world_pose, left)) {
            const Vec delta = subtract(*fitted, to_sdk(mark->at));
            const float depth = std::inner_product(delta.begin(), delta.end(), normal.begin(), 0.f);
            // A central back mark can be just beyond reach. A palm resting on
            // the same exterior surface near it still supports the injury.
            slot.armed.supporting_torso = std::abs(depth) <= .05f && std::hypot(delta[0], delta[1], delta[2]) <= .20f;
        }
    }
}

void write_pose(Slot& slot, unsigned ticks, float fraction, float seconds) {
    auto* actor = solver->actor(slot.instance.owner);
    if (ticks) {
        std::swap(slot.previous, slot.current);
        sample_pose(slot, actor, true);
        slot.sample_ticks = ticks;
    }
    // SR2 can run two Havok updates between Delirium ticks. Advance the model
    // and its collision bodies along the same pair of completed physics poses.
    const float t = 1.f - (1.f - fraction) / slot.sample_ticks;
    const std::size_t hip_offset = slot.rig.names.size() * 4;
    const auto door_offset = door_grip::render_offset(slot.instance.owner, ticks, t);
    for (std::size_t i = 0; i < hip_offset; i += 4)
        if (!pose::blend_rotation(&slot.previous.local_pose[i], &slot.current.local_pose[i], t,
                                  &slot.local_pose[i]))
            throw std::runtime_error("Invalid Delirium bone rotation");
    for (std::size_t axis = 0; axis < 3; ++axis) {
        const auto i = hip_offset + axis;
        slot.local_pose[i] = std::lerp(slot.previous.local_pose[i], slot.current.local_pose[i], t) + door_offset[axis];
    }
    if (!pose::world_frames(slot.rig, slot.local_pose.data(), slot.local_pose.size(), slot.rig.hips,
                            slot.world_pose.data(), slot.world_pose.size()))
        throw std::runtime_error("Could not reconstruct the Delirium bone pose");
    door_grip::align_palms(*solver, slot.instance.owner, slot.rig, slot.world_pose,
                           slot.current.parts[16], slot.current.parts[20]);
    fit_armed_wound_palm(slot, seconds);
    const bool awake = nm_agent_is_awake(actor) == 1;
    const bool resting = nm_agent_is_resting(actor, solver->scene()) == 1;
    float max_error = 0.f, max_motion = 0.f;
    for (int i = 0; i < 11; ++i) {
        auto& proxy = slot.proxies[i];
        auto b = slot.instance.bodies[i];
        const auto& prev_part = slot.previous.parts[proxy.part];
        const auto& next_part = slot.current.parts[proxy.part];
        Frame frame;
        for (int axis = 0; axis < 3; ++axis)
            frame[axis] = std::lerp(prev_part[axis], next_part[axis], t) + door_offset[axis];
        if (!pose::blend_rotation(prev_part.data() + 3, next_part.data() + 3, t, frame.data() + 3))
            throw std::runtime_error("Invalid Delirium part rotation");
        const auto part = native_transform(frame);
        const auto target = compose(part, proxy.offset);
        Vec v{}, w{};
        if (awake && !resting &&
            (nm_agent_get_part_velocity(actor, proxy.part, v.data(), w.data()) < 0 || !finite(v) || !finite(w)))
            throw std::runtime_error("Invalid outgoing Delirium velocity");
        const auto before = body_transform(b);
        const auto prev = point(before);
        w = to_sdk_spin(w);
        v = add(to_sdk(v), cross(w, subtract(point_in_world(target, proxy.local_com), point(part))));
        // A rested body can keep residual SDK velocities while its actual pose
        // is stationary. Let matching zero-speed proxies stay at rest in Havok.
        bool unchanged = (!awake || resting) && linear_velocity(b) == Vec{} && angular_velocity(b) == Vec{};
        for (int axis = 0; unchanged && axis < 4; ++axis)
            unchanged = std::equal(target.axis[axis], target.axis[axis] + 3, before.axis[axis],
                                   [](float a, float b) { return std::abs(a - b) < 0.00005f; });
        if (!unchanged)
            set_body_state(b, target, v, w);
        // Keep the exact velocities Havok stored for the next gameplay impulse comparison.
        proxy.linear = linear_velocity(b);
        proxy.angular = angular_velocity(b);
        const auto actual = body_transform(b);
        if (motion_type(b) != 6)
            throw std::runtime_error("Lost keyframed body during pose writeback");
        for (int j = 0; j < 4; ++j)
            for (int k = 0; k < 3; ++k) {
                const float difference = std::abs(target.axis[j][k] - actual.axis[j][k]);
                if (!std::isfinite(difference) || difference > 0.002f)
                    throw std::runtime_error("SR2 body pose failed readback");
                max_error = std::max(max_error, difference);
            }
        for (int k = 0; k < 3; ++k)
            max_motion = std::max(max_motion, std::abs(prev[k] - actual.axis[3][k]));
    }
    door_grip::observe_pose(slot.instance.owner, slot.rig, slot.world_pose, slot.current.parts[16], slot.current.parts[20]);
    ++slot.steps;
    if (slot.steps == 1 || slot.steps == 60 || slot.steps % 600 == 0) {
        char metrics[330];
        const auto p = hip_position(slot.instance);
        const auto from = add(to_sdk(p), {0.f, 0.f, 0.2f});
        constexpr Vec down{0.f, 0.f, -1.f};
        float distance = 0.f;
        Vec normal{};
        const bool surface =
            nm_world_raycast(solver->scene(), from.data(), down.data(), 3.f, &distance, normal.data()) == 1;
        int grounded = 0, touching = 0;
        for (int part = 0; part < 21; ++part) {
            const int contact = nm_agent_get_part_contact(actor, part);
            if (contact > 0 && (contact & 0x40))
                ++grounded;
            if (contact > 0 && (contact & 0x08))
                ++touching;
        }
        const float missing = std::numeric_limits<float>::quiet_NaN();
        std::snprintf(metrics, sizeof(metrics),
                      "LEAD proxies=11 max_readback_error=%.6g correction_m=%.5f hip=(%.3f,%.3f,%.3f) "
                      "grounded_parts=%d surface_y_m=%.3f normal_up=%.3f balancing=%d fallen=%d "
                      "touching_parts=%d awake=%d resting=%d rendered=%u",
                      max_error, max_motion, p[0], p[1], p[2], grounded, surface ? from[2] - distance : missing,
                      surface ? normal[2] : missing, nm_agent_is_balancing(actor), nm_agent_has_fallen(actor),
                      touching, int(awake), int(resting), slot.rendered);
        note("Applied Delirium pose", slot, metrics);
    }
}

void update_contact_reactions(Slot& slot) {
    auto* actor = solver->actor(slot.instance.owner);
    const bool floating = nm_agent_in_water(actor) == 1;
    if (floating != slot.in_water) {
        slot.in_water = floating;
        if (floating) {
            end_bump_lean(slot);
            interrupt_rise(slot, "water");
            door_grip::interrupt(*solver, slot.instance.owner, "water");
            nm_agent_hold_wound(actor, nullptr, 0, nullptr, nullptr, 0.f);
        }
        char detail[100];
        std::snprintf(detail, sizeof(detail), "surface_y_m=%.3f pelvis_y_m=%.3f", slot.water_level,
                      hip_position(slot.instance)[1]);
        note(floating ? "Delirium entered water" : "Delirium left water", slot, detail);
    }
    // The gripping car still collides with the body. Its own impact reaction
    // would replace the hand task while the pedestrian is being dragged.
    if (slot.dead || door_grip::attached(slot.instance.owner))
        return;
    if (!floating && (!slot.high_fall || !slot.wound_frames.empty())) {
        Vec center{}, speed{};
        if (nm_agent_get_com(actor, center.data(), speed.data()) == 0 && speed[2] < high_fall_vertical_speed) {
            const bool holding = nm_agent_wound_state(actor, nullptr, nullptr, nullptr, nullptr) == 1;
            if (!slot.high_fall && (!nm_agent_task_running(actor) || holding)) {
                end_bump_lean(slot);
                if (nm_agent_task_high_fall(actor, solver->scene(), nullptr, local_player(slot.instance)) < 0)
                    throw std::runtime_error("Delirium rejected high fall");
                slot.high_fall = true;
                note("Delirium high fall", slot);
            }
            if (holding)
                nm_agent_hold_wound(actor, nullptr, 0, nullptr, nullptr, 0.f);
        }
    }
    // Delirium uses a living character's 100..200 health scale to choose its
    // impact behavior. SR2 has already handled collision damage and retains it.
    const float health = 100.f + 100.f * health_fraction(slot.instance);
    int box = -1;
    constexpr int ordinary_agility = 5;
    if (nm_agent_car_hit(actor, solver->scene(), health, ordinary_agility, 0, nullptr, &box) != 1)
        return;
    end_bump_lean(slot);
    float speed = 0.f;
    const auto vehicle = contacts.vehicle_for_box(box, &speed);
    char detail[100];
    std::snprintf(detail, sizeof(detail), "box=%d vehicle=%08X speed_m_s=%.3f", box, vehicle, speed);
    note(vehicle ? "Delirium vehicle impact" : "Delirium moving-object impact", slot, detail);
}

void apply_player_contacts(unsigned ticks) {
    const float seconds = static_cast<float>(ticks) / 60.f;
    contacts.sample_player(game_image, seconds);
    for (auto& slot : slots) {
        if (!slot.controlled)
            continue;
        if (slot.skip_initial_player_contact) {
            slot.skip_initial_player_contact = false;
            continue;
        }
        const auto owner = slot.instance.owner;
        const auto hit = contacts.touch_player(solver->actor(owner), owner, solver->capsules(owner), seconds);
        slot.contact_log_delay = std::max(0.f, slot.contact_log_delay - seconds);
        if (hit.part < 0 || slot.contact_log_delay > 0.f)
            continue;
        slot.contact_log_delay = 0.25f;
        char detail[170];
        std::snprintf(
            detail, sizeof(detail),
            "player=%08X part=%d source=%s speed_m_s=%.3f closing_m_s=%.3f impulse_Ns=%.3f depth_m=%.3f dead=%d",
            hit.player, hit.part, hit.source, hit.speed, hit.closing_speed, hit.impulse, hit.penetration, int(slot.dead));
        note("Delirium player contact", slot, detail);
    }
}

fs::path setting(const fs::path& ini, const wchar_t* key, fs::path fallback) {
    std::vector<wchar_t> buffer(32768);
    DWORD length = GetPrivateProfileStringW(L"Delirium", key, L"", buffer.data(),
                                            static_cast<DWORD>(buffer.size()), ini.c_str());
    if (!length)
        return fallback;
    if (length == buffer.size() - 1)
        throw std::runtime_error("Delirium configuration path is too long");
    return ini.parent_path() / fs::path(buffer.data());
}
} // namespace

bool can_retain_wounded_weapon() noexcept {
    return armed_world_ready.load(std::memory_order_relaxed);
}

bool open_driver(HMODULE game) {
    game_image = game;
    native::use_image(reinterpret_cast<native::Object>(game));
    std::vector<wchar_t> path(32768);
    DWORD n = GetModuleFileNameW(game, path.data(), static_cast<DWORD>(path.size()));
    if (!n || n >= path.size())
        throw std::runtime_error("Could not locate SR2");
    auto root = fs::path(path.data()).parent_path();
    auto ini = root / L"SR2Delirium.ini";
    const UINT key = GetPrivateProfileIntW(L"Delirium", L"RagdollKey", VK_F10, ini.c_str());
    ragdoll_button.key = key <= 254 ? static_cast<int>(key) : VK_F10;
    auto gta = setting(ini, L"GTAIV", root.parent_path() / L"Grand Theft Auto IV" / L"GTAIV");
    if (fs::is_directory(gta))
        gta /= L"GTAIV.exe";
    auto local = _wgetenv(L"LOCALAPPDATA");
    auto data = setting(ini, L"Data", local ? fs::path(local) / L"SR2Delirium" / L"data" : fs::path{});
    std::string error;
    solver = engine::World::open(gta, data, error);
    if (!solver) {
        host_log(error.c_str());
    } else {
        nm_set_carry_pushes(1);
        if (!hit_events::load_weapon_tasks(gta))
            host_log(
                "Some GTA IV weapon settings were unavailable. Using the Playroom fallback for those classes.");
    }
    return bool(solver);
}

void before_havok(float seconds) noexcept {
    if (stopped) {
        discard_hits();
        return;
    }
    try {
        if (!dumped_first_step) {
            host_log("Reached the SR2 physics substep.");
            dumped_first_step = true;
        }
        poll_ragdoll_button(seconds);
        standing_handoff::advance(seconds);
        recovery_blend::prune();
        std::array<CollisionFocus, 12> foci{};
        std::array<Ragdoll, 12> snapshots;
        std::size_t n = 0;
        for (unsigned i = 0; i < slots.size(); ++i) {
            auto& slot = slots[i];
            auto& current = snapshots[i] = active_slot(i);
            if (!same_instance(current, slot.instance))
                forget(slot, false);
            if (slot.controlled)
                slot.seconds_since_draw += seconds;
            if (current.owner)
                foci[n++] = {current.owner, hip_position(current)};
        }
        // Previous simulation jobs have joined. The next Havok job has not started.
        static bool contact_gap = false;
        if (!contacts.update(game_image, solver->scene(), std::span(foci).first(n), seconds)) {
            if (armed_world_ready.exchange(false, std::memory_order_relaxed))
                armed_native::clear();
            standing_handoff::clear();
            door_grip::reset(*solver);
            discard_hits();
            if (n && !contact_gap)
                host_log("SR2 ragdolls present. Waiting for world collision.");
            contact_gap = n != 0;
            for (unsigned i = 0; i < slots.size(); ++i) {
                recovery_blend::forget(i);
                if (slots[i].controlled)
                    forget(slots[i], true);
            }
            return;
        }
        contact_gap = false;
        armed_world_ready.store(true, std::memory_order_relaxed);
        for (unsigned i = 0; i < slots.size(); ++i) {
            auto& slot = slots[i];
            const auto& current = snapshots[i];
            if (native::npc(current.human)) {
                if (native::getting_up(current.human)) {
                    if (!slot.controlled || slot.rise == RisePhase::none) {
                        if (slot.controlled) forget(slot, true);
                        continue;
                    }
                    slot.entered_getup = true;
                    slot.rise_seconds += seconds;
                    if (slot.rise == RisePhase::interrupted)
                        slot.reaction_seconds += seconds;
                } else if (slot.controlled && slot.entered_getup) {
                    interrupt_rise(slot, "new native knockdown");
                    slot.entered_getup = false;
                    slot.rise = RisePhase::none;
                }
            }
            if (slot.controlled) {
                try {
                    read_game_impulses(slot);
                } catch (const std::exception& e) {
                    retry_actor(slot, current, e.what());
                }
                continue;
            }
            if (!current.owner)
                continue;
            recovery_blend::forget(i);
            slot.instance = current;
            if (slot.retry_after > 0) {
                slot.retry_after -= seconds;
                continue;
            }
            std::string error;
            try {
                if (take(slot, error))
                    continue;
            } catch (const std::exception& e) {
                error = e.what();
            }
            if (error != slot.last_error)
                note("Native ragdoll retained", slot, error.c_str());
            slot.last_error = std::move(error);
            slot.retry_after = 0.25f;
        }
        door_grip::update(*solver, contacts, snapshots, seconds);
        // Reserve the gun hand before the wound chooses which palm to use.
        for (auto& slot : slots) {
            if (!slot.controlled) continue;
            const auto& doll = slot.instance;
            const bool free_arms = !slot.dead && !slot.on_fire && !slot.in_water && !door_grip::attached(doll.owner);
            if (free_arms && slot.rise != RisePhase::none && slot.armed.rising_item) continue;
            const bool want_aim = free_arms && slot.rise == RisePhase::none && native::can_hold_pose(doll.human);
            armed_response::prepare(slot.armed, *solver, doll, want_aim);
        }
        deliver_hits(snapshots, seconds);
    } catch (const std::exception& e) {
        stop_driver(e.what());
    } catch (...) {
        stop_driver("Unexpected error preparing Delirium ragdolls");
    }
}
void after_havok(float seconds) noexcept {
    if (stopped || !solver->actor_count())
        return;
    try {
        for (unsigned i = 0; i < slots.size(); ++i) {
            auto& slot = slots[i];
            if (!slot.controlled)
                continue;
            report_vehicle_contact(slot);
            if (!same_instance(slot.instance, active_slot(i))) {
                forget(slot, false);
                continue;
            }
            slot.water_level =
                update_water(game_image, solver->scene(), solver->actor(slot.instance.owner),
                             {slot.instance.owner, hip_position(slot.instance)}, slot.water_level);
        }
        if (!solver->actor_count())
            return;
        std::string error;
        unsigned ticks = 0;
        if (!solver->advance(seconds, error, &ticks, apply_player_contacts, track_reaches))
            throw std::runtime_error(error);
        const float fraction = solver->interpolation_fraction();
        for (unsigned i = 0; i < slots.size(); ++i) {
            auto& slot = slots[i];
            if (!slot.controlled)
                continue;
            try {
                if (ticks)
                    update_contact_reactions(slot);
                write_pose(slot, ticks, fraction, seconds);
                if (slot.armed.weapon.owner && !slot.dead && !slot.on_fire && !slot.in_water && slot.rise == RisePhase::none) {
                    const int head = slot.rise_landmarks.front();
                    armed_response::shoot(slot.armed, *solver, slot.instance, ticks,
                                          head >= 0 ? &slot.world_pose[7 * head] : nullptr);
                }
            } catch (const std::exception& e) {
                retry_actor(slot, active_slot(i), e.what());
            }
        }
    } catch (const std::exception& e) {
        stop_driver(e.what());
    } catch (...) {
        stop_driver("Unexpected error updating the Delirium pose");
    }
}

bool keep_dead_npc_ragdoll(std::byte* human) noexcept {
    if (stopped || !human)
        return false;
    for (unsigned i = 0; i < slots.size(); ++i) {
        const auto& slot = slots[i];
        if (slot.controlled && slot.dead && slot.instance.human == human)
            return same_instance(active_slot(i), slot.instance) && !local_player(slot.instance) &&
                   native::dead(slot.instance);
    }
    return false;
}

namespace {
bool recovering_from_hit(const Slot& slot) noexcept {
    const auto* actor = solver->actor(slot.instance.owner);
    return door_grip::attached(slot.instance.owner) ||
           nm_agent_wound_state(actor, nullptr, nullptr, nullptr, nullptr) == 1;
}

bool upright_clip_target(const Slot& slot) noexcept {
    const auto [head, left_foot, right_foot] = slot.rise_landmarks;
    if (head < 0 || left_foot < 0 || right_foot < 0) return false;
    const auto height = [&](const std::vector<float>& frames, int bone) {
        const auto z = [&frames](int i) { return frames[7 * i + 2]; };
        return z(bone) - .5f * (z(left_foot) + z(right_foot));
    };
    return height(slot.rise_clip, slot.rig.hips) >= .82f * height(slot.rig.bind_frames, slot.rig.hips) &&
           height(slot.rise_clip, head) >= .85f * height(slot.rig.bind_frames, head);
}

void plant_standing_target(Slot& slot, const engine::RiseState& state) {
    if (slot.stance_started < 0.f) {
        const float standing_hip = slot.rig.bind_frames[7 * slot.rig.hips + 2];
        if (!state.grounded || state.hip_height < .45f * standing_hip || state.torso_up < .2f)
            return;
        if (slot.standing_clip.empty()) slot.standing_clip = slot.rise_clip;
        slot.supported_goal.resize(slot.standing_clip.size());
        if (!pose::supported_stance(slot.rig, slot.standing_clip, state.ground, state.forward,
                                    slot.supported_goal)) return;
        slot.stance_started = slot.rise_seconds;
        report_rise("Delirium planted the standing target", slot, state);
    }
    // SR2 may finish a front get-up with one foot still in the air. Continue
    // the muscle targets toward a two-foot stance over the actual support.
    // These are spring and joint-motor goals. Only the solver moves the body.
    const float t = std::clamp((slot.rise_seconds - slot.stance_started) / .4f, 0.f, 1.f);
    const float weight = t*t*(3.f - 2.f*t);
    for (std::size_t i = 0; i < slot.rise_clip.size(); i += 7) {
        for (int j = 0; j < 3; ++j)
            slot.rise_clip[i+j] = std::lerp(slot.standing_clip[i+j], slot.supported_goal[i+j], weight);
        pose::blend_rotation(slot.standing_clip.data()+i+3, slot.supported_goal.data()+i+3,
                             weight, slot.rise_clip.data()+i+3);
    }
}

bool finish_standing(Slot& slot, const engine::RiseState& state) noexcept {
    if (!native::place_upright(slot.instance, to_sdk(state.ground), to_sdk(state.forward)))
        return false;
    if (slot.rendered && slot.seconds_since_draw <= .25f) {
        const auto index = static_cast<unsigned>(&slot - slots.data());
        standing_handoff::begin(index, slot.instance, slot.rig, slot.displayed_pose, slot.displayed_offset);
    }
    report_rise("Delirium standing handoff", slot, state);
    forget(slot, true);
    return true;
}
}

native::GetupDecision on_native_getup(std::byte* human) noexcept {
    using native::GetupDecision;
    auto* slot = living_physics_npc(human);
    if (!slot || slot->in_water || slot->on_fire || !native::can_hold_pose(human))
        return GetupDecision::stock;
    try {
        if (slot->bump_lean_ticks || recovering_from_hit(*slot))
            return GetupDecision::defer;
        engine::RiseState state{};
        if (!solver->rise_state(slot->instance.owner, state))
            return GetupDecision::stock;
        // An NPC who caught their balance is already on their feet. Sending
        // them through a floor get-up would pull a standing body to the road.
        if (state.stable)
            return finish_standing(*slot, state) ? GetupDecision::complete : GetupDecision::stock;
        if (!state.grounded || state.upright || state.speed > 1.0f)
            return GetupDecision::defer;
        armed_response::begin_rise(slot->armed, *solver);
        slot->rise = RisePhase::awaiting_clip;
        slot->rise_seconds = 0.f;
        slot->rise_targets = 0;
        slot->entered_getup = false;
        slot->clip_completed = false;
        slot->stance_started = -1.f;
        slot->standing_clip.clear();
        report_rise("Delirium physical get-up requested", *slot, state);
        return GetupDecision::stock;
    } catch (...) {
        return GetupDecision::stock;
    }
}

void sample_native_getup_target(std::byte* human) noexcept {
    auto* slot = living_physics_npc(human);
    if (!slot || slot->rise == RisePhase::none || !native::getting_up(human))
        return;
    try {
        slot->entered_getup = true;
        if (slot->in_water || slot->on_fire || slot->dead)
            return;
        engine::RiseState state{};
        if (slot->rise == RisePhase::interrupted) {
            if (slot->reaction_seconds < .5f || recovering_from_hit(*slot) ||
                !solver->rise_state(slot->instance.owner, state) || !state.grounded || state.speed > 1.0f)
                return;
            slot->rise = RisePhase::awaiting_clip;
        }
        // Holding SR2's completion check gives the physical body time to bear
        // its weight. Its action can then loop or be replaced by idle. Keep
        // the upright goal it actually reached rather than feeding a second
        // floor pose into the muscles while the NPC is nearly standing.
        if (!slot->clip_completed || slot->standing_clip.empty()) {
            if (!native::sample_skeleton(slot->instance, slot->rig, slot->rise_clip))
                return;
            if (upright_clip_target(*slot)) slot->standing_clip = slot->rise_clip;
        }
        if (slot->clip_completed && (slot->stance_started >= 0.f || solver->rise_state(slot->instance.owner, state)))
            plant_standing_target(*slot, state);
        const auto& target = slot->clip_completed && slot->stance_started < 0.f && !slot->standing_clip.empty()
                               ? slot->standing_clip : slot->rise_clip;
        std::string error;
        if (slot->rise == RisePhase::awaiting_clip) {
            if (!solver->begin_rise(slot->instance.owner, error)) {
                note("Delirium could not start physical get-up", *slot, error.c_str());
                slot->rise = RisePhase::none;
                return;
            }
            slot->rise = RisePhase::lifting;
        }
        if (!solver->rise_target(slot->instance.owner, target, error)) {
            note("Delirium could not read get-up target", *slot, error.c_str());
            solver->cancel_rise(slot->instance.owner);
            slot->rise = RisePhase::none;
            return;
        }
        ++slot->rise_targets;
        if ((slot->rise_targets == 1 || slot->rise_targets % 15 == 0) &&
            solver->rise_state(slot->instance.owner, state))
            report_rise(slot->rise_targets == 1 ? "Delirium muscle rise" : "Delirium physical get-up pose", *slot, state);
    } catch (...) {
        slot->rise = RisePhase::none;
        note("Delirium could not prepare the physical get-up", *slot);
    }
}

bool hold_native_getup(std::byte* human) noexcept {
    auto* slot = living_physics_npc(human);
    if (!slot || slot->rise == RisePhase::none)
        return false;
    slot->clip_completed = true;
    try {
        if (!slot->on_fire && !slot->in_water) {
            engine::RiseState state{};
            if (solver->rise_state(slot->instance.owner, state)) {
                if (state.ready) {
                    if (!finish_standing(*slot, state)) {
                        note("Returned standing NPC to SR2 for placement", *slot);
                        forget(*slot, true);
                    }
                    return false;
                }
                if (slot->rise == RisePhase::interrupted || slot->rise_targets || slot->rise_seconds < 1.5f)
                    return true;
            }
        }
    } catch (...) {}
    note("SR2 resumed recovery after the physical target became unavailable", *slot);
    forget(*slot, true);
    return false;
}

void before_native_recovery(std::byte* human) noexcept {
    if (stopped || !solver || !native::npc(human))
        return;
    for (unsigned i = 0; i < slots.size(); ++i) {
        auto& slot = slots[i];
        if (!slot.controlled || slot.instance.human != human)
            continue;
        const auto ragdoll = slot.instance;
        if (!same_instance(active_slot(i), ragdoll) || slot.dead || native::dead(ragdoll))
            return;
        // SR2 snapshots the compact model palette into its own recovery record.
        // A culled NPC can move long after its last draw. In that case the
        // current physics pose is the source for the next visible frame.
        const bool recently_drawn = slot.rendered && slot.seconds_since_draw <= 0.25f;
        const auto& source = recently_drawn ? slot.displayed_pose : slot.world_pose;
        const auto offset = recently_drawn ? slot.displayed_offset : door_grip::publication_offset(ragdoll.owner);
        pose::RenderMetrics metrics{};
        const bool seeded = slot.steps && pose::write_render_pose(reinterpret_cast<Object>(game_image), human,
                                                                   source, metrics, offset);
        if (seeded) {
            note(recently_drawn ? "Seeded SR2 get-up from the displayed Delirium pose"
                                : "Seeded SR2 get-up from the current Delirium pose", slot);
        }
        if (seeded || slot.rise == RisePhase::awaiting_clip)
            recovery_blend::seed(i, ragdoll);
        if (slot.rise != RisePhase::awaiting_clip)
            forget(slot, true);
        return;
    }
}

void after_native_pose(std::byte* human) noexcept {
    if (stopped || !human || !solver)
        return;
    standing_handoff::render(human);
    if (!solver->actor_count()) return;
    for (unsigned index = 0; index < slots.size(); ++index) {
        auto& slot = slots[index];
        if (!slot.controlled || slot.instance.human != human || !slot.steps)
            continue;
        if (!same_instance(active_slot(index), slot.instance))
            return;
        pose::RenderMetrics metrics{};
        const auto offset = door_grip::publication_offset(slot.instance.owner);
        const auto allowed = slot.rise != RisePhase::none ? pose::RenderState::physical_rise : pose::RenderState::ragdoll;
        if (!pose::write_render_pose(reinterpret_cast<Object>(game_image), human, slot.world_pose, metrics,
                                     offset, allowed))
            return;
        if (!slot.displayed_pose.empty()) {
            std::copy(slot.world_pose.begin(), slot.world_pose.end(), slot.displayed_pose.begin());
            slot.displayed_offset = offset;
            slot.seconds_since_draw = 0.f;
        }
        ++slot.rendered;
        if (slot.rendered == 1 || slot.rendered == 30) {
            char line[200];
            std::snprintf(line, sizeof(line),
                          "bones=%u world_error_m=%.6g axes_error=%.6g stock_skin_delta_m=%.5f", metrics.bones,
                          metrics.max_position_error, metrics.max_axis_error, metrics.max_skin_shift);
            note("Applied Delirium render pose", slot, line);
        }
        return;
    }
}
} // namespace sr2
