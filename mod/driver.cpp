#include "driver.hpp"
#include "hit_events.hpp"
#include "impact_context.hpp"
#include "ragdoll_button.hpp"
#include "native_ragdoll.hpp"
#include "ragdoll_host.hpp"
#include "world_collision.hpp"
#include "vehicle_contacts.hpp"
#include "render_pose.hpp"
#include "delirium_world.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <limits>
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
struct Slot {
    Ragdoll instance{};
    std::array<Proxy, 11> proxies{};
    Vec previous_pelvis{};
    int pelvis_body{-1};
    bool controlled{}, dead{}, in_water{}, high_fall{}, on_fire{};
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
    WoundMark wound_mark;
};
constexpr std::array<int, 21> source_part{0,  1,  2,  2,  4,  5,  5,  9,  9,  9, 9,
                                          12, 12, 14, 14, 15, 15, 18, 18, 19, 19};

std::array<Slot, 12> slots;
std::unique_ptr<engine::World> solver;
WorldCollision contacts;
HMODULE game_image;
bool stopped;
bool dumped_first_step;

struct RagdollButton {
    int key{VK_F10};
    RagdollKeyState state;
    ULONGLONG last_poll{};
    std::uint32_t owner{};
    float pending_seconds{};
} ragdoll_button;

using Hit = std::variant<hit_events::Gunshot, impact_context::Event>;
struct PendingHits {
    Object human{};
    std::vector<Hit> hits;
    std::optional<std::uint64_t> admitted_by_shot;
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
void stop_driver(const char* reason) noexcept {
    stopped = true;
    host_log(reason);
    for (unsigned i = 0; i < slots.size(); ++i)
        forget(slots[i], same_instance(active_slot(i), slots[i].instance));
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
    if (burning_now && !slot.on_fire) {
        if (nm_agent_task_on_fire(actor, solver->scene(), health) < 0)
            throw std::runtime_error("Delirium rejected the fire reaction");
        nm_agent_hold_wound(actor, nullptr, 0, nullptr, nullptr, 0.f);
        note("Delirium fire reaction", slot);
    } else if (slot.on_fire) {
        nm_agent_set_on_fire(actor, burning_now, health);
    }
    slot.on_fire = burning_now;
    if (!slot.dead && now_dead) {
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

std::optional<SurfacePoint> sample_wound_pose(Slot& slot, NmAgent* actor) {
    // SR2 skins the arms at their original bone lengths. The physical hand
    // can sit several centimetres away from the skinned palm as the elbow folds.
    slot.wound_frames.resize(slot.world_pose.size());
    std::string error;
    const int hip = solver->pose(slot.instance.owner, slot.local_pose, error);
    if (hip < 0 || !pose::world_frames(slot.rig, slot.local_pose.data(), slot.local_pose.size(), hip,
                                      slot.wound_frames.data(), slot.wound_frames.size()))
        return std::nullopt;
    auto left = pose::palm_center(slot.rig, slot.wound_frames, true);
    auto right = pose::palm_center(slot.rig, slot.wound_frames, false);
    if (left) *left = to_sdk(*left);
    if (right) *right = to_sdk(*right);
    nm_agent_set_wound_palms(actor, left ? left->data() : nullptr, right ? right->data() : nullptr);
    const auto& mark = slot.wound_mark;
    if (mark.bone < 0) return std::nullopt;
    Frame sdk_frame;
    pose::change_frame_basis(slot.wound_frames.data() + 7 * mark.bone, sdk_frame.data());
    auto transform = native_transform(sdk_frame);
    if (mark.midpoint >= 0) {
        const auto* other = slot.wound_frames.data() + 7 * mark.midpoint;
        for (int axis = 0; axis < 3; ++axis)
            transform.axis[3][axis] = std::lerp(transform.axis[3][axis], other[axis], .5f);
    }
    return SurfacePoint{to_sdk(point_in_world(transform, mark.offset)),
                        to_sdk(apply_axes(transform, mark.normal))};
}

void track_wounds() {
    for (auto& slot : slots) {
        if (!slot.controlled || slot.dead || slot.wound_frames.empty())
            continue;
        auto* actor = solver->actor(slot.instance.owner);
        if (!native::can_hold_wound(slot.instance.human))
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

void play_hit(Slot& slot, const Hit& hit, std::optional<std::uint64_t> admitted_by_shot) {
    auto* actor = solver->actor(slot.instance.owner);
    if (const auto* shot = std::get_if<hit_events::Gunshot>(&hit)) {
        const bool supply_push = admitted_by_shot == shot->order;
        hit_events::ShotLocation location{};
        if (!hit_events::react(*shot, actor, solver->scene(), supply_push, &location,
                               solver->capsules(slot.instance.owner)))
            return;
        bool holding = false;
        int hand = -1;
        int wound_part = location.part;
        SurfacePoint wound{location.at, location.normal};
        Vec center{}, speed{};
        if (location.part >= 0 && native::can_hold_wound(slot.instance.human) && !native::burning(slot.instance) &&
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
                native::allow_leg_wound_time(slot.instance.human, leg_wound_ms);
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
    auto collect = [](const auto& hit) {
        if (!hit.human || native::human_for_owner(hit.owner) != hit.human)
            return;
        auto& pending = hits_by_owner[hit.owner];
        if (pending.human != hit.human) {
            pending = {};
            pending.human = hit.human;
        }
        pending.native_started |= hit.was_ragdolled;
        pending.hits.emplace_back(hit);
    };
    hit_events::Gunshot shot{};
    while (hit_events::next_shot(shot))
        collect(shot);
    impact_context::Event impact{};
    while (impact_context::next(impact))
        collect(impact);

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
                    play_hit(*current, hit, pending.admitted_by_shot);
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
                int duration_ms = 1600;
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
                // SR2 had no body when this standing NPC was shot. Its normal
                // projectile impulse could not land on a body and is never replayed.
                if (const auto* first_shot = std::get_if<hit_events::Gunshot>(&pending.hits.front()))
                    pending.admitted_by_shot = first_shot->order;
            }
            pending.requested = true;
        }
        pending.elapsed += seconds;
        ++it;
    }
}

void discard_hits() noexcept {
    hits_by_owner.clear();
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

void write_pose(Slot& slot, unsigned ticks, float fraction) {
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
    for (std::size_t i = 0; i < hip_offset; i += 4)
        if (!pose::blend_rotation(&slot.previous.local_pose[i], &slot.current.local_pose[i], t,
                                  &slot.local_pose[i]))
            throw std::runtime_error("Invalid Delirium bone rotation");
    for (std::size_t i = hip_offset; i < slot.local_pose.size(); ++i)
        slot.local_pose[i] = std::lerp(slot.previous.local_pose[i], slot.current.local_pose[i], t);
    if (!pose::world_frames(slot.rig, slot.local_pose.data(), slot.local_pose.size(), slot.rig.hips,
                            slot.world_pose.data(), slot.world_pose.size()))
        throw std::runtime_error("Could not reconstruct the Delirium bone pose");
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
            frame[axis] = std::lerp(prev_part[axis], next_part[axis], t);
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
        if (floating)
            nm_agent_hold_wound(actor, nullptr, 0, nullptr, nullptr, 0.f);
        char detail[100];
        std::snprintf(detail, sizeof(detail), "surface_y_m=%.3f pelvis_y_m=%.3f", slot.water_level,
                      hip_position(slot.instance)[1]);
        note(floating ? "Delirium entered water" : "Delirium left water", slot, detail);
    }
    if (slot.dead)
        return;
    if (!floating && (!slot.high_fall || !slot.wound_frames.empty())) {
        Vec center{}, speed{};
        if (nm_agent_get_com(actor, center.data(), speed.data()) == 0 && speed[2] < high_fall_vertical_speed) {
            const bool holding = nm_agent_wound_state(actor, nullptr, nullptr, nullptr, nullptr) == 1;
            if (!slot.high_fall && (!nm_agent_task_running(actor) || holding)) {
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
        std::array<CollisionFocus, 12> foci{};
        std::array<Ragdoll, 12> snapshots;
        std::size_t n = 0;
        for (unsigned i = 0; i < slots.size(); ++i) {
            auto& slot = slots[i];
            auto& current = snapshots[i] = active_slot(i);
            if (!same_instance(current, slot.instance))
                forget(slot, false);
            if (current.owner)
                foci[n++] = {current.owner, hip_position(current)};
        }
        // Previous simulation jobs have joined. The next Havok job has not started.
        static bool contact_gap = false;
        if (!contacts.update(game_image, solver->scene(), std::span(foci).first(n), seconds)) {
            discard_hits();
            if (n && !contact_gap)
                host_log("SR2 ragdolls present. Waiting for world collision.");
            contact_gap = n != 0;
            for (auto& slot : slots)
                if (slot.controlled)
                    forget(slot, true);
            return;
        }
        contact_gap = false;
        for (unsigned i = 0; i < slots.size(); ++i) {
            auto& slot = slots[i];
            const auto& current = snapshots[i];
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
        if (!solver->advance(seconds, error, &ticks, apply_player_contacts, track_wounds))
            throw std::runtime_error(error);
        const float fraction = solver->interpolation_fraction();
        for (unsigned i = 0; i < slots.size(); ++i) {
            auto& slot = slots[i];
            if (!slot.controlled)
                continue;
            try {
                if (ticks)
                    update_contact_reactions(slot);
                write_pose(slot, ticks, fraction);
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

void after_native_pose(std::byte* human) noexcept {
    if (stopped || !human || !solver || !solver->actor_count())
        return;
    for (unsigned index = 0; index < slots.size(); ++index) {
        auto& slot = slots[index];
        if (!slot.controlled || slot.instance.human != human || !slot.steps)
            continue;
        if (!same_instance(active_slot(index), slot.instance))
            return;
        pose::RenderMetrics metrics{};
        if (!pose::write_render_pose(reinterpret_cast<Object>(game_image), human, slot.world_pose, metrics))
            return;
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
