#include "delirium_world.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <xmmintrin.h>

namespace sr2::engine {
namespace {

constexpr int part_count = 21;
constexpr double tick = 1.0 / 60.0;

bool fail(std::string& error, const char* reason) {
    error = reason;
    return false;
}

bool sdk_error(std::string& error) {
    const int bytes = nm_last_error(nullptr, 0);
    std::vector<char> message(static_cast<std::size_t>(std::max(1, bytes)));
    nm_last_error(message.data(), static_cast<int>(message.size()));
    error = message.front() ? message.data() : "Delirium returned an error.";
    return false;
}

bool fit_error(NmBuild* base, const std::array<float, part_count * 3>& joints,
               std::span<const std::int32_t> parts, std::string& error) {
    sdk_error(error);
    int closest = -1, closest_parent = -1, invalid = 0;
    double shortest = std::numeric_limits<double>::infinity();
    for (int child = 1; child < part_count; ++child) {
        int parent = -1;
        if (nm_build_part_info(base, child, nullptr, nullptr, nullptr, &parent) < 0 ||
            parent < 0 || parent >= part_count) continue;
        const auto* a = &joints[3 * child];
        const auto* b = &joints[3 * parent];
        const double d = std::hypot(static_cast<double>(a[0]) - b[0],
                                    static_cast<double>(a[1]) - b[1],
                                    static_cast<double>(a[2]) - b[2]);
        if (!std::isfinite(d) || d < 0.001) ++invalid;
        if (closest == -1 || (std::isfinite(shortest) && (!std::isfinite(d) || d < shortest))) {
            shortest = d;
            closest = child;
            closest_parent = parent;
        }
    }
    if (closest < 0) return false;
    char child_name[40]{}, parent_name[40]{}, detail[330]{};
    nm_part_name(closest, child_name, sizeof(child_name));
    nm_part_name(closest_parent, parent_name, sizeof(parent_name));
    const auto host_bone = [&](int part) {
        const auto it = std::find(parts.begin(), parts.end(), part);
        return it == parts.end() ? -1 : static_cast<int>(it - parts.begin());
    };
    const auto* a = &joints[3 * closest];
    const auto* b = &joints[3 * closest_parent];
    unsigned short x87_control = 0;
#ifdef _M_IX86
    __asm fnstcw x87_control
#endif
    std::snprintf(detail, sizeof(detail),
                  " bad=%d joint=%d/%s(bone %d)=(%.6g,%.6g,%.6g) parent=%d/%s(bone %d)=(%.6g,%.6g,%.6g) d=%.7gm MXCSR=0x%04X x87=0x%04X",
                  invalid, closest, child_name, host_bone(closest), a[0], a[1], a[2],
                  closest_parent, parent_name, host_bone(closest_parent), b[0], b[1], b[2],
                  shortest, _mm_getcsr(), static_cast<unsigned>(x87_control));
    error += detail;
    return false;
}

std::string utf8(const std::filesystem::path& path) {
    const auto value = path.u8string();
    return {value.begin(), value.end()};
}

bool valid_frames(std::span<const float> frames, std::size_t bones) {
    if (frames.size() != bones * 7) return false;
    for (std::size_t i = 0; i < frames.size(); i += 7) {
        const auto frame = frames.subspan(i, 7);
        if (!std::all_of(frame.begin(), frame.end(), [](float f) { return std::isfinite(f); })) return false;
        float norm = 0;
        for (const float q : frame.last(4)) norm += q * q;
        if (!std::isfinite(norm) || norm < 1e-12f) return false;
    }
    return true;
}

bool set_reaction(NmWorld* world, NmAgent* actor, Reaction reaction, std::string& error) {
    if (reaction == Reaction::dead) {
        if (nm_agent_set_dead(actor, 1) < 0 || nm_agent_task_relax(actor, -1.f, -1.f) < 0) return sdk_error(error);
        return true;
    }
    if (nm_agent_set_dead(actor, 0) < 0) return sdk_error(error);
    int result = reaction == Reaction::balance ? nm_agent_task_balance(actor, world, nullptr, nullptr)
                                               : nm_agent_task_catch_fall(actor, nullptr);
    return result >= 0 || sdk_error(error);
}

} // namespace

World::~World() = default;

std::unique_ptr<World> World::open(const std::filesystem::path& gta_iv,
                                   const std::filesystem::path& private_data,
                                   std::string& error) {
    error.clear();
    if (nm_unlock(utf8(gta_iv).c_str()) < 0 ||
        nm_init(utf8(private_data / "character.xrt").c_str()) < 0) {
        sdk_error(error);
        return {};
    }
    auto result = std::unique_ptr<World>(new World);
    result->base_.reset(nm_build_load(utf8(private_data / "build.txt").c_str()));
    if (!result->base_) {
        sdk_error(error);
        return {};
    }
    if (nm_build_part_count(result->base_.get()) != part_count) {
        error = "The exported Delirium human build must have 21 parts.";
        return {};
    }
    const auto tuning = private_data / "taskparams.txt";
    std::error_code ec;
    const bool has_tuning = std::filesystem::exists(tuning, ec);
    if (ec) {
        error = ec.message();
        return {};
    }
    if (has_tuning && nm_load_task_params(utf8(tuning).c_str()) < 0) {
        sdk_error(error);
        return {};
    }
    result->world_.reset(nm_world_create());
    if (!result->world_ || nm_world_set_car_contact_speed_limit(result->scene(), car_contact_speed_limit) < 0) {
        sdk_error(error);
        return {};
    }
    return result;
}

bool World::start(ActorId id, const SkeletonView& skeleton, std::span<const float> now,
                  std::span<const float> previous, float sample_seconds, Reaction reaction,
                  std::string& error) {
    error.clear();
    if (step_failed_) return fail(error, "The Delirium world failed during a previous tick.");
    if (actors_.contains(id)) return fail(error, "This character already owns a Delirium ragdoll.");
    const auto n = skeleton.parents.size();
    constexpr auto max_bones = static_cast<std::size_t>(std::numeric_limits<std::int32_t>::max()) / 7;
    if (!n || n > max_bones || skeleton.parts.size() != n ||
        !valid_frames(skeleton.bind_frames, n) || !valid_frames(now, n)) {
        return fail(error, "The character skeleton or its animation frames are invalid.");
    }
    if (!previous.empty() && (!valid_frames(previous, n) || !std::isfinite(sample_seconds) || sample_seconds <= 0)) {
        return fail(error, "The preceding animation sample or its time interval is invalid.");
    }
    std::vector<float> positions(n * 3);
    for (std::size_t i = 0; i < n; ++i) {
        if (skeleton.parents[i] < -1 || skeleton.parents[i] >= static_cast<int>(i) ||
            skeleton.parts[i] < -1 || skeleton.parts[i] >= part_count) {
            return fail(error, "A bone has an invalid parent or Delirium part index.");
        }
        std::copy_n(&skeleton.bind_frames[i * 7], 3, &positions[i * 3]);
    }
    std::vector<std::int32_t> parts(skeleton.parts.begin(), skeleton.parts.end());
    std::array<float, part_count * 3> joints;
    const int count = static_cast<int>(n);
    if (nm_rig_joints(count, skeleton.parents.data(), positions.data(), parts.data(), joints.data()) < 0) {
        return sdk_error(error);
    }
    decltype(base_) build(nm_build_fit(base_.get(), joints.data()), nm_build_destroy);
    if (!build) return fit_error(base_.get(), joints, parts, error);
    Actor entry;
    constexpr float zero[3]{};
    const float seed = static_cast<float>((id * 2654435761u) >> 8) / 16777216.f;
    entry.agent.reset(nm_agent_create(build.get(), zero, 0.f, seed));
    if (!entry.agent || nm_agent_set_mode(entry.agent.get(), NM_MODE_LEAD) < 0) return sdk_error(error);

    // Creation puts the feet on the spawn plane. Restore the actual fitted
    // capsule frames before the rig captures bone-to-capsule offsets.
    for (int i = 0; i < part_count; ++i) {
        float pos[3], rot[4];
        auto& capsule = entry.capsules[i];
        if (nm_build_part_info(build.get(), i, nullptr, &capsule[0], &capsule[1], nullptr) < 0 ||
            nm_build_part_frame(build.get(), i, pos, rot) < 0 ||
            nm_agent_set_part_state(entry.agent.get(), i, pos, rot, zero, zero) < 0) return sdk_error(error);
    }
    entry.rise.fit(entry.agent.get(), parts, skeleton.bind_frames);
    entry.rig.reset(nm_rig_create(entry.agent.get(), count, skeleton.parents.data(),
                                  skeleton.bind_frames.data(), parts.data()));
    const float ankle = .5f * (joints[3 * 3 + 2] + joints[3 * 6 + 2]);
    entry.standing_hip = joints[2] - ankle;
    entry.standing_head = joints[3 * 12 + 2] - ankle;
    if (!entry.rig || nm_rig_take(entry.rig.get(), entry.agent.get(), now.data(),
                                  previous.empty() ? nullptr : previous.data(), sample_seconds) < 0) {
        return sdk_error(error);
    }
    if (!set_reaction(scene(), entry.agent.get(), reaction, error)) return false;
    entry.bones = n;
    actors_.emplace(id, std::move(entry));
    return true;
}

bool World::take_animation(ActorId id, std::span<const float> now, std::span<const float> before,
                           float seconds, std::string& error) {
    const auto found = actors_.find(id);
    if (found == actors_.end()) return fail(error, "No physical rig for the animation handoff");
    const auto& entry = found->second;
    if (!valid_frames(now, entry.bones) ||
        (!before.empty() && (!valid_frames(before, entry.bones) || !std::isfinite(seconds) || seconds <= 0.f)))
        return fail(error, "Invalid poses for the animation handoff");
    return nm_rig_take(entry.rig.get(), entry.agent.get(), now.data(), before.empty() ? nullptr : before.data(),
                       seconds) >= 0 || sdk_error(error);
}

bool World::stop(ActorId id) {
    const bool removed = actors_.erase(id) != 0;
    if (actors_.empty()) remainder_ = 0;
    return removed;
}

NmAgent* World::actor(ActorId id) const {
    const auto found = actors_.find(id);
    return found == actors_.end() ? nullptr : found->second.agent.get();
}

std::span<const std::array<float, 2>> World::capsules(ActorId id) const {
    const auto it = actors_.find(id);
    if (it == actors_.end()) return {};
    return it->second.capsules;
}

bool World::react(ActorId id, Reaction reaction, std::string& error) {
    error.clear();
    NmAgent* target = actor(id);
    if (!target) return fail(error, "This character has no Delirium ragdoll.");
    cancel_rise(id);
    if (reaction == Reaction::dead) {
        if (nm_agent_is_dead(target) == 1) return true;
        // TaskRelax changes effector stiffness. A fitted NM character can
        // still run the previous balance, catchFall or shot behaviour.
        if (nm_agent_task_stop(target) < 0 || nm_msg_send_text(target, scene(), "stopAllBehaviours") < 0)
            return sdk_error(error);
    }
    return set_reaction(scene(), target, reaction, error);
}

bool World::begin_aim(ActorId id, int hand, const std::array<float, 3>& muzzle,
                      const std::array<float, 3>& forward, const std::array<float, 3>& target,
                      std::string& error) {
    error.clear();
    auto* agent = actor(id);
    if (!agent) return fail(error, "No Delirium actor owns this hand.");
    return nm_agent_begin_prop_aim(agent, hand, muzzle.data(), forward.data(), target.data()) == 0 ||
           sdk_error(error);
}

bool World::aim_target(ActorId id, const std::array<float, 3>& target) {
    auto* agent = actor(id);
    return agent && nm_agent_prop_aim_target(agent, target.data()) == 0;
}

bool World::aim_up(ActorId id, const std::array<float, 3>& native_up) {
    auto* agent = actor(id);
    return agent && nm_agent_prop_aim_up(agent, native_up.data()) == 0;
}

bool World::aim_state(ActorId id, AimState& out) const {
    out = {};
    auto* agent = actor(id);
    int withdrawn = 0;
    if (!agent || nm_agent_prop_aim_state(agent, &out.gun_hand, out.muzzle.data(), out.forward.data(),
                                           out.target.data(), &withdrawn) != 1) return false;
    out.has_up = nm_agent_prop_aim_get_up(agent, out.up.data()) == 1;
    float along = 0, distance_squared = 0;
    for (int axis = 0; axis < 3; ++axis) {
        const float delta = out.target[axis] - out.muzzle[axis];
        along += delta * out.forward[axis];
        distance_squared += delta * delta;
    }
    out.angle_degrees = distance_squared > 1.e-8f
        ? std::acos(std::clamp(along / std::sqrt(distance_squared), -1.f, 1.f)) * 57.2957795f : 180.f;
    if (nm_agent_wound_state(agent, &out.wound_part, &out.wound_hand, out.wound.data(), out.palm.data()) == 1) {
        out.wound_gap = std::hypot(out.wound[0] - out.palm[0], out.wound[1] - out.palm[1],
                                   out.wound[2] - out.palm[2]);
        out.withdrawn = withdrawn != 0;
    }
    return true;
}

void World::stop_aim(ActorId id) {
    if (auto* agent = actor(id)) nm_agent_prop_aim_target(agent, nullptr);
}

bool World::rise_state(ActorId id, RiseState& out) const {
    out = {};
    const auto it = actors_.find(id);
    if (it == actors_.end())
        return false;
    const auto& entry = it->second;
    const auto* a = entry.agent.get();
    out.active = entry.rising;
    out.balance_check = entry.balancing_rise;
    using Vec = std::array<float, 3>;
    Vec hip{}, head{}, left{}, right{}, center{}, velocity{}, feet[2]{};
    const auto part = [&](int k, Vec& p) { return nm_agent_get_part_transform(a, k, p.data(), nullptr) == 0; };
    if (!part(0, hip) || !part(12, head) ||
        nm_agent_get_joint(a, 14, nullptr, left.data(), nullptr, nullptr, nullptr) <= 0 ||
        nm_agent_get_joint(a, 18, nullptr, right.data(), nullptr, nullptr, nullptr) <= 0 || !part(3, feet[0]) ||
        !part(6, feet[1]) || nm_agent_get_com(a, center.data(), velocity.data()) < 0)
        return false;
    const float width = std::hypot(right[0] - left[0], right[1] - left[1]);
    if (width > .001f)
        out.forward = {(left[1] - right[1]) / width, (right[0] - left[0]) / width, 0.f};
    const float head_offset = head[2] - hip[2];
    out.torso_up = head_offset / std::max(.001f, std::hypot(head[0] - hip[0], head[1] - hip[1], head_offset));
    out.speed = std::hypot(velocity[0], velocity[1], velocity[2]);
    const auto floor = [&](Vec start, float& z) {
        constexpr float down[]{0, 0, -1};
        float distance{};
        Vec normal{};
        start[2] += .12f;
        if (nm_world_raycast(scene(), start.data(), down, 2.25f, &distance, normal.data()) != 1 ||
            normal[2] < .60f)
            return false;
        z = start[2] - distance;
        return true;
    };
    const Vec mid{.5f * (feet[0][0] + feet[1][0]), .5f * (feet[0][1] + feet[1][1]),
                  .5f * (feet[0][2] + feet[1][2])};
    out.ground = mid;
    const bool mid_floor = floor(mid, out.ground[2]);
    bool foot_support[2]{};
    for (int side = 0; side < 2; ++side) {
        float z{};
        const bool under = floor(feet[side], z);
        out.foot_height[side] = under ? feet[side][2] - z : std::numeric_limits<float>::infinity();
        const int flags = nm_agent_get_part_contact(a, side ? 6 : 3);
        foot_support[side] = under && out.foot_height[side] < .25f && (flags & 0x0c);
    }
    float hip_floor{};
    if (!floor(hip, hip_floor))
        return true;
    out.hip_height = hip[2] - hip_floor;
    out.head_height = head[2] - hip_floor;
    out.supported = mid_floor && (foot_support[0] || foot_support[1]);
    if (out.supported) {
        // Project the centre of mass onto the span of the feet that are
        // actually in contact. A lifted or sliding body still follows the rise.
        const Vec& first = foot_support[0] ? feet[0] : feet[1];
        const Vec& last = foot_support[1] ? feet[1] : feet[0];
        const float dx = last[0] - first[0], dy = last[1] - first[1];
        const float x = center[0] - first[0], y = center[1] - first[1];
        const float along = std::clamp((x * dx + y * dy) / std::max(.0001f, dx * dx + dy * dy), 0.f, 1.f);
        out.over_feet = out.hip_height > .82f * entry.standing_hip && out.head_height > .72f * entry.standing_head &&
                        out.torso_up > .62f && out.speed < .85f &&
                        std::max(out.foot_height[0], out.foot_height[1]) < .20f * entry.standing_hip &&
                        std::hypot(x - along * dx, y - along * dy) < .21f * entry.standing_hip;
    }
    out.grounded = out.supported;
    if (!out.grounded && (entry.rising || out.hip_height < .6f * entry.standing_hip)) {
        for (int i = 0; i < part_count; ++i) {
            if ((nm_agent_get_part_contact(a, i) & 0x0c) == 0)
                continue;
            Vec p{};
            float support{};
            if (part(i, p) && floor(p, support) && p[2] - support < .22f) {
                out.grounded = true;
                break;
            }
        }
    }
    out.upright = mid_floor && width > .075f && out.torso_up > .82f &&
                  out.hip_height > .83f * entry.standing_hip && out.head_height > .86f * entry.standing_head &&
                  std::max(out.foot_height[0], out.foot_height[1]) < .31f;
    out.stable =
        out.grounded && out.supported && out.upright && out.speed < .62f && std::abs(velocity[2]) < .38f;
    out.ready = entry.rising && entry.balancing_rise && entry.stable_steps >= 13 && out.stable &&
                nm_agent_is_balancing(a) == 1;
    return true;
}

bool World::begin_rise(ActorId id, std::string& error, bool contact_driven) {
    error.clear();
    const auto it = actors_.find(id);
    if (it == actors_.end())
        return fail(error, "This character has no Delirium ragdoll.");
    auto& entry = it->second;
    if (entry.rising)
        return true;
    auto* a = entry.agent.get();
    if (nm_agent_is_dead(a) || nm_agent_in_water(a))
        return fail(error, "This character cannot stand here.");
    RiseState state;
    if (!rise_state(id, state) || !state.grounded)
        return fail(error, "Delirium found no weight-bearing ground for recovery.");
    if (state.stable) {
        if (nm_agent_is_balancing(a) != 1 && nm_agent_resume_standing(a, scene()) != 1)
            return fail(error, "Delirium has not yet established independent foot support.");
        stop_aim(id);
        entry.rising = entry.balancing_rise = true;
        entry.rise.clear();
        entry.stable_steps = 0;
        return true;
    }
    if (nm_agent_task_stop(a) < 0 || nm_msg_send_text(a, scene(), "stopAllBehaviours") < 0 ||
        nm_agent_muscle_rise(a, scene(), 1, contact_driven ? 0.f : .65f) < 0)
        return sdk_error(error);
    entry.rising = true;
    entry.balancing_rise = false;
    entry.stable_steps = 0;
    entry.rise.clear();
    entry.rise.contact_driven = contact_driven;
    return true;
}

bool World::rise_target(ActorId id, std::span<const float> frames, std::string& error, bool allow_standing_balance,
                        std::array<float, 2> hand_load) {
    error.clear();
    const auto it = actors_.find(id);
    if (it == actors_.end() || !it->second.rising)
        return fail(error, "Physical recovery is inactive.");
    auto& entry = it->second;
    if (!valid_frames(frames, entry.bones))
        return fail(error, "The get-up target does not fit this character.");
    entry.rise.target(frames);
    entry.rise.hand_load = hand_load;
    entry.allow_standing_balance = allow_standing_balance;
    return true;
}

void World::cancel_rise(ActorId id) {
    const auto it = actors_.find(id);
    if (it == actors_.end() || !it->second.rising)
        return;
    auto& entry = it->second;
    nm_agent_muscle_rise(entry.agent.get(), scene(), 0, 0.f);
    nm_rig_incoming(entry.rig.get(), entry.agent.get(), nullptr);
    nm_msg_send_text(entry.agent.get(), scene(), "bodyBalance start=false");
    entry.rising = entry.balancing_rise = false;
    entry.stable_steps = 0;
    entry.rise.clear();
}

bool World::observe_rise(ActorId id, Actor& entry) {
    RiseState state;
    if (!rise_state(id, state))
        return false;
    auto* agent = entry.agent.get();
    entry.stable_steps = state.stable ? std::min(entry.stable_steps + 1u, 100u) : 0;
    if (!entry.balancing_rise) {
        // A person can briefly be balanced during the foot change at the end
        // of an authored rise. Let the muscles finish that step before idle.
        if (!entry.allow_standing_balance || entry.stable_steps < 5)
            return true;
        const int result = nm_agent_resume_standing(agent, scene());
        if (result == 1) {
            entry.balancing_rise = true;
            entry.stable_steps = 0;
        }
        return result >= 0;
    }
    // A new loss of balance can occur while both feet are still under the
    // torso. Let the balancer restart only after physical stabilization.
    if (entry.stable_steps >= 12 && nm_agent_is_balancing(agent) == 0) {
        const int result = nm_agent_resume_standing(agent, scene());
        if (result < 0)
            return false;
        if (result == 1)
            entry.stable_steps = 0;
    }
    // A larger shove can put the character back on the floor. Wait for the
    // actual landing, then place the next attempt where the character fell.
    entry.rise.unsteady_steps =
        !state.upright && state.grounded && state.speed < 1.25f ? entry.rise.unsteady_steps + 1 : 0;
    if (entry.rise.unsteady_steps < 12)
        return true;
    std::array<float, 3> pelvis{};
    if (nm_agent_get_part_transform(agent, 0, pelvis.data(), nullptr) < 0 ||
        nm_msg_send_text(agent, scene(), "bodyBalance start=false") < 0 ||
        nm_agent_muscle_rise(agent, scene(), 1, entry.rise.contact_driven ? 0.f : .65f) < 0)
        return false;
    entry.balancing_rise = false;
    entry.rise.place_retry(pelvis, pelvis[2] - state.hip_height);
    entry.rise.incoming = false;
    entry.rise.steps = entry.rise.unsteady_steps = 0;
    return true;
}

float World::interpolation_fraction() const noexcept {
    return static_cast<float>(std::clamp(remainder_ / tick, 0.0, 1.0));
}

bool World::advance(double seconds, std::string& error, unsigned* completed_ticks,
                    void (*before_steps)(unsigned), void (*before_tick)()) {
    error.clear();
    if (completed_ticks) *completed_ticks = 0;
    if (step_failed_) return fail(error, "The Delirium world failed during a previous tick.");
    if (!std::isfinite(seconds) || seconds < 0) {
        return fail(error, "The game simulation interval is invalid.");
    }
    if (actors_.empty()) return true;
    // A small tolerance keeps 30, 60 and 120 Hz host clocks in phase even
    // when their single-precision delta lies just below a tick boundary.
    constexpr double rounding = 1e-8;
    const double remaining = remainder_ + seconds;
    const double ticks = (remaining + rounding) / tick;
    if (ticks > std::numeric_limits<int>::max()) return fail(error, "The game tick count is too large.");
    const int steps = static_cast<int>(ticks);
    remainder_ = remaining;
    if (steps == 0) return true;
    step_agents_.clear();
    step_agents_.reserve(actors_.size());
    for (const auto& [id, entry] : actors_) step_agents_.push_back(entry.agent.get());
    if (before_steps) before_steps(static_cast<unsigned>(steps));
    for (int i = 0; i < steps; ++i) {
        if (before_tick) before_tick();
        for (auto& [id, entry] : actors_) {
            if (entry.rising && !entry.balancing_rise &&
                !entry.rise.drive(entry.agent.get(), entry.rig.get(), scene(), entry.stable_steps > 0)) {
                step_failed_ = true;
                return sdk_error(error);
            }
        }
        if (nm_world_step_agents(scene(), step_agents_.data(), static_cast<int>(step_agents_.size()),
                                 static_cast<float>(tick), 0) < 0) {
            // The SDK can have advanced some actors before signalling failure.
            // Replaying this step would advance those actors twice.
            step_failed_ = true;
            return sdk_error(error);
        }
        for (auto& [id, entry] : actors_) {
            if (entry.rising && !observe_rise(id, entry)) {
                step_failed_ = true;
                return sdk_error(error);
            }
        }
    }
    remainder_ = std::max(0.0, remainder_ - steps * tick);
    if (completed_ticks) *completed_ticks = static_cast<unsigned>(steps);
    return true;
}

int World::pose(ActorId id, std::span<float> output, std::string& error) const {
    error.clear();
    const auto it = actors_.find(id);
    if (it == actors_.end() || output.size() < it->second.bones * 4 + 3) {
        error = "The character is absent or its pose output buffer is too small.";
        return -1;
    }
    const auto& entry = it->second;
    const int hip = nm_rig_pose(entry.rig.get(), entry.agent.get(), output.data());
    if (hip < 0) {
        sdk_error(error);
        return -1;
    }
    const auto used = output.first(entry.bones * 4 + 3);
    if (!std::all_of(used.begin(), used.end(), [](float value) { return std::isfinite(value); })) {
        error = "Delirium produced a non-finite character pose.";
        return -1;
    }
    return hip;
}

} // namespace sr2::engine
