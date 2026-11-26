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
    if (!result->world_) {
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
    entry.rig.reset(nm_rig_create(entry.agent.get(), count, skeleton.parents.data(),
                                  skeleton.bind_frames.data(), parts.data()));
    if (!entry.rig || nm_rig_take(entry.rig.get(), entry.agent.get(), now.data(),
                                  previous.empty() ? nullptr : previous.data(), sample_seconds) < 0) {
        return sdk_error(error);
    }
    if (!set_reaction(scene(), entry.agent.get(), reaction, error)) return false;
    entry.bones = n;
    actors_.emplace(id, std::move(entry));
    return true;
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
    if (reaction == Reaction::dead) {
        if (nm_agent_is_dead(target) == 1) return true;
        // TaskRelax changes effector stiffness. A fitted NM character can
        // still run the previous balance, catchFall or shot behaviour.
        if (nm_agent_task_stop(target) < 0 || nm_msg_send_text(target, scene(), "stopAllBehaviours") < 0)
            return sdk_error(error);
    }
    return set_reaction(scene(), target, reaction, error);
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
        if (nm_world_step_agents(scene(), step_agents_.data(), static_cast<int>(step_agents_.size()),
                                 static_cast<float>(tick), 0) < 0) {
            // The SDK can have advanced some actors before signalling failure.
            // Replaying this step would advance those actors twice.
            step_failed_ = true;
            return sdk_error(error);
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
