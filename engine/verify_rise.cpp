#include "delirium_world.hpp"
#include "rig.hpp"
#include "../pose/ground_rise.hpp"
#include "../pose/supported_stance.hpp"
#include "../host/player_contact.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace {
using namespace sr2::player_contact;
using sr2::engine::RiseState;
using sr2::engine::World;
using sr2::pose::Rig;
using Pose = std::vector<float>;
using Q = std::array<float, 4>;
constexpr int mesh = 743;
constexpr int actor_id = 6502;

void require(bool result, const char* message) {
    if (!result)
        throw std::runtime_error(message);
}
void step(World& w) {
    std::string e;
    if (!w.advance(1. / 60., e))
        throw std::runtime_error(e);
}
Q axis(int i, float angle) {
    Q q{0, 0, 0, std::cos(angle * .5f)};
    q[i] = std::sin(angle * .5f);
    return q;
}
Vec read3(const float* f) {
    return {f[0], f[1], f[2]};
}
Q read4(const float* f) {
    return {f[0], f[1], f[2], f[3]};
}
Q inv(Q a) {
    return {-a[0], -a[1], -a[2], a[3]};
}
Q product(Q a, Q b) {
    const Vec v = add(add(mul(read3(b.data()), a[3]), mul(read3(a.data()), b[3])),
                      cross(read3(a.data()), read3(b.data())));
    return {v[0], v[1], v[2], a[3] * b[3] - dot(read3(a.data()), read3(b.data()))};
}
void floor(World& w, float slope, bool present) {
    const float verts[]{-15, -15, -15 * slope, 15, -15, 15 * slope, 15, 15, 15 * slope, -15, 15, -15 * slope};
    constexpr std::uint32_t faces[]{0, 1, 2, 2, 3, 0};
    require(nm_world_set_mesh(w.scene(), mesh, present ? verts : nullptr, present ? 4 : 0,
                              present ? faces : nullptr, present ? 2 : 0, nullptr) == 0,
            "Cannot change get-up floor");
}
void transform(Pose& p, Q q, Vec pivot, Vec destination) {
    for (std::size_t i = 0; i < p.size(); i += 7) {
        const Vec pos = add(destination, turn(basis(q.data()), sub(read3(&p[i]), pivot)));
        const Q rot = product(q, read4(&p[i + 3]));
        std::copy(pos.begin(), pos.end(), p.begin() + i);
        std::copy(rot.begin(), rot.end(), p.begin() + i + 3);
    }
}
void fit_to_floor(Pose& p, const Rig& r, float slope) {
    float min_foot = 1e5f;
    for (std::size_t i = 0; i < r.parts.size(); ++i)
        if (r.parts[i] == 3 || r.parts[i] == 6)
            min_foot = std::min(min_foot, p[i * 7 + 2] - slope * p[i * 7]);
    for (std::size_t i = 2; i < p.size(); i += 7)
        p[i] += .085f - min_foot;
}
// A test-only movement reference built from this model's fitted bones. It
// supplies joint targets to Delirium. All measured heights and contacts come
// from the independently simulated rigid bodies.
Pose stance(const Rig& r, float yaw, bool crouch, float slope) {
    const Q face = axis(2, yaw);
    Pose out = r.bind_frames;
    for (std::size_t i = 0; i < r.parts.size(); ++i) {
        const int p = r.parents[i], k = r.parts[i];
        Q rot = p < 0 ? face : read4(&out[7 * p + 3]);
        if (k == 0 || k == 7 || k == 9 || k == 10 || k == 11 || k == 12)
            rot = product(face, axis(0, crouch ? -.72f : 0.f));
        else if (k == 1 || k == 4)
            rot = product(face, axis(0, crouch ? 1.36f : 0.f));
        else if (k == 2 || k == 5)
            rot = product(face, axis(0, crouch ? -.90f : 0.f));
        else if (k == 3 || k == 6 || k == 13 || k == 17)
            rot = face;
        else if (k == 14 || k == 18)
            rot = product(face, product(axis(0, crouch ? .5f : 0.f), axis(1, k == 14 ? -1.13f : 1.13f)));
        else if (k == 15 || k == 19)
            rot = product(face, product(axis(0, crouch ? .8f : .3f), axis(1, k == 15 ? -1.28f : 1.28f)));
        if (p >= 0) {
            const Vec offset = sub(read3(&r.bind_frames[i * 7]), read3(&r.bind_frames[p * 7]));
            const Vec pos = add(read3(&out[p * 7]), turn(basis(&out[p * 7 + 3]), offset));
            std::copy(pos.begin(), pos.end(), out.begin() + i * 7);
        }
        std::copy(rot.begin(), rot.end(), out.begin() + 7 * i + 3);
    }
    fit_to_floor(out, r, slope);
    return out;
}
Pose simulated(World& w, const Rig& r) {
    std::string e;
    Pose local(r.parts.size() * 4 + 3), out(r.parts.size() * 7);
    const int hip = w.pose(actor_id, local, e);
    require(hip >= 0 && sr2::pose::world_frames(r, local.data(), local.size(), hip, out.data(), out.size()),
            "Cannot reconstruct physical get-up source");
    for (std::size_t i = 0; i < out.size(); i += 7)
        sr2::pose::change_frame_basis(&out[i], &out[i]);
    return out;
}
Pose blend(const Rig& r, const Pose& a, const Pose& b, float u) {
    u = std::clamp(u, 0.f, 1.f);
    if (u == 0.f)
        return a;
    if (u == 1.f)
        return b;
    u = u * u * (3.f - 2.f * u);
    Pose out(a.size());
    for (std::size_t i = 0; i < r.parts.size(); ++i) {
        const int p = r.parents[i];
        Q qa = read4(&a[i * 7 + 3]), qb = read4(&b[i * 7 + 3]), q{};
        if (p >= 0) {
            qa = product(inv(read4(&a[p * 7 + 3])), qa);
            qb = product(inv(read4(&b[p * 7 + 3])), qb);
        }
        require(sr2::pose::blend_rotation(qa.data(), qb.data(), u, q.data()), "Invalid target quaternion");
        Vec pos{};
        if (p >= 0) {
            const Q parent = read4(&out[p * 7 + 3]);
            pos = add(read3(&out[p * 7]), turn(basis(parent.data()), sub(read3(&r.bind_frames[i * 7]),
                                                                         read3(&r.bind_frames[p * 7]))));
            q = product(parent, q);
        }
        std::copy(pos.begin(), pos.end(), out.begin() + 7 * i);
        std::copy(q.begin(), q.end(), out.begin() + 7 * i + 3);
    }
    const Vec offset = sub(mix(read3(&a[7 * r.hips]), read3(&b[7 * r.hips]), u), read3(&out[7 * r.hips]));
    for (std::size_t i = 0; i < out.size(); i += 7) {
        const auto point = add(read3(&out[i]), offset);
        std::copy(point.begin(), point.end(), out.begin() + i);
    }
    return out;
}
enum class Placement { upright, prone, supine, side };
void run(World& w, const Rig& r, Placement placement, float yaw, float slope, bool shove, bool drop,
         const NmVehicleExits* clips = nullptr) {
    floor(w, slope, true);
    Pose upright = stance(r, yaw, false, slope), crouch = stance(r, yaw, true, slope), start = upright;
    if (placement != Placement::upright) {
        const Q facing = axis(2, yaw);
        const auto facing_axis = placement == Placement::side ? 1 : 0;
        const Q tilt = product(
            product(facing, axis(facing_axis, placement == Placement::supine ? -1.5f : 1.5f)), inv(facing));
        transform(start, tilt, read3(&start[7 * r.hips]), {0, 0, .31f});
    }
    std::string error;
    const sr2::engine::SkeletonView sk{r.parents, r.parts, r.bind_frames};
    if (!w.start(actor_id, sk, start, {}, 0,
                 placement == Placement::upright ? sr2::engine::Reaction::balance
                                                 : sr2::engine::Reaction::catch_fall,
                 error))
        throw std::runtime_error(error);
    for (int i = 0; i < 100; i++)
        step(w);
    auto* a = w.actor(actor_id);
    RiseState s{};
    require(w.rise_state(actor_id, s), "Cannot sample physical recovery pose");
    if (placement == Placement::upright) {
        require(s.upright && s.stable && s.supported && s.hip_height > .7f,
                "A supported standing NPC must bypass the floor get-up");
        std::array<float, 21 * 7> before{}, after{};
        std::array<float, 21 * 6> speed_before{}, speed_after{};
        const auto read_motion = [&](auto& frames, auto& velocities) {
            require(nm_agent_get_part_transforms(a, frames.data(), 21) == 21, "Cannot sample standing pose");
            for (int k = 0; k < 21; ++k)
                require(nm_agent_get_part_velocity(a, k, &velocities[k * 6], &velocities[k * 6 + 3]) == 0,
                        "Cannot sample standing motion");
        };
        read_motion(before, speed_before);
        require(nm_agent_resume_standing(a, w.scene()) == 1, "Supported feet did not start fresh balance");
        read_motion(after, speed_after);
        require(before == after && speed_before == speed_after,
                "Starting new balance repositioned a body or discarded its motion");
        require(w.stop(actor_id), "Cannot release standing control");
        return;
    }
    const auto initial = simulated(w, r);
    sr2::pose::GroundRise motion;
    auto authored = initial;
    Pose standing_goal, standing_start;
    int standing_step = -1;
    if (clips) {
        require(motion.begin(clips,r,initial,w.scene()) && motion.sample(r,0.f,authored) && authored==initial,
                "The GTA IV get-up did not start at the actual fallen pose");
        std::printf("GTA IV authored ground rise %s from placement %d, %.2f s.\n",
                    motion.on_back() ? "back" : "front", int(placement), motion.duration());
    }
    const float lay_hip = s.hip_height;
    require(s.grounded && !s.upright && s.hip_height < .4f, "Get-up control did not start on the ground");
    require(nm_agent_resume_standing(a, w.scene()) == 0,
            "A prone body was allowed to clear its previous failure");
    if (!w.begin_rise(actor_id, error, clips!=nullptr))
        throw std::runtime_error(error);
    bool has_mid = false, hand_or_knee = false, shoved = false, was_knocked = false, retried = false;
    float max_step = 0, lowest = 1000.f;
    int ready = -1, first_balance = -1;
    int low_crossing = -1, high_crossing = -1, hand_steps = 0, longest_hand = 0;
    float highest_braced = 0.f;
    Vec prev{};
    nm_agent_get_part_transform(a, 0, prev.data(), nullptr);
    for (int i = 0; i < 420; i++) {
        if (clips && standing_step < 0) {
            require(motion.sample(r,i/60.f,authored), "Lost the GTA IV ground clip");
            for (std::size_t bone=0; bone<r.parents.size(); ++bone) {
                const int parent=r.parents[bone];
                if (parent<0) continue;
                const auto span=[&](const Pose& f) { return length(sub(read3(&f[7*bone]),read3(&f[7*parent]))); };
                require(std::abs(span(authored)-span(r.bind_frames))<.001f, "Ground recovery stretched an SR2 limb");
            }
        }
        if (clips && standing_step < 0 && s.grounded && s.hip_height > .45f && s.torso_up > .2f &&
            (i / 60.f >= motion.duration() || (motion.push_complete() && s.over_feet))) {
            standing_start = authored;
            standing_goal.resize(authored.size());
            require(motion.sample(r, motion.duration(), authored) &&
                    sr2::pose::supported_stance(r, authored, s.ground, s.forward, standing_goal),
                    "Cannot place the end of the ground clip over the supporting feet");
            standing_step = i;
        }
        if (standing_step >= 0)
            authored = blend(r, standing_start, standing_goal, (i - standing_step) / 24.f);
        const auto target = clips ? authored :
            (i < 60 ? blend(r, initial, crouch, i / 60.f) : blend(r, crouch, upright, (i - 60) / 60.f));
        if (!w.rise_target(actor_id, target, error, !clips || standing_step >= 0 || i / 60.f >= motion.duration(),
                           motion.hand_load()))
            throw std::runtime_error(error);
        if (drop && i == 45) {
            floor(w, slope, false);
            Vec before{}, after{};
            nm_agent_get_com(a, nullptr, before.data());
            for (int j = 0; j < 24; j++) {
                step(w);
                require(w.rise_state(actor_id, s) && !s.ready && !s.supported,
                        "An unsupported body was declared standing");
            }
            nm_agent_get_com(a, nullptr, after.data());
            require(after[2] < before[2] - 2.4f, "A missing floor left an artificial get-up lift in the air");
            require(nm_agent_resume_standing(a, w.scene()) == 0,
                    "A falling actor was accepted as independently standing");
            w.cancel_rise(actor_id);
            require(w.rise_state(actor_id, s) && !s.active, "Cancelled get-up still drives the body");
            require(w.react(actor_id, sr2::engine::Reaction::dead, error) &&
                        nm_agent_resume_standing(a, w.scene()) == 0,
                    "Death allowed an interrupted recovery to restart");
            w.stop(actor_id);
            return;
        }
        step(w);
        require(w.rise_state(actor_id, s), "Lost the recovering body");
        Vec p{};
        nm_agent_get_part_transform(a, 0, p.data(), nullptr);
        max_step = std::max(max_step, length(sub(p, prev)));
        prev = p;
        lowest = std::min(lowest, p[2] - slope * p[0]);
        if (s.hip_height > .32f && s.hip_height < .73f)
            has_mid = true;
        if (low_crossing < 0 && s.hip_height >= .28f) low_crossing = i;
        if (high_crossing < 0 && s.hip_height >= .80f) high_crossing = i;
        if (clips && s.hip_height > lay_hip+.045f && s.hip_height < .85f) {
            const bool palm_load = ((nm_agent_get_part_contact(a,16) | nm_agent_get_part_contact(a,20)) & 0x0c) != 0;
            hand_steps = palm_load ? hand_steps+1 : 0;
            longest_hand = std::max(longest_hand,hand_steps);
            if (palm_load) highest_braced = std::max(highest_braced,s.hip_height);
        } else {
            hand_steps = 0;
        }
        if (s.hip_height < .55f)
            for (int k : {2, 5, 16, 20})
                hand_or_knee |= (nm_agent_get_part_contact(a, k) & 0x0c) != 0;
        if (s.balance_check && first_balance < 0)
            first_balance = i;
        if (shove && !shoved && first_balance >= 0 && !s.ready && i > first_balance + 2) {
            Vec chest{}, j{48.f, 193.f, -4.f};
            nm_agent_get_part_transform(a, 10, chest.data(), nullptr);
            require(nm_agent_apply_impulse(a, 10, chest.data(), j.data()) == 0,
                    "Cannot interrupt physical rise");
            shoved = true;
        }
        if (shoved && !s.upright)
            was_knocked = true;
        if (was_knocked && !s.balance_check)
            retried = true;
        if (s.ready) {
            ready = i;
            break;
        }
    }
    std::printf("Physical rise mode %d slope %.2f, hip %.3f -> %.3f, head %.3f, feet %.3f/%.3f, upright %.3f, "
                "supported %d, max hip step %.3f m, intermediate/limb %d/%d, perturbed %d/%d, independent "
                "balance/ready steps %d/%d.\n",
                int(placement), slope, lay_hip, s.hip_height, s.head_height, s.foot_height[0], s.foot_height[1],
                s.torso_up, s.supported, max_step, has_mid, hand_or_knee, shoved, was_knocked, first_balance,
                ready);
    if (clips) {
        std::printf("Loaded palm during lift: %d consecutive steps, highest supported pelvis %.3f m, 0.28 to 0.80 m in %.2f s.\n",
                    longest_hand,highest_braced,(high_crossing-low_crossing)/60.f);
        require(longest_hand >= 6 && highest_braced > .32f,
                "The character rose without keeping a hand in contact during the push");
        require(low_crossing >= 0 && high_crossing - low_crossing >= 36,
                "The pelvis jumped from seated to standing height");
        std::printf("Weight over feet at %.2f s, independently standing %.2f s later.\n",
                    standing_step / 60.f, (ready - standing_step) / 60.f);
        require(standing_step >= 0 && ready >= standing_step && ready - standing_step <= 54,
                "A character with the weight back on their feet was left recovering");
    }
    require(ready >= 0 && s.supported && s.stable && s.hip_height > .70f && s.head_height > 1.3f &&
                first_balance >= 0 && ready - first_balance >= 12,
            "The dynamic body did not reach independent supported standing");
    require(has_mid && hand_or_knee && max_step < .11f && lowest > .045f,
            "The physical getting-up path skipped ground support or warped the pelvis");
    require(!shove || (shoved && was_knocked && retried),
            "The get-up perturbation did not produce a new grounded attempt");
    require(w.stop(actor_id), "Cannot destroy the tested get-up body");
}
} // namespace

void verify_physical_rise(World& w, const Rig& rig, std::filesystem::path gta) {
    run(w, rig, Placement::upright, 0, 0, false, false);
    run(w, rig, Placement::prone, .4f, 0, false, false);
    run(w, rig, Placement::supine, -.85f, 0, false, false);
    run(w, rig, Placement::side, 1.1f, .085f, true, false);
    run(w, rig, Placement::prone, .7f, 0, false, true);
    if (std::filesystem::is_directory(gta)) gta /= L"GTAIV.exe";
    const auto path=gta.u8string();
    std::unique_ptr<NmVehicleExits,decltype(&nm_vehicle_exits_destroy)> clips(
        nm_vehicle_exits_open(reinterpret_cast<const char*>(path.c_str())), nm_vehicle_exits_destroy);
    require(bool(clips), "Could not read the installed ground-recovery assets");
    run(w, rig, Placement::prone, .9f, 0, false, false, clips.get());
    run(w, rig, Placement::supine, -1.4f, 0, false, false, clips.get());
    floor(w, 0, false);
}
