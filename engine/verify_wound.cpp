#include "delirium_world.hpp"
#include "rig.hpp"
#include "../host/player_contact.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

namespace {
using sr2::engine::World;
using sr2::pose::Rig;
using namespace sr2::player_contact;
using Frames = std::array<std::array<float, 7>, 21>;
constexpr sr2::engine::ActorId actor_id = 862;
constexpr double tick = 1.0 / 60.0;

void require(bool result, const char *message) {
    if (!result) throw std::runtime_error(message);
}
Vec pos(const float *frame) { return {frame[0], frame[1], frame[2]}; }
Vec world_point(const float *frame, Vec local) { return add(pos(frame), turn(basis(frame + 3), local)); }
Vec local_point(const float *frame, Vec point) { return unturn(basis(frame + 3), sub(point, pos(frame))); }
void step(World &world) {
    std::string error;
    unsigned advanced = 0;
    if (!world.advance(tick, error, &advanced)) throw std::runtime_error(error);
    require(advanced == 1, "Wound fixture missed its fixed tick");
}

std::vector<float> standing(const Rig &rig, float yaw) {
    auto frames = rig.bind_frames;
    const Vec hips = pos(frames.data() + 7 * rig.hips);
    const float z = std::sin(yaw * .5f), w = std::cos(yaw * .5f);
    const float c = std::cos(yaw), s = std::sin(yaw);
    for (std::size_t i = 0; i < frames.size(); i += 7) {
        const float *b = rig.bind_frames.data() + i;
        const Vec v = sub(pos(b), hips);
        frames[i] = 12.f + c * v[0] - s * v[1];
        frames[i + 1] = -8.f + s * v[0] + c * v[1];
        frames[i + 2] = .97f + v[2];
        frames[i + 3] = w * b[3] - z * b[4];
        frames[i + 4] = w * b[4] + z * b[3];
        frames[i + 5] = w * b[5] + z * b[6];
        frames[i + 6] = w * b[6] - z * b[5];
    }
    return frames;
}

struct Skeleton {
    explicit Skeleton(const Rig &rig) : local(rig.parents.size() * 4 + 3), frames(rig.parents.size() * 7) {}
    std::vector<float> local, frames;
    std::array<Vec, 2> palms{};

    void read(const World &world, const Rig &rig) {
        std::string error;
        const int hip = world.pose(actor_id, local, error);
        require(hip >= 0 &&
                    sr2::pose::world_frames(rig, local.data(), local.size(), hip, frames.data(), frames.size()),
                "Cannot reconstruct the moving SR2 skeleton");
        for (std::size_t i = 0; i < frames.size(); i += 7)
            sr2::pose::change_frame_basis(frames.data() + i, frames.data() + i);
        for (int side = 0; side < 2; ++side) {
            const auto palm = sr2::pose::palm_center(rig, frames, side == 0);
            require(palm.has_value(), "The fitted SR2 model is missing a palm marker");
            palms[side] = *palm;
        }
    }
};

struct Case {
    const char *name;
    int part;
    bool left, bump;
    float visible_offset; // difference between fitted collision and visible skinned surface
    float axial;          // position along a fitted capsule's half length
    bool posterior = false;
};
constexpr std::array cases{
    Case{"left thigh", 1, true, false, .015f, .10f},      Case{"left calf", 2, true, true, .006f, .10f},
    Case{"right thigh", 4, false, false, .018f, .10f},    Case{"right calf", 5, false, true, .004f, .10f},
    Case{"lower torso", 7, true, false, .032f, .10f},     Case{"upper chest", 10, false, true, .052f, .10f},
    Case{"left foot", 3, true, false, .010f, 0},          Case{"right foot", 6, false, false, .010f, 0},
    Case{"left upper arm", 14, true, false, .010f, .10f}, Case{"right forearm", 19, false, false, .018f, .10f}};

struct Surface {
    Vec point, normal;
};
Surface hit_surface(const World &world, NmAgent *actor, const Case &test, float yaw) {
    Frames shapes{};
    require(nm_agent_get_capsule_transforms(actor, shapes[0].data(), 21) == 21, "Cannot read wound collider");
    const auto &f = shapes[test.part];
    const auto axes = basis(f.data() + 3);
    Vec normal = normalize(add(mul(Vec{std::cos(yaw), std::sin(yaw), 0}, test.left ? -.8f : .8f),
                               mul(Vec{-std::sin(yaw), std::cos(yaw), 0}, .62f)));
    if (test.posterior) {
        const Vec right = normalize(sub(pos(shapes[18].data()), pos(shapes[14].data())));
        const Vec up = normalize(sub(pos(shapes[10].data()), pos(shapes[0].data())));
        normal = normalize(sub(mul(right, .35f), normalize(cross(up, right))));
    }
    Vec box{};
    const int shape = nm_agent_get_part_body(actor, test.part, nullptr, nullptr, box.data());
    if (shape == 2) {
        const auto direction = unturn(axes, normal);
        const auto index = std::max_element(direction.begin(), direction.end(),
                                            [](float a, float b) { return std::abs(a) < std::abs(b); }) -
                           direction.begin();
        normal = mul(axes[index], direction[index] < 0 ? -1.f : 1.f);
        return {add(pos(f.data()), mul(normal, box[index])), normal};
    }
    require(shape == 1, "Unknown wound collision shape");
    const auto size = world.capsules(actor_id)[test.part];
    const auto center = add(pos(f.data()), mul(axes[1], test.axial * size[1]));
    normal = normalize(sub(normal, mul(axes[1], dot(normal, axes[1]))));
    return {add(center, mul(normal, size[0])), normal};
}

struct Metrics {
    int first{-1}, landing{-1}, longest{}, streak{}, near_streak{}, longest_near{};
    std::vector<float> distances;
    float hip{}, speed{}, palm_error{}, attachment_error{};
    void measure(int i, float distance, float z, bool late) {
        constexpr float radius = .08f;
        if (distance <= radius) {
            if (first < 0) first = i;
            longest = std::max(longest, ++streak);
        } else
            streak = 0;
        near_streak = distance <= .12f ? near_streak + 1 : 0;
        longest_near = std::max(longest_near, near_streak);
        if (landing < 0 && z < .55f) landing = i;
        if (late) {
            distances.push_back(distance);
            hip = std::max(hip, z);
        }
    }
    float quantile(unsigned percent) const { return distances[distances.size() * percent / 100]; }
};

Metrics run_case(World &world, const Rig &rig, const Case &test, bool enabled) {
    const bool leg = test.part >= 1 && test.part <= 6;
    const float yaw = test.left ? .82f : -1.34f;
    const auto now = standing(rig, yaw);
    std::string error;
    if (!world.start(actor_id, {rig.parents, rig.parts, rig.bind_frames}, now, {}, 0,
                     sr2::engine::Reaction::balance, error))
        throw std::runtime_error(error);
    auto *actor = world.actor(actor_id);
    for (int i = 0; i < 75; ++i) step(world);
    Skeleton skin(rig);
    skin.read(world, rig);
    const Surface hit = hit_surface(world, actor, test, yaw);
    const auto found = std::find(rig.parts.begin(), rig.parts.end(), test.part);
    require(found != rig.parts.end(), "Missing visual wound bone");
    const auto bone = static_cast<std::size_t>(found - rig.parts.begin()) * 7;
    const auto *original = skin.frames.data() + bone;
    const Vec visible = add(hit.point, mul(hit.normal, test.visible_offset));
    const Vec offset = local_point(original, visible);
    const Vec local_normal = unturn(basis(original + 3), hit.normal);
    const Vec direction = mul(hit.normal, -1);
    const Vec impulse = mul(direction, 30);
    require(!nm_agent_apply_impulse(actor, test.part, hit.point.data(), impulse.data()) &&
                !nm_agent_task_shot_force(actor, world.scene(), "PISTOL_WEAPON", test.part, hit.point.data(),
                                          direction.data(), 180, 30),
            "Cannot dispatch the standing hit");
    constexpr float duration = 4.5f;
    if (enabled) {
        require(!nm_agent_set_wound_palms(actor, skin.palms[0].data(), skin.palms[1].data()) &&
                    !nm_agent_hold_wound(actor, world.scene(), test.part, visible.data(), hit.normal.data(),
                                         duration),
                "The fitted wound hold failed to start");
    }
    Metrics result;
    const int expected_hand = test.part >= 13 ? (test.left ? 20 : 16) : (test.left ? 16 : 20);
    Frames bodies{};
    for (int i = 1; i <= 258; ++i) {
        require(nm_agent_get_part_transforms(actor, bodies[0].data(), 21) == 21,
                "Cannot read physical wound frames");
        const auto *previous = skin.frames.data() + bone;
        const Vec mark = world_point(previous, offset);
        const Vec normal = turn(basis(previous + 3), local_normal);
        const auto local = local_point(bodies[test.part].data(), mark);
        if (enabled) {
            require(!nm_agent_set_wound_palms(actor, skin.palms[0].data(), skin.palms[1].data()) &&
                        !nm_agent_set_wound_target(actor, mark.data(), i % 2 ? normal.data() : nullptr),
                    "Moving the visual wound restarted or rejected the reach");
        }
        if (test.bump && i == 100) {
            const Vec push{18.f * std::cos(yaw), 18.f * std::sin(yaw), 0};
            require(!nm_agent_apply_impulse(actor, 10, bodies[10].data(), push.data()), "Torso bump failed");
        }
        step(world);
        skin.read(world, rig);
        require(nm_agent_get_part_transforms(actor, bodies[0].data(), 21) == 21, "Lost a wounded body");
        int hand = expected_hand;
        Vec sdk_mark{}, sdk_palm{};
        if (enabled) {
            int wounded = -1;
            require(nm_agent_wound_state(actor, &wounded, &hand, sdk_mark.data(), sdk_palm.data()) == 1 &&
                        wounded == test.part && (hand == 16 || hand == 20),
                    "Lost active wound or selected an invalid hand");
            if (leg || test.part >= 13) require(hand == expected_hand, "A limb wound used the wrong hand");
            result.attachment_error = std::max(
                result.attachment_error, length(sub(sdk_mark, world_point(bodies[test.part].data(), local))));
        }
        const Vec palm = skin.palms[hand == 16 ? 0 : 1];
        const Vec target = world_point(skin.frames.data() + bone, offset);
        // The posterior character's host admission lasts 2.5 s. Compare the
        // original mark during the active reach on both SDK paths.
        const bool measure_hold = test.posterior ? i >= 24 && i <= 132 : i >= 120;
        result.measure(i, length(sub(target, palm)), bodies[0][2], measure_hold);
        if (enabled) result.palm_error = std::max(result.palm_error, length(sub(palm, sdk_palm)));
        for (int part : {0, test.part, hand}) {
            Vec velocity{};
            require(!nm_agent_get_part_velocity(actor, part, velocity.data(), nullptr) && finite(velocity),
                    "The wounded body has a non-finite velocity");
            result.speed = std::max(result.speed, length(velocity));
        }
    }
    std::sort(result.distances.begin(), result.distances.end());
    std::printf("Wound %s, %s: first 8 cm tick %d, continuous ticks at 8/12 cm %d/%d, late median %.3f m, p90 "
                "%.3f m, hip %.3f m, floor tick %d\n",
                test.name, enabled ? "active" : "stock", result.first, result.longest, result.longest_near,
                result.quantile(50), result.quantile(90), result.hip, result.landing);
    if (enabled) {
        for (int i = 0; i < 14; ++i) step(world);
        require(!nm_agent_wound_state(actor, nullptr, nullptr, nullptr, nullptr),
                "Refreshing the wound incorrectly extended its lifetime");
        require(!nm_agent_hold_wound(actor, world.scene(), test.part, visible.data(), hit.normal.data(), 1.f) &&
                    !nm_agent_hold_wound(actor, nullptr, 0, nullptr, nullptr, 0) &&
                    !nm_agent_wound_state(actor, nullptr, nullptr, nullptr, nullptr),
                "Canceled wound retained its muscle constraints");
        require(!nm_agent_hold_wound(actor, world.scene(), test.part, visible.data(), hit.normal.data(), 1.f) &&
                    !nm_agent_task_shot_force(actor, world.scene(), "*", test.part, visible.data(),
                                              direction.data(), 165, 30) &&
                    !nm_agent_wound_state(actor, nullptr, nullptr, nullptr, nullptr),
                "A fresh hit retained the previous wound");
        require(!nm_agent_hold_wound(actor, world.scene(), test.part, visible.data(), hit.normal.data(), 1.f) &&
                    !nm_agent_set_dead(actor, 1) &&
                    !nm_agent_wound_state(actor, nullptr, nullptr, nullptr, nullptr),
                "A dead actor retained a living wound hold");
    }
    require(world.stop(actor_id), "Could not remove wound actor");
    return result;
}

struct ArmedResult {
    std::vector<float> angles, gaps, heights, chest_distance, facing, reach;
    float visual_angle_error{}, muzzle_error{};
    int simultaneous_ticks{}, longest{};
};

float percentile(std::vector<float> values, unsigned percent) {
    require(!values.empty(), "Missing articulated arm samples");
    std::sort(values.begin(), values.end());
    return values[values.size() * percent / 100];
}

float direction_angle(Vec a, Vec b) {
    return std::acos(std::clamp(dot(normalize(a), normalize(b)), -1.f, 1.f)) * 57.2957795f;
}

ArmedResult armed_case(World& world, const Rig& rig, int hand, int injury, bool late, bool enabled,
                       bool long_prop = false, bool target_behind = false) {
    constexpr float yaw = .47f;
    const bool left = hand == 16;
    const int other = left ? 20 : 16;
    const int start_tick = late ? 6 : 0;
    const Vec right{std::cos(yaw), std::sin(yaw), 0};
    const Vec facing{-right[1], right[0], 0};
    const Vec center = add(Vec{12.f, -8.f, 1.15f}, mul(facing, target_behind ? -5.f : 5.f));
    const auto now = standing(rig, yaw);
    std::string error;
    if (!world.start(actor_id, {rig.parents, rig.parts, rig.bind_frames}, now, {}, 0,
                     sr2::engine::Reaction::balance, error)) throw std::runtime_error(error);
    auto* actor = world.actor(actor_id);
    for (int i = 0; i < 75; ++i) step(world);
    Skeleton skin(rig);
    skin.read(world, rig);

    // Mount a virtual prop on this model's actual animated hand. Independently
    // reconstruct it from the returned SR2 bones on every subsequent step.
    const auto wrist = 7 * rig.palm_bones[left ? 0 : 1][0];
    const auto* original_hand = skin.frames.data() + wrist;
    const float side = left ? -1.f : 1.f;
    const Vec local_muzzle = long_prop ? Vec{side * .42f, .39f, -.57f} : Vec{side * .15f, .18f, -.17f};
    const Vec local_bore = normalize(long_prop ? Vec{side * .53f, .36f, -.77f} : Vec{side * .59f, .34f, -.74f});
    const Vec muzzle = world_point(original_hand, local_muzzle);
    const Vec bore = turn(basis(original_hand + 3), local_bore);
    auto start = [&](Vec target) {
        const auto* f = skin.frames.data() + wrist;
        require(!nm_agent_set_wound_palms(actor, skin.palms[0].data(), skin.palms[1].data()), "Cannot calibrate the gun hand");
        if (!world.begin_aim(actor_id, hand, world_point(f, local_muzzle),
                             turn(basis(f + 3), local_bore), target, error)) throw std::runtime_error(error);
    };
    if (enabled && !late) start(center);
    const auto mapped = [&](int part) {
        const auto it = std::find(rig.parts.begin(), rig.parts.end(), part);
        require(it != rig.parts.end(), "The fitted aiming character is missing a shoulder or chest");
        return 7 * static_cast<std::size_t>(it - rig.parts.begin());
    };
    const auto left_shoulder = mapped(14), right_shoulder = mapped(18), upper_chest = mapped(10);

    Vec mark{}, normal{};
    std::size_t wound_bone{};
    if (injury >= 0) {
        const bool on_left = injury == 1 || injury == 2 || injury == 14 || injury == 15;
        const Case wound{"armed", injury, on_left, false, .01f, .1f};
        const auto hit = hit_surface(world, actor, wound, yaw);
        const auto bone = std::find(rig.parts.begin(), rig.parts.end(), injury);
        require(bone != rig.parts.end(), "Missing armed wound bone");
        wound_bone = static_cast<std::size_t>(bone - rig.parts.begin()) * 7;
        const auto* f = skin.frames.data() + wound_bone;
        mark = local_point(f, hit.point);
        normal = unturn(basis(f + 3), hit.normal);
        const Vec incoming = mul(hit.normal, -1.f), push = mul(incoming, 24.f);
        require(!nm_agent_apply_impulse(actor, injury, hit.point.data(), push.data()) &&
                    !nm_agent_task_shot_force(actor, world.scene(), "*", injury, hit.point.data(),
                                              incoming.data(), 165.f, 24.f) &&
                    !nm_agent_set_wound_palms(actor, skin.palms[0].data(), skin.palms[1].data()) &&
                    !nm_agent_hold_wound(actor, world.scene(), injury, hit.point.data(), hit.normal.data(), 4.2f),
                "Cannot start the armed injury fixture");
    }
    ArmedResult result;
    for (int i = 0; i < 236; ++i) {
        Vec target = add(center, mul(right, 1.8f * std::sin(i * .024f)));
        target[2] += .35f * std::sin(i * .047f);
        if (late && enabled && i == start_tick) start(target);
        const bool active = enabled && i >= start_tick;
        if (active) require(world.aim_target(actor_id, target), "Moving aim target was lost");
        if (injury >= 0) {
            const auto* f = skin.frames.data() + wound_bone;
            const Vec moving = world_point(f, mark), outward = turn(basis(f + 3), normal);
            require(!nm_agent_set_wound_palms(actor, skin.palms[0].data(), skin.palms[1].data()) &&
                        !nm_agent_set_wound_target(actor, moving.data(), outward.data()), "Cannot track original wound");
        }
        if (i == 95 && injury >= 0) {
            Vec chest{};
            const Vec push = mul(right, 12.f);
            require(!nm_agent_get_part_transform(actor, 10, chest.data(), nullptr) &&
                        !nm_agent_apply_impulse(actor, 10, chest.data(), push.data()), "Armed torso bump failed");
        }
        step(world);
        skin.read(world, rig);
        sr2::engine::AimState state;
        require(world.aim_state(actor_id, state) == active, "Aim ownership crossed an inactive interval");
        if (active) {
            require(state.gun_hand == hand && state.wound_part == injury &&
                        state.wound_hand == (injury >= 0 ? other : -1) &&
                        state.withdrawn == (injury >= other - 3 && injury <= other),
                    "The prop and wound did not use independent physical arms");
        }
        if (i < 90) continue;
        const auto* f = skin.frames.data() + wrist;
        const Vec rendered_muzzle = world_point(f, local_muzzle), rendered_bore = turn(basis(f + 3), local_bore);
        const float degrees = direction_angle(rendered_bore, sub(target, rendered_muzzle));
        if (target_behind) {
            const Vec shoulder = pos(skin.frames.data() + (left ? left_shoulder : right_shoulder));
            const Vec right_axis = sub(pos(skin.frames.data() + right_shoulder), pos(skin.frames.data() + left_shoulder));
            const Vec up_axis = sub(pos(skin.frames.data() + upper_chest), pos(skin.frames.data() + rig.hips * 7));
            const Vec toward = normalize(sub(target, shoulder));
            result.facing.push_back(dot(normalize(cross(up_axis, right_axis)), toward));
            result.reach.push_back(dot(sub(pos(f), shoulder), toward));
        }
        result.angles.push_back(degrees);
        result.heights.push_back(skin.frames[7 * rig.hips + 2]);
        if (active) {
            result.visual_angle_error = std::max(result.visual_angle_error, direction_angle(rendered_bore, state.forward));
            result.muzzle_error = std::max(result.muzzle_error, length(sub(rendered_muzzle, state.muzzle)));
        }
        if (injury >= 0) {
            const Vec wound = world_point(skin.frames.data() + wound_bone, mark);
            const Vec free_palm = skin.palms[left ? 1 : 0];
            result.gaps.push_back(length(sub(free_palm, wound)));
            Vec chest{};
            require(!nm_agent_get_part_transform(actor, 10, chest.data(), nullptr), "Lost articulated chest");
            result.chest_distance.push_back(length(sub(free_palm, chest)));
            result.simultaneous_ticks = degrees < 25.f && result.gaps.back() < .15f ? result.simultaneous_ticks + 1 : 0;
            result.longest = std::max(result.longest, result.simultaneous_ticks);
        }
    }
    std::printf("Armed physical aim hand %d wound %d %s, target angle median/p90 %.1f/%.1f degrees, "
                "original wound gap %.3f m, hips %.3f m, simultaneous ticks %d, marker delta %.3f m\n",
                hand, injury, enabled ? "active" : "control", percentile(result.angles, 50), percentile(result.angles, 90),
                result.gaps.empty() ? 0.f : percentile(result.gaps, 50), percentile(result.heights, 50),
                result.longest, result.muzzle_error);
    if (enabled) {
        sr2::engine::AimState state;
        const Vec invalid{0.f, std::numeric_limits<float>::quiet_NaN(), 0.f};
        require(!world.aim_target(actor_id, invalid) && !world.begin_aim(actor_id, hand, muzzle, {}, center, error) &&
                    world.aim_state(actor_id, state) && finite(state.target), "Invalid input corrupted a live prop");
        world.stop_aim(actor_id);
        require(!world.aim_state(actor_id, state) && !world.aim_target(actor_id, center), "Released prop still aimed");
        if (injury >= 0) {
            int natural = -1;
            require(nm_agent_wound_state(actor, nullptr, &natural, nullptr, nullptr) == 1,
                    "Releasing the prop erased the independent wound");
            if (injury >= 1 && injury <= 6)
                require(natural == (injury <= 3 ? 16 : 20), "Releasing the prop did not free the ordinary wound hand");
        }
        start(center);
        if (late) {
            // Release and re-arm at a different time from the original wound.
            // The original 4.2 s hold ends at tick 252, even for late ownership.
            for (int n = 236; n < 250; ++n) step(world);
            require(nm_agent_wound_state(actor, nullptr, nullptr, nullptr, nullptr) == 1,
                    "Reserving the other hand shortened the wound lifetime");
            for (int n = 250; n < 254; ++n) step(world);
            require(!nm_agent_wound_state(actor, nullptr, nullptr, nullptr, nullptr) &&
                        world.aim_state(actor_id, state) && state.wound_hand == -1,
                    "Independent aim restarted the injury clock or expired with it");
        }
        require(!nm_agent_set_dead(actor, 1) && !world.aim_state(actor_id, state) &&
                    !world.begin_aim(actor_id, hand, muzzle, bore, center, error), "A dead character retained prop aim");
    }
    require(world.stop(actor_id), "Could not remove armed actor");
    return result;
}
void verify_wound_bump(World &world, const Rig &rig, int kind, bool armed) {
    const auto pose = standing(rig, 0);
    std::string error;
    if (!world.start(actor_id, {rig.parents, rig.parts, rig.bind_frames}, pose, {}, 0,
                     sr2::engine::Reaction::balance, error))
        throw std::runtime_error(error);
    auto *actor = world.actor(actor_id);
    for (int i = 0; i < 75; ++i) step(world);
    Vec chest{}, muzzle{}, origin{}, velocity{};
    const Vec forward{0, 1, 0};
    require(nm_agent_get_part_transform(actor, 10, chest.data(), nullptr) == 0 &&
                nm_agent_get_part_transform(actor, 20, muzzle.data(), nullptr) == 0 &&
                nm_agent_get_com(actor, origin.data(), velocity.data()) == 0,
            "Cannot sample the physical prop-contact fixture");
    const Vec target = add(muzzle, mul(forward, 5.f));
    if (armed && !world.begin_aim(actor_id, 20, muzzle, forward, target, error)) throw std::runtime_error(error);
    const Vec mark = add(chest, mul(forward, .12f));
    require(nm_agent_hold_wound(actor, world.scene(), 10, mark.data(), forward.data(), 4.f) == 0,
            "Cannot start the independent wound for a box contact");
    bool hit = false;
    for (int i = 0; i < 65 && !hit; ++i) {
        const std::array<float, 13> box{
            origin[0], origin[1] - 3.7f + 10.f * i / 60.f, .68f, 0, 0, 0, 1, 1.15f, 2.86f, .58f, 0, 10.f, 0};
        require(nm_world_set_boxes(world.scene(), box.data(), 1) == 0 &&
                    nm_world_set_box_kinds(world.scene(), &kind, 1) == 0,
                "Cannot submit the identified moving box");
        step(world);
        float damage = 0;
        int which = -1;
        const int reaction = nm_agent_car_hit(actor, world.scene(), 180.f, 5, 0, &damage, &which);
        require(reaction == 0 || (reaction == 1 && damage >= 1.f && which == 0),
                "The box failed to deliver its original bump reaction");
        hit = reaction == 1;
    }
    const bool held = nm_agent_wound_state(actor, nullptr, nullptr, nullptr, nullptr) == 1;
    require(hit && held == (armed && kind == NM_HIT_OBJECT),
            "The independent wound did not respect the armed object and vehicle contact distinction");
    require(world.stop(actor_id) && nm_world_set_boxes(world.scene(), nullptr, 0) == 0,
            "Cannot remove the contact fixture");
}

void verify_prop_roll(World &world, const Rig &rig) {
    const auto pose = standing(rig, .79f);
    std::string error;
    if (!world.start(actor_id, {rig.parents, rig.parts, rig.bind_frames}, pose, {}, 0,
                     sr2::engine::Reaction::balance, error))
        throw std::runtime_error(error);
    for (int i = 0; i < 75; ++i) step(world);
    auto *actor = world.actor(actor_id);
    Skeleton skin(rig);
    skin.read(world, rig);
    const auto wrist = 7 * rig.palm_bones[1][0];
    const auto *original = skin.frames.data() + wrist;
    const Vec bore_local = normalize({.53f, .36f, -.77f});
    Vec muzzle = world_point(original, {.42f, .39f, -.57f});
    Vec barrel = turn(basis(original + 3), bore_local);
    const Vec toward = normalize({-.72f, .69f, .06f});
    Vec target = add(muzzle, mul(toward, 5.f));
    if (!world.begin_aim(actor_id, 20, muzzle, barrel, target, error)) throw std::runtime_error(error);
    // Use a genuinely non-vertical, inverted transverse marker at admission.
    const Vec original_down = normalize(sub(Vec{0, 0, -1}, mul(barrel, -barrel[2])));
    require(world.aim_up(actor_id, original_down), "Cannot calibrate an inverted model's up axis");
    const Vec local_up = unturn(basis(original + 3), original_down);
    require(!world.aim_up(actor_id, barrel) && !world.aim_up(actor_id, {}),
            "A parallel or empty secondary axis replaced a valid fit");
    std::vector<float> levels, angles;
    for (int i = 0; i < 220; ++i) {
        if (i == 80) {
            Vec hip{};
            const Vec nudge{8, -3, 0};
            require(nm_agent_get_part_transform(actor, 0, hip.data(), nullptr) == 0 &&
                        nm_agent_apply_impulse(actor, 0, hip.data(), nudge.data()) == 0,
                    "Could not disturb the calibrated holder");
        }
        if (i >= 185) {
            const Vec high = add(muzzle, {.001f, .001f, 5.f});
            require(world.aim_target(actor_id, high), "Could not move the target through the vertical pole");
        }
        step(world);
        skin.read(world, rig);
        sr2::engine::AimState state;
        require(world.aim_state(actor_id, state) && state.has_up && finite(state.up) &&
                    std::abs(dot(state.up, state.forward)) < .002f,
                "The physical prop lost its true sight plane");
        const Vec visible = turn(basis(skin.frames.data() + wrist + 3), local_up);
        require(direction_angle(visible, state.up) < 1.f, "The rendered and physical prop rolls diverged");
        if (i >= 90 && i < 185) {
            const Vec horizon = normalize(sub(Vec{0, 0, 1}, mul(state.forward, state.forward[2])));
            levels.push_back(dot(state.up, horizon));
            angles.push_back(state.angle_degrees);
        }
    }
    std::printf("Inverted prop after physical turning, median up %.3f and bearing %.1f degrees.\n",
                percentile(levels, 50), percentile(angles, 50));
    require(percentile(levels, 50) > .50f && percentile(angles, 50) < 25.f,
            "The fitted model stayed inverted while pointing");
    require(nm_agent_prop_aim_up(actor, nullptr) == 0 && nm_agent_prop_aim_get_up(actor, nullptr) == 0,
            "Clearing the secondary axis retained the roll drive");
    require(world.stop(actor_id), "The calibrated prop owner was not released");
}

struct TravelResult {
    float distance{}, closest{std::numeric_limits<float>::infinity()};
    int upright{}, gripping{};
};

TravelResult travelling_wound(World &world, const Rig &rig, const Case &test, float speed) {
    constexpr float yaw = .62f;
    const auto pose = standing(rig, yaw);
    std::string error;
    if (!world.start(actor_id, {rig.parents, rig.parts, rig.bind_frames}, pose, {}, 0,
                     sr2::engine::Reaction::balance, error))
        throw std::runtime_error(error);
    for (int i = 0; i < 30; ++i) step(world);
    auto *actor = world.actor(actor_id);
    Frames bodies{};
    require(nm_agent_get_part_transforms(actor, bodies[0].data(), 21) == 21,
            "Cannot read the running target's pose");
    const Vec start = pos(bodies[0].data());
    const Vec right = sub(pos(bodies[18].data()), pos(bodies[14].data()));
    const Vec up = sub(pos(bodies[10].data()), start);
    Vec forward = cross(up, right);
    forward[2] = 0.f;
    forward = normalize(forward);
    const Vec incoming = mul(forward, speed);
    const auto hit = hit_surface(world, actor, test, yaw);
    const Vec direction = mul(hit.normal, -1);
    const Vec impulse = mul(direction, 50.f);
    require(nm_agent_apply_impulse(actor, test.part, hit.point.data(), impulse.data()) == 0 &&
                nm_agent_task_moving_shot(actor, world.scene(), "PISTOL_WEAPON", test.part, hit.point.data(),
                                          direction.data(), 180.f, 50.f, incoming.data()) == 1,
            "The measured runner did not start a moving shot reaction");
    Skeleton skin(rig);
    skin.read(world, rig);
    const Vec visible = add(hit.point, mul(hit.normal, test.visible_offset));
    require(nm_agent_set_wound_palms(actor, skin.palms[0].data(), skin.palms[1].data()) == 0 &&
                nm_agent_hold_wound(actor, world.scene(), test.part, visible.data(), hit.normal.data(), 2.3f) == 0,
            "Cannot start the wound reach during travel");
    TravelResult result;
    Vec pelvis{};
    for (int i = 0; i < 100; ++i) {
        step(world);
        require(nm_agent_get_part_transform(actor, 0, pelvis.data(), nullptr) == 0,
                "Cannot read the wounded runner's pelvis");
        if (pelvis[2] >= .67f && nm_agent_is_balancing(actor) == 1) {
            ++result.upright;
            result.distance = std::max(result.distance, dot(sub(pelvis, start), forward));
            Vec wound{}, palm{};
            if (nm_agent_wound_state(actor, nullptr, nullptr, wound.data(), palm.data()) == 1) {
                const float gap = length(sub(wound, palm));
                result.closest = std::min(result.closest, gap);
                result.gripping += gap <= .12f;
            }
        }
    }
    std::printf("Running %s shot at %.1f m/s: travelled %.2f m on the feet, %d upright ticks, "
                "%d gripping ticks, closest palm %.3f m.\n", test.name, speed, result.distance, result.upright,
                result.gripping, result.closest);
    require(world.stop(actor_id), "Cannot remove the wounded runner");
    return result;
}

void verify_travelling_wounds(World &world, const Rig &rig) {
    const auto torso = travelling_wound(world, rig, cases[4], 3.4f);
    const auto thigh = travelling_wound(world, rig, cases[0], 5.2f);
    require(torso.distance > 2.0f && torso.upright >= 85 && torso.gripping >= 65 &&
                thigh.distance > 1.45f && thigh.upright >= 80 && thigh.gripping >= 60,
            "A wounded runner failed to step and hold the wound while upright");
    constexpr Case rear{"upper back", 9, false, false, .025f, .10f, true};
    const auto back = travelling_wound(world, rig, rear, 3.4f);
    require(back.distance > 2.25f && back.upright >= 85 && back.closest < .33f,
            "A running target failed to keep its feet or reach toward the upper back");

    const auto pose = standing(rig, 0);
    std::string error;
    if (!world.start(actor_id, {rig.parents, rig.parts, rig.bind_frames}, pose, {}, 0,
                     sr2::engine::Reaction::balance, error))
        throw std::runtime_error(error);
    auto *actor = world.actor(actor_id);
    const auto hit = hit_surface(world, actor, cases[4], 0);
    const Vec direction = mul(hit.normal, -1);
    const Vec incoming{0, 3.4f, 0};
    require(nm_agent_task_moving_shot(actor, world.scene(), "SHOTGUN_WEAPON", cases[4].part, hit.point.data(),
                                      direction.data(), 180.f, 150.f, incoming.data()) == 0,
            "A heavy shot incorrectly used the travelling balance reaction");
    require(world.stop(actor_id), "Cannot remove the heavy shot fixture");
}
} // namespace

void verify_wound_contacts(sr2::engine::World &world, const sr2::pose::Rig &rig) {
    constexpr int road = 520;
    const float floor[]{-30, -45, 0, 55, -45, 0, 55, 28, 0, -30, 28, 0};
    const std::uint32_t triangles[]{0, 1, 2, 2, 3, 0};
    require(!nm_world_set_mesh(world.scene(), road, floor, 4, triangles, 2, nullptr),
            "Cannot install wound-test terrain");
    const auto stock_calf = run_case(world, rig, cases[1], false);
    for (const auto &test : cases) {
        const auto result = run_case(world, rig, test, true);
        require(result.attachment_error < .0003f && result.palm_error < .06f && result.speed < 13.f,
                "Wound attachment or articulated motion diverged");
        const bool leg = test.part >= 1 && test.part <= 6;
        if (leg) {
            require(result.landing > 0 && result.landing < 85 && result.hip < .55f,
                    "A leg hit missed its physical descent");
            require(result.first > 0 && result.first <= 90 && result.longest >= 55 &&
                        result.longest_near >= 110 && result.quantile(50) < .09f && result.quantile(90) < .13f,
                    "The grounded character failed to hold the original leg or foot mark");
        } else {
            require(result.first > 0 && result.longest >= 30 && result.longest_near >= 70 &&
                        result.quantile(50) < .10f && result.quantile(90) < .19f,
                    "The torso or opposite-arm reach failed to maintain visible contact");
        }
        if (test.part == 2)
            require(result.quantile(50) + .20f < stock_calf.quantile(50),
                    "The fitted hold failed to improve the stock calf response");
    }
    // Deep posterior points can sit beyond the stock elbow/shoulder limits.
    // Measure the actual mark using a generated pose and the same SDK shot.
    constexpr Case rear{"upper back", 9, false, false, .045f, .10f, true};
    const auto stock_back = run_case(world, rig, rear, false);
    const auto active_back = run_case(world, rig, rear, true);
    require(active_back.quantile(50) <= stock_back.quantile(50) + .025f &&
                active_back.quantile(90) <= stock_back.quantile(90) + .025f &&
                active_back.palm_error < .06f && active_back.attachment_error < .0003f,
            "Posterior reach moved away from the marked back surface");
    const auto passive = armed_case(world, rig, 20, -1, false, false);
    const auto ordinary = armed_case(world, rig, 20, -1, false, true);
    require(percentile(ordinary.angles, 90) < 15.f &&
                percentile(ordinary.angles, 50) + 25.f < percentile(passive.angles, 50) &&
                percentile(ordinary.heights, 50) > .85f, "A moving target did not drive the supported gun arm");
    for (const int hand : {16, 20}) {
        for (const int part : {9, 2, 5, 15, 19}) {
            const auto armed = armed_case(world, rig, hand, part, part == 5, true);
            require(armed.visual_angle_error < 1.0f && armed.muzzle_error < .065f,
                    "The reported prop separated from the rendered SR2 hand");
            const int free_hand = hand == 16 ? 20 : 16;
            const bool withdrew = part >= free_hand - 3 && part <= free_hand;
            if (part == 2 || part == 5) {
                require(percentile(armed.heights, 50) < .55f, "The armed leg injury prevented the physical fall");
                require(percentile(armed.angles, 50) < 22.f && percentile(armed.angles, 90) < 42.f &&
                            percentile(armed.gaps, 50) < .15f && armed.longest >= 75,
                        "The grounded arms did not maintain simultaneous aim and contact with the injured calf");
            } else {
                require(percentile(armed.angles, 50) < 18.f && percentile(armed.heights, 50) > .72f,
                        "An upper-body reaction lost balance or the virtual aiming target");
            }
            if (part == 9)
                require(percentile(armed.gaps, 50) < .15f && armed.longest >= 75,
                        "The independent torso wound arm did not reach while aiming");
            if (withdrew) {
                require(percentile(armed.chest_distance, 50) < .30f, "The occupied character did not withdraw its injured free arm");
            } else if (part >= 13) {
                require(percentile(armed.gaps, 50) < .20f && armed.longest >= 25,
                        "The free arm could not support the injured prop arm");
            }
        }
    }
    const auto longer = armed_case(world, rig, 20, 9, false, true, true);
    require(percentile(longer.angles, 90) < 12.f && longer.muzzle_error < .03f && longer.longest >= 60,
            "The longer prop's true off-axis muzzle did not follow its hand");
    for (const int part : {1, 4}) {
        const auto thigh = armed_case(world, rig, 20, part, false, true, part == 4);
        require(percentile(thigh.heights, 50) < .55f && percentile(thigh.gaps, 50) < .15f &&
                    percentile(thigh.angles, 50) < 24.f && thigh.longest >= 55,
                "The pistol or long prop lost the moving target during a supported thigh reach");
    }
    verify_wound_bump(world, rig, NM_HIT_OBJECT, true);
    verify_wound_bump(world, rig, NM_HIT_OBJECT, false);
    verify_wound_bump(world, rig, NM_HIT_CAR, true);
    const auto turned = armed_case(world, rig, 20, -1, false, true, true, true);
    std::printf("Standing away-facing prop handler, facing dot %.3f, forward wrist reach %.3f m.\n",
                percentile(turned.facing, 50), percentile(turned.reach, 50));
    require(percentile(turned.facing, 50) > .54f && percentile(turned.reach, 50) > .25f &&
                percentile(turned.angles, 50) < 22.f && percentile(turned.heights, 50) > .76f,
            "The balanced character did not turn to face the target and present the prop in front");
    verify_prop_roll(world,rig);
    verify_travelling_wounds(world, rig);
    require(!nm_world_set_mesh(world.scene(), road, nullptr, 0, nullptr, 0, nullptr),
            "Cannot remove wound-test terrain");
}
