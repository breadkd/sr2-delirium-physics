#include "delirium_world.hpp"
#include "rig.hpp"
#include "../host/player_contact.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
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
    require(!nm_world_set_mesh(world.scene(), road, nullptr, 0, nullptr, 0, nullptr),
            "Cannot remove wound-test terrain");
}
