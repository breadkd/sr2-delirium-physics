#include "armed_response.hpp"
#include "armed_recoil.hpp"
#include "armed_spread.hpp"
#include "delirium_world.hpp"
#include "ragdoll_host.hpp"

#include <algorithm>
#include <atomic>
#include <bit>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <numbers>

namespace sr2::armed_response {
namespace {
using native::Vec;
constexpr float max_aim_degrees = 28.f;
// Rendering can read this after a slot has been recycled. Publish both full
// handles together, and never hand the renderer a physics slot or SDK pointer.
std::array<std::atomic<std::uint64_t>, 4096> drawn{};

std::uint64_t draw_identity(std::uint32_t owner, std::uint32_t item) noexcept {
    return (static_cast<std::uint64_t>(owner) << 32) | item;
}

bool same_weapon(const armed_native::Weapon& a, const armed_native::Weapon& b) noexcept {
    return a.owner && a.owner == b.owner && a.target == b.target && a.item == b.item &&
           a.kind == b.kind && a.left == b.left;
}

void release_aim(const Response& response, engine::World& world) noexcept {
    world.stop_aim(response.weapon.owner);
    if (auto* actor = world.actor(response.weapon.owner)) nm_agent_set_attacker(actor, nullptr, 0);
    char line[112];
    std::snprintf(line, sizeof(line), "Delirium released gun arm owner=%08X shots=%u",
                  response.weapon.owner, response.shots);
    host_log(line);
}

void look_at_opponent(NmAgent* actor, const std::array<Vec,4>& game_bones) noexcept {
    if (!actor) return;
    if (game_bones.front() == game_bones.back()) {
        nm_agent_set_attacker(actor, nullptr, 0);
        return;
    }
    std::array<float,12> bones{};
    for (std::size_t i = 0; i < game_bones.size(); ++i) {
        const auto point = native::to_sdk(game_bones[i]);
        std::copy(point.begin(), point.end(), bones.begin() + 3*i);
    }
    // Supply the original shot and balance tasks with their opponent for head
    // tracking. The fitted prop task already owns the shooting arm.
    nm_agent_set_attacker(actor, bones.data(), 0);
}

struct ShotLine {
    Vec game_muzzle{}, muzzle{}, forward{}, up{};
    float distance{};
};

bool sighted(NmAgent* actor, const native::Ragdoll& doll, const armed_native::Weapon& weapon,
             const engine::AimState& aim, ShotLine& line) noexcept {
    if (!(aim.angle_degrees <= max_aim_degrees) || !native::finite(aim.muzzle) || !native::finite(aim.forward))
        return false;
    // The visible hand can lag the solver during a fall. Use the same gun tag
    // that SR2 renders and shoots from, and wait for both to face the player.
    Vec game_forward{}, game_up{};
    if (!armed_native::muzzle(doll, weapon, line.game_muzzle, game_forward, &game_up)) return false;
    line.muzzle = native::to_sdk(line.game_muzzle);
    line.forward = native::to_sdk(game_forward);
    line.up = native::to_sdk(game_up);
    const Vec delta = native::subtract(aim.target, line.muzzle);
    line.distance = std::hypot(delta[0], delta[1], delta[2]);
    if (!(line.distance > .05f && line.distance <= weapon.range)) return false;
    const float facing = pose::detail::dot(pose::detail::read3(delta.data()),
                                           pose::detail::read3(line.forward.data())) / line.distance;
    if (!(facing >= std::cos(max_aim_degrees * std::numbers::pi_v<float> / 180.f))) return false;
    Vec pelvis{}, chest{}, left{}, right{};
    if (!actor || nm_agent_get_part_transform(actor, 0, pelvis.data(), nullptr) < 0 ||
        nm_agent_get_part_transform(actor, 10, chest.data(), nullptr) < 0 ||
        nm_agent_get_joint(actor, 14, nullptr, left.data(), nullptr, nullptr, nullptr) <= 0 ||
        nm_agent_get_joint(actor, 18, nullptr, right.data(), nullptr, nullptr, nullptr) <= 0) return false;
    return torso_can_aim(pelvis, chest, left, right, aim.target, line.up);
}
}

bool draw_held_weapon(native::Object human) noexcept {
    if (!native::npc(human)) return false;
    const auto mode = human[0x595];
    if (mode != std::byte{1} && mode != std::byte{3}) return false;
    std::uint32_t owner;
    std::memcpy(&owner, human + 0x44, sizeof(owner));
    const auto identity = drawn[owner & 0xfff].load(std::memory_order_relaxed);
    if (!owner || identity >> 32 != owner) return false;
    native::Object item;
    std::memcpy(&item, human + 0x10cc, sizeof(item));
    if (!item) return false;
    std::uint32_t held;
    std::memcpy(&held, item + 0x44, sizeof(held));
    return held && identity == draw_identity(owner, held) && !native::dead({owner, human});
}

void stop(Response& response, engine::World& world) noexcept {
    auto identity = response.rising_item;
    if (response.weapon.owner) {
        identity = draw_identity(response.weapon.owner, response.weapon.item);
        release_aim(response, world);
    }
    if (!identity) return;
    drawn[(identity >> 32) & 0xfff].compare_exchange_strong(identity, 0, std::memory_order_relaxed);
    response = {};
}

void begin_rise(Response& response, engine::World& world) noexcept {
    if (!response.weapon.owner) return;
    const auto item = draw_identity(response.weapon.owner, response.weapon.item);
    release_aim(response, world);
    response = {};
    // The rising hand follows SR2's get-up pose with the same attached model.
    // The trigger and wound-hand reservation have already been released.
    response.rising_item = item;
}

void prepare(Response& response, engine::World& world, const native::Ragdoll& doll, bool eligible) {
    armed_native::Weapon held{};
    Vec player{};
    std::array<Vec,4> opponent{};
    if (!eligible || !armed_native::observe(doll, held, player, &opponent) || !native::finite(player)) {
        stop(response, world);
        return;
    }
    const Vec target = native::to_sdk(player);
    if (same_weapon(held, response.weapon) && world.aim_target(doll.owner, target)) {
        look_at_opponent(world.actor(doll.owner), opponent);
        return;
    }
    stop(response, world);
    Vec muzzle{}, forward{}, up{};
    if (!armed_native::muzzle(doll, held, muzzle, forward, &up)) return;
    std::string error;
    if (!world.begin_aim(doll.owner, held.left ? 16 : 20, native::to_sdk(muzzle),
                         native::to_sdk(forward), target, error)) return;
    if (!world.aim_up(doll.owner, native::to_sdk(up))) {
        world.stop_aim(doll.owner);
        return;
    }
    response.weapon = held;
    look_at_opponent(world.actor(doll.owner), opponent);
    drawn[held.owner & 0xfff].store(draw_identity(held.owner, held.item), std::memory_order_relaxed);
    // Give each takeover its own sequence without consuming SR2's gameplay RNG.
    static unsigned sequence{};
    response.random.seed(held.owner ^ std::rotl(held.item, 13) ^ (++sequence * 0x9e3779b9u));
    char line[200];
    std::snprintf(line, sizeof(line), "Delirium armed NPC owner=%08X target=%08X item=%08X kind=%d gun_hand=%d",
                  doll.owner, held.target, held.item, held.kind, held.left ? 16 : 20);
    host_log(line);
}

void shoot(Response& response, engine::World& world, const native::Ragdoll& doll, unsigned ticks,
           const float* game_head) {
    if (!response.weapon.owner || !ticks) return;
    engine::AimState aim{};
    if (!world.aim_state(doll.owner, aim)) {
        stop(response, world);
        return;
    }
    const unsigned previous = response.ticks;
    response.ticks += ticks;
    if (previous == 0 || (previous < 30 && response.ticks >= 30) || (previous < 90 && response.ticks >= 90)) {
        char line[205];
        std::snprintf(line, sizeof(line),
            "Delirium gun aim owner=%08X ticks=%u gun_hand=%d wound_hand=%d wound_part=%d palm_gap_m=%.3f aim_deg=%.1f",
            doll.owner, response.ticks, aim.gun_hand, aim.wound_hand, aim.wound_part,
            aim.wound_gap, aim.angle_degrees);
        host_log(line);
    }
    ShotLine shot{};
    auto* actor = world.actor(doll.owner);
    // Let the free arm reach its injury before the first recoil pushes the
    // shoulders apart. Allow a little movement while finishing a short burst.
    const bool holding = aim.wound_part < 0 || aim.withdrawn || (response.supporting_torso && aim.wound_gap <= .32f) ||
                         aim.wound_gap <= (response.cadence.remaining ? .28f : .22f);
    const bool aligned = holding && head_can_see(game_head, native::to_sdk(aim.target)) &&
                         sighted(actor, doll, response.weapon, aim, shot);
    if (!response.cadence.ready(ticks, aligned)) return;
    const auto& muzzle = shot.muzzle;
    const auto& forward = shot.forward;

    Vec hand_velocity{}, spin{}, center{}, body_velocity{};
    if (nm_agent_get_part_velocity(actor, aim.gun_hand, hand_velocity.data(), spin.data()) < 0 ||
        nm_agent_get_com(actor, center.data(), body_velocity.data()) < 0) return;
    const float cone = spread_degrees(forward, hand_velocity, body_velocity, spin);
    auto trial = response.random;
    const auto ray = spread_direction(forward, cone, trial);
    if (ray == Vec{}) return;
    Vec end{};
    for (int k = 0; k < 3; ++k) end[k] = muzzle[k] + ray[k] * shot.distance;
    if (!armed_native::fire(doll, response.weapon, shot.game_muzzle, native::to_sdk(end))) {
        response.cadence.blocked();
        return;
    }
    recoil(actor, aim.gun_hand, response.weapon.kind, forward, shot.up);
    const auto trigger = response.weapon.trigger;
    const bool automatic = trigger == armed_native::Trigger::burst || trigger == armed_native::Trigger::rapid ||
                           trigger == armed_native::Trigger::continuous;
    response.cadence.discharged(response.weapon.kind, automatic, response.weapon.refire,
        response.weapon.npc_refire_min, response.weapon.npc_refire_max, cone, trial);
    response.random = trial;
    ++response.shots;
    if (response.shots <= 10 || response.shots % 30 == 0) {
        char line[340];
        std::snprintf(line, sizeof(line),
            "Delirium return fire owner=%08X target=%08X item=%08X shot=%u gun_hand=%d wound_hand=%d "
            "wound_part=%d palm_gap_m=%.3f aim_deg=%.1f spread_deg=%.1f muzzle=(%.3f,%.3f,%.3f) ray=(%.4f,%.4f,%.4f)",
            doll.owner, response.weapon.target, response.weapon.item, response.shots, aim.gun_hand,
            aim.wound_hand, aim.wound_part, aim.wound_gap, aim.angle_degrees, cone,
            muzzle[0], muzzle[1], muzzle[2], ray[0], ray[1], ray[2]);
        host_log(line);
    }
}

} // namespace sr2::armed_response
