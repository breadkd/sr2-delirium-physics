#include "world_collision.hpp"
#include "animated_feet.hpp"
#include "player_contact.hpp"
#include "delirium_physics.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <vector>

namespace sr2 {
namespace {

using player_contact::Vec;
using player_contact::add;
using player_contact::sub;
using player_contact::mul;
using player_contact::dot;
using player_contact::cross;
using player_contact::normalize;
using player_contact::finite;
using Quat = std::array<float, 4>;
using Wall = std::array<float, 10>;
using MovingBox = std::array<float, 13>;
using Bytes = const std::byte *;
// Retail object type 0xA is an ejected shell casing. SR2 simulates the brass
// itself. It is too small to carry a character or trigger a whole-body hit.
constexpr unsigned brass_object_type = 0xAu;

Vec sdk_space(Vec v) {
    return {v[0], v[2], v[1]};
}

// The three arguments are the rotation matrix's columns. Select the largest
// component to avoid division by a tiny value near a half turn.
Quat quaternion(Vec x, Vec y, Vec z) {
    const std::array<float, 4> diagonals{1 + x[0] - y[1] - z[2], 1 - x[0] + y[1] - z[2],
                                         1 - x[0] - y[1] + z[2], 1 + x[0] + y[1] + z[2]};
    const auto largest = std::max_element(diagonals.begin(), diagonals.end());
    const float four_q = 2 * std::sqrt(std::max(*largest, 1.0e-8f));
    const float q = four_q * 0.25f;
    switch (largest - diagonals.begin()) {
    case 0:
        return {q, (y[0] + x[1]) / four_q, (z[0] + x[2]) / four_q, (y[2] - z[1]) / four_q};
    case 1:
        return {(y[0] + x[1]) / four_q, q, (z[1] + y[2]) / four_q, (z[0] - x[2]) / four_q};
    case 2:
        return {(z[0] + x[2]) / four_q, (z[1] + y[2]) / four_q, q, (x[1] - y[0]) / four_q};
    default:
        return {(y[2] - z[1]) / four_q, (z[0] - x[2]) / four_q, (x[1] - y[0]) / four_q, q};
    }
}

template <class T> T field(Bytes data, std::size_t offset) {
    T result;
    std::memcpy(&result, data + offset, sizeof(result));
    return result;
}

// Addresses apply to the executable selected by check_game_build.
Bytes at(HMODULE image, std::uintptr_t preferred_va) {
    return reinterpret_cast<Bytes>(image) + (preferred_va - 0x400000);
}

float water_surface(HMODULE game, Vec position) noexcept {
    // The game's rigid-body water callback at 0x720024 supplies the centre of
    // mass on the stack, a surface-height output in EAX, and tests AL.
    const float *point = position.data();
    float surface = 0;
    float *surface_address = &surface;
    const auto sample = at(game, 0x728800);
    unsigned char found;
    __asm {
        mov eax, surface_address
        mov edx, point
        push edx
        call sample
        add esp, 4
        mov found, al
    }
    return found && std::isfinite(surface) ? surface : std::numeric_limits<float>::quiet_NaN();
}

struct Query {
    Vec from;
    Vec to;
    float radius;
    const void *shape;
    float orientation[9];
    std::uint32_t filters[2];
    std::uint32_t layer;
    std::uint32_t mode;
    std::uint32_t flags;
};
struct Hit {
    Vec position;
    Vec interpolated;
    Vec normal;
    float fraction;
    std::uint32_t owner, part, key, reserved, material;
};
struct HitList {
    Hit *data;
    std::int32_t count;
    std::uint32_t capacity;
};
static_assert(sizeof(Query) == 0x58 && offsetof(Query, layer) == 0x4c);
static_assert(sizeof(Hit) == 0x3c && offsetof(Hit, normal) == 0x18 && offsetof(Hit, owner) == 0x28);
static_assert(sizeof(HitList) == 12);

struct Platform {
    std::uint32_t owner;
    MovingBox geometry;
    Vec spin;
    std::int32_t kind;
};

bool matches_vehicle_launch(const Platform &platform, Vec position, Vec velocity, float speed_limit) {
    if (platform.kind != NM_HIT_CAR)
        return false;
    const auto &b = platform.geometry;
    const Vec car_velocity{b[10], b[11], b[12]};
    const float speed = player_contact::length(car_velocity);
    if (speed <= speed_limit || dot(velocity, car_velocity) < .5f * speed * player_contact::length(velocity))
        return false;
    const auto local = player_contact::unturn(player_contact::basis(b.data() + 3), sub(position, {b[0], b[1], b[2]}));
    // Allow for the pedestrian's radius and separation during the native tick.
    constexpr float clearance = .75f;
    return std::abs(local[0]) <= b[7] + clearance && std::abs(local[1]) <= b[8] + clearance &&
           std::abs(local[2]) <= b[9] + clearance;
}

struct BoxSlot {
    Platform last{};
    float absent_seconds = 0;
    bool present = false;
    Vec approach{}; // Observed chassis movement before a possible abrupt stop.
};

// The SDK retains a contact's box index for eight 60 Hz ticks. Removing or
// inserting a nearby traffic car must not shift another car into that index.
// Retired slots keep their class and last velocity for delayed hit reporting.
void assign_boxes(std::vector<BoxSlot> &slots, std::span<const Platform> platforms, float elapsed) {
    for (auto &slot : slots) {
        slot.present = false;
        if (slot.last.owner)
            slot.absent_seconds += elapsed;
    }
    for (const auto &platform : platforms) {
        auto slot = std::find_if(slots.begin(), slots.end(),
                                 [&](const BoxSlot &s) { return s.last.owner == platform.owner; });
        if (slot == slots.end())
            continue;
        Vec approach{};
        if (platform.kind == NM_HIT_CAR && elapsed > .001f && slot->absent_seconds <= elapsed) {
            const auto &a = slot->last.geometry;
            const auto &b = platform.geometry;
            const Vec prior{a[10], a[11], a[12]};
            const auto move = sub({b[0], b[1], b[2]}, {a[0], a[1], a[2]});
            const float speed = player_contact::length(prior);
            if (speed > .45f && dot(move, prior) > 0.f && player_contact::length(move) <= .10f + 1.5f * speed * elapsed)
                approach = mul(move, 1.f / elapsed);
        }
        *slot = {platform, 0, true, approach};
    }
    for (auto &slot : slots) {
        if (slot.absent_seconds > 1.0f)
            slot = {};
    }
    for (const auto &platform : platforms) {
        if (std::any_of(slots.begin(), slots.end(),
                        [&](const BoxSlot &s) { return s.last.owner == platform.owner; }))
            continue;
        const auto slot =
            std::find_if(slots.begin(), slots.end(), [](const BoxSlot &s) { return !s.last.owner; });
        if (slot == slots.end())
            slots.push_back({platform, 0, true});
        else
            *slot = {platform, 0, true};
    }
    while (!slots.empty() && !slots.back().last.owner)
        slots.pop_back();
}

Bytes object_for(HMODULE game, std::uint32_t owner) {
    if (!owner)
        return nullptr;
    const auto object = field<Bytes>(at(game, 0x2149c64), (owner & 0xfffu) * 16);
    return object && field<std::uint32_t>(object, 0x44) == owner ? object : nullptr;
}

struct PlayerPose {
    std::uint32_t owner{};
    Bytes shape{}, human{};
    Vec root{};
    std::array<player_contact::Capsule, 8> capsules{};
    unsigned count{};
    player_contact::FootShapes feet;
};

struct CharacterTransform {
    player_contact::Basis basis;
    Vec origin;
    Vec world(Vec p) const { return sdk_space(add(origin, player_contact::turn(basis, p))); }
};

player_contact::FootPalette foot_palette(HMODULE game, Bytes player) {
    using player_contact::FootPalette;
    const auto animation = field<Bytes>(player, 0x5e0);
    const int handle = animation ? field<int>(animation, 0) : -1;
    if (handle < 0)
        return {};
    const auto instance = at(game, 0x340d240) + (handle % 190) * 0x5e8;
    const auto asset = field<Bytes>(instance, 0x18), layout = field<Bytes>(instance, 0x228),
               model = field<Bytes>(instance, 4);
    if (!asset || !layout || !model || (field<unsigned>(asset, 0x20) & 3) != 3)
        return {};
    const auto records = field<Bytes>(asset, 0x38), buffer = field<Bytes>(asset, 0x44);
    const auto bytes = field<unsigned>(asset, 0x40);
    const int total = field<int>(asset, 0x24), count = field<int>(layout, 4);
    if (!records || !buffer || count <= 0 || count > total || total > 128)
        return {};
    const auto base = reinterpret_cast<std::uintptr_t>(buffer);
    const auto inside = [&](Bytes p, std::size_t needed) {
        const auto addr = reinterpret_cast<std::uintptr_t>(p);
        return addr >= base && addr - base <= bytes && needed <= bytes - (addr - base);
    };
    if (!inside(records, 36 * total))
        return {};
    FootPalette sample{};
    sample.rig = {reinterpret_cast<std::uintptr_t>(animation), reinterpret_cast<std::uintptr_t>(asset),
                  reinterpret_cast<std::uintptr_t>(layout), base, handle};
    sample.origin = field<Vec>(player, 0x14);
    sample.axes = field<player_contact::Basis>(player, 0x20);
    if (!finite(sample.origin) || !finite(sample.axes[0]) || !finite(sample.axes[1]) || !finite(sample.axes[2]) ||
        std::abs(dot(sample.axes[0], cross(sample.axes[1], sample.axes[2])) - 1.f) > .12f)
        return {};
    // The player's native IK cache is populated by asset name. Check the
    // names, parent chains and both directions of the current LOD map before
    // sampling the 0x30-byte model palette used by rig_bone_transform.
    constexpr std::array names{"L-Calf", "L-Foot", "L-Toe0", "R-Calf", "R-Foot", "R-Toe0"};
    constexpr std::array offsets{0xceau, 0x806u, 0x804u, 0xcecu, 0x80au, 0x808u};
    int parent = -1;
    for (std::size_t k = 0; k < names.size(); ++k) {
        const auto chars = std::strlen(names[k]) + 1;
        const auto named = [&](int bone) {
            if (bone < 0 || bone >= total)
                return false;
            const auto name = field<Bytes>(records, 36 * bone);
            return inside(name, chars) && !_strnicmp(reinterpret_cast<const char *>(name), names[k], chars);
        };
        int bone = field<short>(player, offsets[k]);
        if (!named(bone)) {
            // A streamed player customization can publish its rig before the
            // separate native IK name cache has been refreshed.
            for (bone = 0; bone < total && !named(bone); ++bone) {}
        }
        if (bone == total || (k % 3 && field<int>(records, 36 * bone + 28) != parent))
            return {};
        parent = bone;
        const short compact = field<short>(layout, 0x108 + 2 * bone);
        if (compact < 0 || compact >= count || field<short>(layout, 8 + 2 * compact) != bone)
            return {};
        sample.rig.compact[k] = compact;
        sample.local[k] = field<Vec>(model, 0x30 * compact + 0x24);
        if (!finite(sample.local[k]) || dot(sample.local[k], sample.local[k]) > 6.25f)
            return {};
    }
    return sample;
}

// The game's on-foot shape builder (0x7339F0) makes compound lists of
// hkpCapsuleShape. Its inspector at 0x704A90 also handles spheres and
// translations. Read the actual selected pose and its enabled child shapes.
bool read_capsules(Bytes shape, const CharacterTransform &transform, Vec offset, PlayerPose &pose,
                   int depth) {
    if (!shape || depth > 3)
        return false;
    const auto type = field<unsigned>(shape, 0x0c);
    if (type == 10) {
        const auto children = field<Bytes>(shape, 0x18);
        const int count = field<int>(shape, 0x1c);
        if (!children || count < 1 || count > static_cast<int>(pose.capsules.size()))
            return false;
        const auto enabled = field<std::uint32_t>(shape, 0x50);
        for (int i = 0; i < count; ++i) {
            if ((enabled & (1u << i)) && field<unsigned>(children, i * 16 + 4) != 0x8002e &&
                !read_capsules(field<Bytes>(children, i * 16), transform, offset, pose, depth + 1))
                return false;
        }
        return true;
    }
    if (type == 12)
        return read_capsules(field<Bytes>(shape, 0x18), transform, add(offset, field<Vec>(shape, 0x20)),
                             pose, depth + 1);
    if ((type != 2 && type != 6) || pose.count >= pose.capsules.size())
        return false;
    const float radius = field<float>(shape, 0x10);
    const Vec a = type == 2 ? offset : add(offset, field<Vec>(shape, 0x20));
    const Vec b = type == 2 ? offset : add(offset, field<Vec>(shape, 0x30));
    if (!(radius > 0.f && radius < 2.f) || !finite(a) || !finite(b))
        return false;
    pose.capsules[pose.count++] = {transform.world(a), transform.world(b), radius};
    return true;
}

PlayerPose moving_player(HMODULE game, const void *world) {
    const auto player = field<Bytes>(at(game, 0x21703d4), 0);
    if (!player || field<unsigned>(player, 0x4c) != 1 || field<unsigned char>(player, 0x595) != 0)
        return {};
    const auto owner = field<std::uint32_t>(player, 0x44);
    if (!owner || object_for(game, owner) != player)
        return {};
    const auto on_foot = at(game, 0x95f500);
    unsigned char on_foot_result;
    __asm {
        mov eax, player
        call on_foot
        mov on_foot_result, al
    }
    if (!on_foot_result) return {};
    const auto controller = field<Bytes>(player, 0x570);
    const auto phantom = controller ? field<Bytes>(controller, 0x10) : nullptr;
    if (!phantom || field<Bytes>(phantom, 8) != world || field<unsigned>(phantom, 0x2c) == 0x8002e)
        return {};
    // hk_character_shape_phantom::vf17 (0x72A645..0x72A666) commits THIS
    // Havok transform. The shape at +0x10 is also used for its own broad phase.
    const CharacterTransform transform{
        {field<Vec>(phantom, 0xa0), field<Vec>(phantom, 0xb0), field<Vec>(phantom, 0xc0)},
        field<Vec>(phantom, 0xd0)};
    if (!finite(transform.origin) || !finite(transform.basis[0]) || !finite(transform.basis[1]) ||
        !finite(transform.basis[2]) ||
        std::abs(dot(transform.basis[0], cross(transform.basis[1], transform.basis[2])) - 1.f) > .04f)
        return {};
    PlayerPose pose{};
    pose.owner = owner;
    pose.human = player;
    pose.root = sdk_space(transform.origin);
    pose.shape = field<Bytes>(phantom, 0x10);
    if (!read_capsules(pose.shape, transform, {}, pose, 0))
        pose.count = 0;
    return pose;
}

bool continuous(const PlayerPose &before, const PlayerPose &after, float seconds) {
    if (!after.count || before.owner != after.owner || before.count != after.count ||
        before.shape != after.shape || !(seconds > 0.f && seconds <= .15f))
        return false;
    // A load, warp or hard root correction is discontinuous. It never turns
    // into the collision speed of a walking player on the following tick.
    const float max_travel = std::max(.35f, 15.f * seconds);
    for (unsigned i = 0; i < after.count; ++i) {
        const auto &a = before.capsules[i];
        const auto &b = after.capsules[i];
        if (std::abs(a.radius - b.radius) > .002f || player_contact::length(sub(a.a, b.a)) > max_travel ||
            player_contact::length(sub(a.b, b.b)) > max_travel)
            return false;
    }
    return true;
}

Vec nearby_support(NmWorld *world, const player_contact::Body &body) {
    Vec bottom = body.center;
    if (body.box == Vec{}) {
        if (std::abs(body.axes[1][2]) > 1.e-6f)
            bottom = sub(bottom, mul(body.axes[1], std::copysign(body.half, body.axes[1][2])));
        bottom[2] -= body.radius;
    } else {
        for (int k = 0; k < 3; ++k)
            if (std::abs(body.axes[k][2]) > 1.e-6f)
                bottom = sub(bottom, mul(body.axes[k], std::copysign(body.box[k], body.axes[k][2])));
    }
    // The static mesh query returns the upward face under the fitted shape's
    // lowest point. The floor can be up to 5 cm below or 10 cm inside it.
    Vec from = bottom;
    from[2] += .11f;
    constexpr Vec down{0, 0, -1};
    Vec normal{};
    float distance = 0;
    return nm_world_raycast(world, from.data(), down.data(), .16f, &distance, normal.data()) == 1 &&
                   normal[2] > .5f
               ? normalize(normal)
               : Vec{};
}

PlayerTouch body_contact(NmWorld *world, NmAgent *agent, std::span<const std::array<float, 2>> capsules,
                         const PlayerPose &previous, const PlayerPose &current, float seconds) {
    PlayerTouch report{};
    if (!world || !agent || capsules.size() != 21 || !continuous(previous, current, seconds))
        return report;
    Vec com{}, speed{};
    if (nm_agent_get_com(agent, com.data(), speed.data()) < 0 || !finite(com) || !finite(speed))
        return report;
    const float reach = 3.5f + seconds * player_contact::length(speed);
    const auto &first = current.capsules[0];
    const Vec difference = sub(com, player_contact::mix(first.a, first.b, .5f));
    if (dot(difference, difference) > reach * reach)
        return report;
    const bool parked = nm_agent_is_resting(agent, world) == 1 || nm_agent_is_awake(agent) == 0;
    const bool use_feet = previous.feet.present && current.feet.continuous;
    if (parked && !use_feet &&
        std::equal(current.capsules.begin(), current.capsules.begin() + current.count,
                   previous.capsules.begin(), [](const auto &a, const auto &b) {
                       return a.a == b.a && a.b == b.b;
                   }))
        return report;
    std::array<float, 21 * 7> frames{};
    if (nm_agent_get_capsule_transforms(agent, frames.data(), 21) != 21)
        return report;
    float largest_impulse = 0;
    for (int part = 0; part < 21; ++part) {
        const auto *frame = frames.data() + 7 * part;
        player_contact::Body body{};
        body.center = {frame[0], frame[1], frame[2]};
        body.axes = player_contact::basis(frame + 3);
        body.radius = capsules[part][0];
        body.half = capsules[part][1];
        if ((!parked &&
             nm_agent_get_part_velocity(agent, part, body.velocity.data(), body.spin.data()) < 0) ||
            nm_agent_get_part_body(agent, part, &body.mass, body.inertia.data(), body.box.data()) < 1)
            continue;
        if (!finite(body.center) || !finite(body.axes[0]) || !finite(body.axes[1]) || !finite(body.axes[2]) ||
            !finite(body.velocity) || !finite(body.spin) || !finite(body.box) || !finite(body.inertia) ||
            !(body.radius >= 0.f && body.half >= 0.f && body.mass > 0.f))
            continue;
        const int flags = nm_agent_get_part_contact(agent, part);
        Vec support = flags > 0 && (flags & 0x40) ? Vec{0, 0, 1} : Vec{};
        bool checked_support = support != Vec{};
        player_contact::Contact best{};
        const char *best_source = "controller";
        constexpr std::array sources{"left-shoe", "left-shin", "right-shoe", "right-shin"};
        const unsigned shapes = current.count + (use_feet ? static_cast<unsigned>(sources.size()) : 0u);
        for (unsigned i = 0; i < shapes; ++i) {
            const bool foot = i >= current.count;
            const auto &a = foot ? previous.feet.shapes[i - current.count] : previous.capsules[i];
            const auto &b = foot ? current.feet.shapes[i - current.count] : current.capsules[i];
            auto contact = player_contact::sweep(a, b, body, seconds, support, foot);
            if (!checked_support && contact.impulse > 0 && contact.normal[2] < 0) {
                checked_support = true;
                support = nearby_support(world, body);
                if (support != Vec{})
                    contact = player_contact::sweep(a, b, body, seconds, support, foot);
            }
            if (contact.impulse > best.impulse) {
                best = contact;
                best_source = foot ? sources[i - current.count] : "controller";
            }
        }
        if (!(best.impulse > 0.f) || !std::isfinite(best.impulse))
            continue;
        const Vec impulse = mul(best.normal, best.impulse);
        if (nm_agent_apply_impulse(agent, part, best.at.data(), impulse.data()) < 0)
            continue;
        report.impulse += best.impulse;
        if (best.impulse > largest_impulse) {
            largest_impulse = best.impulse;
            report.player = current.owner;
            report.part = part;
            report.speed = best.player_speed;
            report.closing_speed = best.closing;
            report.penetration = best.depth;
            report.source = best_source;
        }
    }
    return report;
}

bool near_any_actor(Vec position, std::span<const CollisionFocus> actors, float radius) {
    return std::any_of(actors.begin(), actors.end(), [&](const auto &focus) {
        const auto delta = sub(focus.position, position);
        return dot(delta, delta) <= radius * radius;
    });
}

Bytes dynamic_body(HMODULE game, Bytes object, unsigned type) {
    Bytes body = nullptr;
    if (type == 5 && field<unsigned char>(object, 0x84d8) == 1) {
        body = field<Bytes>(object, 0x554);
    } else {
        const int index = field<int>(object, 0x7c);
        if (index >= 0 && index < 5000)
            body = field<Bytes>(at(game, 0x28f25c0), index * 24);
    }
    if (!body || !field<Bytes>(body, 8) || field<unsigned>(body, 0x2c) == 0x8002e)
        return nullptr;
    const auto motion = field<unsigned char>(body, 0xd8);
    return motion && motion < 7 ? body : nullptr;
}

bool small_loose_item(unsigned type, Vec half, Vec velocity, Vec angular) {
    // A resting mesh item a few centimetres long cannot support the ragdoll.
    // Sending it as a kinematic platform can give it a whole-body hit reaction.
    const float radius = player_contact::length(half);
    return type == 2 && radius < .075f &&
           player_contact::length(velocity) + radius * player_contact::length(angular) < .5f;
}

std::vector<Platform> moving_platforms(HMODULE game, std::span<const CollisionFocus> actors) {
    std::vector<Platform> platforms;
    const auto player = field<Bytes>(at(game, 0x21703d4), 0);
    const auto player_vehicle = player ? field<std::uint32_t>(player, 0xd74) : 0;
    if (actors.empty() && !player_vehicle)
        return platforms;
    const auto objects = at(game, 0x2149c64);
    // The player's car can come to a stop in the same tick that its first
    // victim ragdolls. Sample it before there is a character to focus on.
    const unsigned first = actors.empty() ? player_vehicle & 0xfffu : 0;
    const unsigned last = actors.empty() ? first + 1 : 4096;
    for (unsigned slot = first; slot < last; ++slot) {
        const auto object = field<Bytes>(objects, slot * 16);
        // vehicles_update (0xAE3CD4) skips native objects with any of these
        // transition/deactivation flags set before it reads the physics vehicle.
        if (!object || (field<unsigned>(object, 0x80) & 0x0bu))
            continue;
        const auto owner = field<std::uint32_t>(object, 0x44);
        const auto type = field<unsigned>(object, 0x4c);
        if ((owner & 0xfffu) != slot || type == 1 || type == brass_object_type)
            continue;
        if (owner != player_vehicle && !near_any_actor(field<Vec>(object, 0x14), actors, 30.0f))
            continue;
        const auto body = dynamic_body(game, object, type);
        if (!body)
            continue;
        Vec lo{}, hi{};
        if (!body_local_bounds(body, lo, hi))
            continue;
        const auto half = sdk_space(mul(sub(hi, lo), 0.5f));
        if (!finite(half) || *std::min_element(half.begin(), half.end()) <= 0 ||
            *std::max_element(half.begin(), half.end()) > 25)
            continue;
        const auto local_center = mul(add(hi, lo), 0.5f);
        const Vec x = field<Vec>(body, 0xe0), y = field<Vec>(body, 0xf0), z = field<Vec>(body, 0x100);
        const Vec origin = field<Vec>(body, 0x110);
        const Vec center =
            add(origin, add(mul(x, local_center[0]), add(mul(y, local_center[1]), mul(z, local_center[2]))));
        const Vec angular = field<Vec>(body, 0x1b0), linear = field<Vec>(body, 0x1a0);
        const Vec com = field<Vec>(body, 0x130);
        if (!finite(center) || !finite(linear) || !finite(angular) || !finite(com) ||
            std::abs(dot(x, cross(y, z)) - 1.0f) > 0.05f)
            continue;
        const Vec p = sdk_space(center);
        const Vec velocity = sdk_space(add(linear, cross(angular, sub(center, com))));
        if (small_loose_item(type, half, velocity, angular))
            continue;
        const auto q = quaternion(sdk_space(x), sdk_space(z), sdk_space(y));
        platforms.push_back({owner,
                             {p[0], p[1], p[2], q[0], q[1], q[2], q[3], half[0], half[1], half[2],
                              velocity[0], velocity[1], velocity[2]},
                             mul(sdk_space(angular), -1),
                             type == 5 ? NM_HIT_CAR : NM_HIT_OBJECT});
    }
    return platforms;
}

struct CastCounts {
    unsigned rays = 0, raw = 0, excluded = 0, invalid = 0, back = 0, off_ray = 0, selected = 0;
};

enum class StaticSurface { any, floor, wall };

struct Sampler {
    HMODULE game;
    const std::set<std::uint32_t> &excluded;
    CastCounts &counts;
    StaticSurface surface = StaticSurface::any;

    std::optional<Hit> operator()(Vec from, Vec to) const {
        Query query{};
        query.from = from;
        query.to = to;
        query.layer = 0x5d; // Layer used by the game's ragdoll limb probe.
        query.mode = 1;     // Request every hit so an excluded body cannot hide the floor.
        std::array<Hit, 8> inline_hits{};
        HitList hits{inline_hits.data(), 0, 0x80000008u};
        const auto cast = at(game, 0x6fa330);
        Query *request = &query;
        HitList *output = &hits;
        // SR2's cast passes the request in ECX and leaves both arguments on
        // the caller's stack. This differs from a Microsoft thiscall.
        __asm {
            mov ecx, request
            mov edx, output
            mov eax, cast
            push 1
            push edx
            call eax
            add esp, 8
        }
        ++counts.rays;
        counts.raw += hits.count;
        std::optional<Hit> nearest;
        const Vec ray = sub(to, from);
        const float minimum_projection = surface == StaticSurface::any ? 0.45f * player_contact::length(ray) :
                                         surface == StaticSurface::wall ? 0.0001f : 0.015f;
        for (int i = 0; i < hits.count; ++i) {
            const Hit &hit = hits.data[i];
            if (excluded.contains(hit.owner)) {
                ++counts.excluded;
                continue;
            }
            const auto object = object_for(game, hit.owner);
            const auto type = object ? field<unsigned>(object, 0x4c) : 0;
            // Dynamic and keyframed bodies stay out of every static patch,
            // including ones whose bounds could not be submitted this tick.
            if (type == 1 || type == 5 || type == brass_object_type || (object && dynamic_body(game, object, type)) ||
                (surface == StaticSurface::floor && hit.normal[1] < 0.45f) ||
                (surface == StaticSurface::wall && std::abs(hit.normal[1]) >= 0.45f)) {
                ++counts.excluded;
                continue;
            }
            if (!finite(hit.position) || !finite(hit.normal) || !(hit.fraction >= 0 && hit.fraction <= 1) ||
                dot(hit.normal, hit.normal) < 0.8f || dot(hit.normal, hit.normal) > 1.2f) {
                ++counts.invalid;
                continue;
            }
            if (dot(hit.normal, ray) > -minimum_projection) {
                ++counts.back;
                continue;
            }
            const Vec deviation = sub(hit.position, add(from, mul(ray, hit.fraction)));
            // Equates independently packed output fields on every live query.
            if (dot(deviation, deviation) > 0.0025f) {
                ++counts.off_ray;
                continue;
            }
            if (!nearest || nearest->fraction > hit.fraction)
                nearest = hit;
        }
        using Release = void(__thiscall *)(HitList *);
        reinterpret_cast<Release>(at(game, 0x4080b0))(&hits);
        if (nearest)
            ++counts.selected;
        return nearest;
    }
};

struct Patch {
    Vec origin;
    std::vector<Vec> vertices;
    std::vector<std::uint32_t> indices;
    std::vector<Wall> walls;
    unsigned age = 0;
};

bool same_face(const Hit &a, const Hit &b) {
    const auto d = sub(b.position, a.position);
    return a.owner == b.owner && dot(a.normal, b.normal) > 0.93f && std::abs(dot(a.normal, d)) < 0.065f &&
           std::abs(dot(b.normal, d)) < 0.065f;
}

void add_triangle(Patch &patch, const Hit &a, const Hit &b, const Hit &c) {
    const Vec pa = sdk_space(a.position), pb = sdk_space(b.position), pc = sdk_space(c.position);
    const Vec normal = cross(sub(pb, pa), sub(pc, pa));
    if (dot(normal, normal) < 1.0e-6f)
        return;
    const auto index = static_cast<std::uint32_t>(patch.vertices.size());
    patch.vertices.insert(patch.vertices.end(), {pa, pb, pc});
    if (dot(normal, sdk_space(a.normal)) >= 0) {
        patch.indices.insert(patch.indices.end(), {index, index + 1, index + 2});
    } else {
        patch.indices.insert(patch.indices.end(), {index, index + 2, index + 1});
    }
}

void add_wall(Patch &patch, const Hit &center, const std::array<const Hit *, 4> &corners) {
    const Vec n = normalize(sdk_space(center.normal));
    const Vec x = normalize(cross({0, 0, 1}, n)), y = cross(n, x);
    Vec low{0, 0, 0}, high{0, 0, 0};
    for (const auto *h : corners) {
        const auto delta = sdk_space(sub(h->position, center.position));
        const Vec proj{dot(x, delta), dot(y, delta), dot(n, delta)};
        for (int axis = 0; axis < 3; ++axis) {
            low[axis] = std::min(low[axis], proj[axis]);
            high[axis] = std::max(high[axis], proj[axis]);
        }
    }
    const Vec extent = mul(sub(high, low), 0.5f), offset = mul(add(high, low), 0.5f);
    const Vec p =
        add(sdk_space(center.position), add(mul(x, offset[0]), add(mul(y, offset[1]), mul(n, -0.15f))));
    const auto q = quaternion(x, y, n);
    patch.walls.push_back({p[0], p[1], p[2], q[0], q[1], q[2], q[3], extent[0], extent[1], 0.15f});
}

// Sample one face of a local volume. A centre hit and compatible corner hits
// keep separated floors, stair risers and doorways from being stitched
// together.
template <class Cast>
void sample_face(Patch &patch, Cast &cast, Vec axis_u, Vec axis_v, Vec direction, float reach,
                 float origin_y_offset = 0.0f, int coarse_cells = 4) {
    constexpr int coarse_width = 8;
    const int side = coarse_cells * coarse_width + 1;
    const int middle = side / 2;
    constexpr float spacing = 0.7f / coarse_width;
    const Vec origin = add(patch.origin, {0, origin_y_offset, 0});
    std::map<int, std::optional<Hit>> samples;
    auto sample = [&](int i, int j) -> const Hit * {
        auto [it, fresh] = samples.try_emplace(j * side + i);
        if (fresh) {
            const auto start =
                add(origin, add(mul(axis_u, (i - middle) * spacing), mul(axis_v, (j - middle) * spacing)));
            it->second = cast(start, add(start, mul(direction, reach)));
            if (it->second && dot(it->second->normal, direction) > -0.45f)
                it->second.reset();
        }
        return it->second ? &*it->second : nullptr;
    };
    auto cell = [&](auto &&visit, int i, int j, int width) -> void {
        const int half = width / 2;
        const auto *center = sample(i + half, j + half);
        std::array<const Hit *, 4> corners{sample(i, j), sample(i + width, j), sample(i + width, j + width),
                                           sample(i, j + width)};
        if (!center && std::all_of(corners.begin(), corners.end(), [](const Hit *h) { return !h; }))
            return;
        int matching = 0;
        for (auto &corner : corners) {
            if (center && corner && same_face(*center, *corner))
                ++matching;
            else
                corner = nullptr;
        }
        // Only discontinuities pay for finer sampling. The final cells are
        // 17.5 cm across, small enough to resolve typical stair treads.
        if (matching != 4 && width > 2) {
            visit(visit, i, j, half);
            visit(visit, i + half, j, half);
            visit(visit, i, j + half, half);
            visit(visit, i + half, j + half, half);
            return;
        }
        if (!center)
            return;
        if (matching == 4 && std::abs(center->normal[1]) < 0.45f) {
            add_wall(patch, *center, corners);
            return;
        }
        for (int n = 0; n < 4; ++n) {
            const auto *a = corners[n];
            const auto *b = corners[(n + 1) % 4];
            if (a && b)
                add_triangle(patch, *center, *a, *b);
        }
    };
    for (int j = 0; j < side - 1; j += coarse_width) {
        for (int i = 0; i < side - 1; i += coarse_width)
            cell(cell, i, j, coarse_width);
    }
}

Vec terrain_anchor(Vec position) {
    for (float &coordinate : position)
        coordinate = std::round(coordinate / 0.7f) * 0.7f;
    return position;
}

// Havok can return the same city triangle from either side. Choose the side
// facing the ragdoll before building the mesh or placing a wall slab.
template <class Cast> std::optional<Hit> facing_hit(Cast &cast, Vec from, Vec to, Vec focus, bool vertical) {
    const Vec direction = normalize(sub(to, from));
    for (int layer = 0; layer < 8 && dot(sub(to, from), direction) > 0.001f; ++layer) {
        const auto hit = cast(from, to);
        if (!hit)
            return {};
        const Vec n = hit->normal;
        // At the surface itself, prefer support under the ragdoll. Six mm
        // accommodates a resting body and native floating-point roundoff.
        const float side = dot(sub(focus, hit->position), n);
        const float tolerance = vertical ? (n[1] > 0 ? -0.006f : 0.006f) : 0.f;
        if (side >= tolerance)
            return hit;
        const Vec probe = mul(n, 0.018f);
        const auto reverse = cast(sub(hit->position, probe), add(hit->position, probe));
        if (!reverse || reverse->owner != hit->owner || dot(n, reverse->normal) > -0.995f ||
            dot(sub(reverse->position, hit->position), sub(reverse->position, hit->position)) > 1.e-6f)
            return hit;
        // A back face can mask another surface farther along the ray.
        from = add(hit->position, mul(direction, 0.003f));
    }
    return {};
}

template <class Cast> Patch build_patch(Vec origin, Vec focus, Cast &cast) {
    Patch result{};
    result.origin = origin;
    const auto vertical = [&](Vec from, Vec to) { return facing_hit(cast, from, to, focus, true); };
    // The quantized pelvis of a resting body can sit below its road. Sample
    // a support band from above, then sample the world below it separately so
    // upper and lower floors both survive. A 2.1 m radius covers spread limbs.
    const auto floor_band = [&](float offset, float reach) {
        sample_face(result, vertical, {1, 0, 0}, {0, 0, 1}, {0, -1, 0}, reach, offset, 6);
    };
    floor_band(0.95f, 1.35f);
    // A tabletop or low stair above the pelvis can mask the supporting floor
    // in this band. Only split it when the first pass found such geometry.
    if (std::any_of(result.vertices.begin(), result.vertices.end(),
                    [&](Vec vertex) { return vertex[2] > origin[1] + 0.35f; })) {
        result.vertices.clear();
        result.indices.clear();
        result.walls.clear();
        floor_band(0.95f, 0.61f);
        floor_band(0.35f, 0.75f);
    }
    floor_band(-0.38f, 30.0f);
    sample_face(result, vertical, {1, 0, 0}, {0, 0, 1}, {0, 1, 0}, 2.5f, focus[1] - origin[1]);
    const auto lateral = [&](Vec from, Vec to) {
        // Start behind the grid point so a wall between the pelvis and its
        // rounded anchor is still sampled from the room side.
        return facing_hit(cast, sub(from, mul(normalize(sub(to, from)), 0.7f)), to, focus, false);
    };
    for (float sign : {-1.0f, 1.0f}) {
        sample_face(result, lateral, {0, 0, 1}, {0, 1, 0}, {sign, 0, 0}, 2.5f);
        sample_face(result, lateral, {1, 0, 0}, {0, 1, 0}, {0, 0, sign}, 2.5f);
    }
    return result;
}

bool submit_mesh(NmWorld *world, unsigned id, const Patch &patch) {
    return nm_world_set_mesh(world, static_cast<int>(id & 0xfffu),
                             patch.vertices.empty() ? nullptr : patch.vertices.front().data(),
                             static_cast<int>(patch.vertices.size()), patch.indices.data(),
                             static_cast<int>(patch.indices.size() / 3), nullptr) == 0;
}

template <std::size_t N> std::array<std::int64_t, N> quantized(const std::array<float, N> &values) {
    std::array<std::int64_t, N> key{};
    for (std::size_t n = 0; n < N; ++n)
        key[n] = std::llround(values[n] * 1000.0);
    return key;
}

using Triangle = std::array<Vec, 3>;

// Positive projected intersection area, excluding a shared edge. The up and
// down grids can have different resolutions around a stair or a ledge.
bool overlapping_footprints(const Triangle &a, const Triangle &b) {
    const auto separates = [&](const Triangle &edges) {
        for (int k = 0; k < 3; ++k) {
            const auto edge = sub(edges[(k + 1) % 3], edges[k]);
            const Vec axis{edge[1], -edge[0], 0};
            const auto span = [&](const Triangle &points) {
                // Subtract a local origin before projecting city coordinates.
                const std::array<float, 3> p{dot(sub(points[0], a[0]), axis),
                                             dot(sub(points[1], a[0]), axis),
                                             dot(sub(points[2], a[0]), axis)};
                const auto bounds = std::minmax_element(p.begin(), p.end());
                return std::array<float, 2>{*bounds.first, *bounds.second};
            };
            const auto aa = span(a), bb = span(b);
            if (std::min(aa[1], bb[1]) - std::max(aa[0], bb[0]) <= .0001f * std::sqrt(dot(axis, axis)))
                return true;
        }
        return false;
    };
    return !separates(a) && !separates(b);
}

// Two ragdolls can observe opposite sides of the very same zero-thickness
// deck. Its two one-sided SDK manifolds must not sandwich the upper body.
// Keep its exact top and horizontal footprint, and give only its overlapping
// underside a finite depth. Distinct floors and ceilings keep native height.
void separate_shared_sheets(Patch &world) {
    struct Face {
        Triangle points;
        Vec normal;
    };
    using Tile = std::array<int, 2>;
    std::map<Tile, std::vector<Face>> supports;
    const auto face_at = [&](std::size_t i) {
        Triangle p{world.vertices[world.indices[i]], world.vertices[world.indices[i + 1]],
                   world.vertices[world.indices[i + 2]]};
        return Face{p, normalize(cross(sub(p[1], p[0]), sub(p[2], p[0])))};
    };
    const auto tiles = [](const Triangle &p, auto &&visit) {
        const auto cell = [](float v) { return static_cast<int>(std::floor(v / 1.4f)); };
        const int left = cell(std::min({p[0][0], p[1][0], p[2][0]}));
        const int right = cell(std::max({p[0][0], p[1][0], p[2][0]}));
        const int bottom = cell(std::min({p[0][1], p[1][1], p[2][1]}));
        const int top = cell(std::max({p[0][1], p[1][1], p[2][1]}));
        for (int x = left; x <= right; ++x)
            for (int y = bottom; y <= top; ++y)
                if (visit(Tile{x, y}))
                    return true;
        return false;
    };
    std::vector<std::size_t> undersides;
    std::vector<Face> floors;
    for (std::size_t i = 0; i < world.indices.size(); i += 3) {
        const auto face = face_at(i);
        if (face.normal[2] < -.45f)
            undersides.push_back(i);
        else if (face.normal[2] > .45f)
            floors.push_back(face);
    }
    if (undersides.empty())
        return;
    for (const auto &floor : floors)
        tiles(floor.points, [&](Tile tile) {
            supports[tile].push_back(floor);
            return false;
        });
    for (const auto i : undersides) {
        const auto ceiling = face_at(i);
        const bool paired = tiles(ceiling.points, [&](Tile tile) {
            const auto found = supports.find(tile);
            if (found == supports.end())
                return false;
            return std::any_of(found->second.begin(), found->second.end(), [&](const Face &floor) {
                return dot(floor.normal, ceiling.normal) < -.9999f &&
                       std::all_of(ceiling.points.begin(), ceiling.points.end(), [&](const Vec &p) {
                           return std::abs(dot(sub(p, floor.points[0]), floor.normal)) < .001f;
                       }) && overlapping_footprints(floor.points, ceiling.points);
            });
        });
        if (paired) {
            constexpr float depth = .08f;
            for (int k = 0; k < 3; ++k)
                world.vertices[world.indices[i + k]][2] += depth / ceiling.normal[2];
        }
    }
}

Patch combine(const std::map<std::uint32_t, Patch> &patches) {
    Patch world{};
    using VertexKey = std::array<std::int64_t, 3>;
    std::set<std::array<VertexKey, 3>> faces;
    std::set<std::array<std::int64_t, 10>> walls;
    for (const auto &[id, patch] : patches) {
        for (std::size_t i = 0; i < patch.indices.size(); i += 3) {
            const Vec a = patch.vertices[patch.indices[i]], b = patch.vertices[patch.indices[i + 1]],
                      c = patch.vertices[patch.indices[i + 2]];
            std::array<VertexKey, 3> key{quantized(a), quantized(b), quantized(c)};
            // Preserve winding while recognizing the same triangle from two
            // neighbouring characters' overlapping probes.
            std::rotate(key.begin(), std::min_element(key.begin(), key.end()), key.end());
            if (faces.insert(key).second) {
                const auto start = static_cast<std::uint32_t>(world.vertices.size());
                world.vertices.insert(world.vertices.end(), {a, b, c});
                world.indices.insert(world.indices.end(), {start, start + 1, start + 2});
            }
        }
        for (const auto &wall : patch.walls) {
            if (walls.insert(quantized(wall)).second)
                world.walls.push_back(wall);
        }
    }
    if (patches.size() > 1)
        separate_shared_sheets(world);
    return world;
}

template <class Cast>
bool confirmed_floor_crossing(Cast &cast, Vec previous, Vec proposed, float &surface_y) {
    if (!finite(previous) || !finite(proposed) || proposed[1] >= previous[1])
        return false;
    Vec from = previous;
    from[1] += 0.055f;
    const auto hit = cast(from, proposed);
    if (!hit || hit->normal[1] < 0.45f)
        return false;
    const auto floor_at = [&](Vec p) {
        return hit->position[1] -
               (hit->normal[0] * (p[0] - hit->position[0]) + hit->normal[2] * (p[2] - hit->position[2])) /
                   hit->normal[1];
    };
    if (previous[1] < floor_at(previous) - 0.025f || proposed[1] >= floor_at(proposed) - 0.025f)
        return false;
    if (std::abs(previous[0] - proposed[0]) + std::abs(previous[2] - proposed[2]) < 0.001f) {
        surface_y = hit->position[1];
        return true;
    }
    // Crossing an edge en route does not imply there is ground underneath
    // the destination. Confirm the actual native surface there as well.
    from = proposed;
    from[1] = floor_at(proposed) + 0.075f;
    const auto support = cast(from, proposed);
    if (!support || support->normal[1] < 0.45f || support->position[1] <= proposed[1] + 0.025f ||
        std::abs(support->position[1] - floor_at(proposed)) > 0.075f)
        return false;
    surface_y = support->position[1];
    return true;
}

template <class Cast>
bool confirmed_wall_crossing(Cast &cast, Vec previous, Vec proposed, Vec &normal, Vec &correction) {
    const auto travel = sub(proposed, previous);
    if (!finite(previous) || !finite(proposed) || std::hypot(travel[0], travel[2]) < 0.0001f)
        return false;
    const auto hit = cast(sub(previous, mul(normalize(travel), 0.025f)), proposed);
    if (!hit || std::abs(hit->normal[1]) >= 0.45f)
        return false;
    const auto face = normalize(hit->normal);
    const float before = dot(sub(previous, hit->position), face);
    const float after = dot(sub(proposed, hit->position), face);
    if (before < -0.006f || after >= 0.f)
        return false;
    normal = face;
    // Stop at the first face along the path. Applying only the normal offset
    // to the endpoint could leave the pelvis beyond a second wall at a corner.
    correction = sub(add(hit->position, mul(face, 0.08f)), proposed);
    return true;
}

// Distance along the wall normal to the near face of the actual chassis
// bounds. Intersect at the body, so an angled bumper corner can't pin a
// pedestrian across the width of the car.
std::optional<float> chassis_gap(const MovingBox &box, const player_contact::Basis &axes,
                                 Vec wall, Vec normal) noexcept {
    const auto start = player_contact::unturn(axes, sub(wall, {box[0], box[1], box[2]}));
    const auto direction = player_contact::unturn(axes, normal);
    float entry = 0.f, exit = .8f;
    for (int axis = 0; axis < 3; ++axis) {
        const float half = box[7 + axis] + .035f;
        if (std::abs(direction[axis]) < .0001f) {
            if (std::abs(start[axis]) > half) return {};
            continue;
        }
        float first = (-half - start[axis]) / direction[axis];
        float last = (half - start[axis]) / direction[axis];
        if (first > last) std::swap(first, last);
        entry = std::max(entry, first);
        exit = std::min(exit, last);
        if (entry > exit) return {};
    }
    return entry;
}

VehicleWallPress keep_vehicle_press(const Platform &car, int box, Vec hips, Vec chest,
                                    const VehicleWallPress &previous) noexcept {
    const auto &bounds = car.geometry;
    const Vec velocity{bounds[10], bounds[11], bounds[12]};
    const auto axes = player_contact::basis(bounds.data() + 3);
    const auto &normal = previous.normal;
    const float opening_speed = dot(velocity, normal);
    const bool reversing = opening_speed > 2.85f || (previous.withdrawing && opening_speed >= -.35f);
    for (const Vec body : {hips, chest}) {
        const auto offset = sub(body, previous.wall);
        const float side = dot(offset, normal);
        if (side < -.22f || side > .70f || std::abs(dot(offset, cross(normal, {0, 0, 1}))) > .64f ||
            std::abs(offset[2]) > 1.06f)
            continue;
        // Keep the contacted face while the bumper still covers the victim.
        // Fresh casts from a twisting torso can switch faces on a polygon seam.
        auto projected = sub(body, mul(normal, side));
        projected[2] = previous.wall[2];
        const auto gap = chassis_gap(bounds, axes, projected, normal);
        if (!gap || *gap > .73f || side > std::max(.52f, *gap + .23f)) continue;
        const bool withdrawing = reversing || (opening_speed > .70f && *gap > .53f);
        const float pressure = withdrawing ? 0.f : std::clamp((.60f - *gap) / .35f - opening_speed * .025f, .12f, 1.f);
        VehicleWallPress result{car.owner, box, previous.wall, normal, pressure};
        result.withdrawing = withdrawing;
        return result;
    }
    return {};
}

template <class Cast>
VehicleWallPress detect_vehicle_press(const Platform &car, int box, Vec hips, Vec chest,
                                       const VehicleWallPress &previous, Cast &cast, Vec approach = {}) noexcept {
    if ((car.kind & ~NM_HIT_PLAYER) != NM_HIT_CAR) return {};
    const auto &bounds = car.geometry;
    const Vec center{bounds[0], bounds[1], bounds[2]}, velocity{bounds[10], bounds[11], bounds[12]};
    if (car.owner == previous.vehicle) return keep_vehicle_press(car, box, hips, chest, previous);
    if (player_contact::length(velocity) + player_contact::length(car.spin) <= .45f &&
        player_contact::length(approach) <= .45f)
        return {};
    const auto axes = player_contact::basis(bounds.data() + 3);
    // A low bumper can apply load below the hips while the chest folds over it.
    for (const Vec body : {hips, chest, add(hips, {0, 0, -.22f})}) {
        const auto local = player_contact::unturn(axes, sub(body, center));
        if (std::abs(local[0]) > bounds[7] + .55f || std::abs(local[1]) > bounds[8] + .55f ||
            std::abs(local[2]) > bounds[9] + .30f)
            continue;
        Vec toward = sub(body, center);
        toward[2] = 0.f;
        toward = normalize(toward);
        if (toward == Vec{}) continue;
        const auto hit = cast(sdk_space(add(body, mul(toward, -.24f))), sdk_space(add(body, mul(toward, .68f))));
        if (!hit) continue;
        const auto normal = normalize(sdk_space(hit->normal));
        const auto wall = sdk_space(hit->position);
        if (std::abs(normal[2]) > .36f || dot(toward, normal) > -.55f ||
            dot(sub(center, wall), normal) < .3f)
            continue;
        const float side = dot(sub(body, wall), normal);
        if (side < -.14f || side > .55f) continue;
        const auto gap = chassis_gap(bounds, axes, wall, normal);
        if (!gap || side > *gap + .18f)
            continue;
        const auto at = add(wall, mul(normal, *gap));
        const float closing = -dot(add(velocity, cross(car.spin, sub(at, center))), normal);
        const float arriving = std::max(closing, -dot(approach, normal));
        const float advance = std::clamp(closing / 60.f, 0.f, .19f);
        if (closing < -.25f || arriving < .45f || *gap > .50f + advance || *gap - side > .28f + advance)
            continue;
        const float pressure = std::clamp((.54f - *gap) / .34f + std::max(closing, 0.f) * .045f, .12f, 1.f);
        return {car.owner, box, wall, normal, pressure};
    }
    return {};
}

std::optional<Vec> chassis_surface(Bytes body, Vec above, Vec below) {
    const auto shape = body ? field<Bytes>(body, 0x10) : nullptr;
    if (!shape) return {};
    const auto origin = field<Vec>(body, 0x110);
    const player_contact::Basis axes{field<Vec>(body, 0xe0), field<Vec>(body, 0xf0), field<Vec>(body, 0x100)};
    const auto start = player_contact::unturn(axes, sub(sdk_space(above), origin));
    const auto end = player_contact::unturn(axes, sub(sdk_space(below), origin));
    // The native world query omits the driven vehicle in this situation.
    // Cast directly against its Havok shape in the rigid body's local frame.
    struct alignas(16) RayInput {
        std::array<float, 4> from, to;
        std::array<std::uint32_t, 8> filters{};
    };
    struct alignas(16) RayOutput {
        std::array<float, 4> normal{};
        float fraction = 1.f;
        std::array<std::uint32_t, 3> padding{};
        std::array<std::uint32_t, 8> keys;
        int key_depth = 0;
    };
    static_assert(offsetof(RayOutput, fraction) == 0x10 && offsetof(RayOutput, key_depth) == 0x40);
    const RayInput ray{{start[0], start[1], start[2], 0}, {end[0], end[1], end[2], 0}};
    RayOutput result{};
    result.keys.fill(0xffffffffu);
    // hkBool returns through the first stack argument in the retail Win32 ABI.
    using Cast = void(__thiscall *)(Bytes, unsigned char*, const RayInput*, RayOutput*);
    const auto cast = field<Cast>(field<Bytes>(shape, 0), 0x20);
    unsigned char hit{};
    cast(shape, &hit, &ray, &result);
    if (!hit || !(result.fraction >= 0.f && result.fraction < 1.f)) return {};
    const auto normal = player_contact::turn(axes, {result.normal[0], result.normal[1], result.normal[2]});
    if (normal[1] < .38f || !finite(normal)) return {};
    return add(above, mul(sub(below, above), result.fraction));
}

void sample_press_hood(VehicleWallPress &press, const Platform &car, Vec hips, HMODULE game) {
    const auto &bounds = car.geometry;
    const auto axes = player_contact::basis(bounds.data() + 3);
    const Vec across = normalize(cross(press.normal, {0, 0, 1}));
    const float side = dot(sub(hips, press.wall), press.normal);
    auto center = sub(hips, mul(press.normal, side));
    center[2] = press.wall[2];
    const auto vehicle = object_for(game, car.owner);
    const auto body = vehicle ? dynamic_body(game, vehicle, 5) : nullptr;
    for (int i = 0; i < 2; ++i) {
        auto start = add(center, mul(across, i == 0 ? -.24f : .24f));
        const auto gap = chassis_gap(bounds, axes, start, press.normal);
        start = add(start, mul(press.normal, gap.value_or(.13f) + .25f));
        start[2] = bounds[2] + bounds[9] + .46f;
        const float hood_z = std::clamp(bounds[2] - .15f * bounds[9], hips[2] - .24f, hips[2] + .32f);
        Vec target{start[0], start[1], hood_z};
        for (float inset : {0.f, .16f, .30f}) {
            const auto above = add(start, mul(press.normal, inset));
            const auto hit = chassis_surface(body, above, {above[0], above[1], bounds[2] - bounds[9]});
            if (hit) {
                if (std::abs((*hit)[2] - hips[2]) <= .65f) {
                    target = *hit;
                    ++press.hood_hits;
                    break;
                }
            }
        }
        std::copy(target.begin(), target.end(), press.palms.begin() + 3 * i);
    }
}

} // namespace

float vehicle_palm_height(HMODULE game, std::uint32_t vehicle, Vec palm) noexcept {
    const auto owner = object_for(game, vehicle);
    const auto body = owner ? dynamic_body(game, owner, 5) : nullptr;
    const auto surface = chassis_surface(body, add(palm, {0, 0, .34f}), add(palm, {0, 0, -.46f}));
    return surface ? palm[2] - (*surface)[2] : std::numeric_limits<float>::quiet_NaN();
}

bool body_local_bounds(const std::byte* body, std::array<float, 3>& lower,
                       std::array<float, 3>& upper) noexcept {
    const auto shape = body ? field<Bytes>(body, 0x10) : nullptr;
    if (!shape) return false;
    using GetBounds = void(__thiscall *)(Bytes, const float *, float, float *);
    const auto get_bounds = field<GetBounds>(field<Bytes>(shape, 0), 0x1c);
    alignas(16) constexpr float identity[16]{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0};
    alignas(16) std::array<float, 8> bounds{};
    get_bounds(shape, identity, 0.f, bounds.data());
    lower = {bounds[0], bounds[1], bounds[2]};
    upper = {bounds[4], bounds[5], bounds[6]};
    return finite(lower) && finite(upper);
}

bool crossed_static_floor(HMODULE game, Vec previous, Vec proposed, float &surface_y) noexcept {
    if (!game || game != GetModuleHandleW(nullptr))
        return false;
    CastCounts counts;
    const std::set<std::uint32_t> excluded;
    Sampler cast{game, excluded, counts, StaticSurface::floor};
    return confirmed_floor_crossing(cast, previous, proposed, surface_y);
}

bool crossed_static_wall(HMODULE game, Vec previous, Vec proposed, Vec &normal, Vec &correction) noexcept {
    if (!game || game != GetModuleHandleW(nullptr))
        return false;
    CastCounts counts;
    const std::set<std::uint32_t> excluded;
    Sampler cast{game, excluded, counts, StaticSurface::wall};
    return confirmed_wall_crossing(cast, previous, proposed, normal, correction);
}

float update_water(HMODULE game, NmWorld *world, NmAgent *agent, const CollisionFocus &pelvis,
                   float previous_level) noexcept {
    if (!world || !agent)
        return std::numeric_limits<float>::quiet_NaN();
    float surface = std::numeric_limits<float>::quiet_NaN();
    if (game && game == GetModuleHandleW(nullptr) && finite(pelvis.position)) {
        surface = water_surface(game, pelvis.position);
        if (!std::isfinite(surface)) {
            // A pool can end exactly at its surface, while the SDK enters
            // within 0.4 m and exits above 0.9 m. Check just beneath the
            // current pelvis as well, keeping only a surface actually below it.
            const float reach = nm_agent_in_water(agent) == 1 ? 0.9f : 0.4f;
            for (float offset : {0.5f * reach, reach}) {
                auto point = pelvis.position;
                point[1] -= offset;
                const float below = water_surface(game, point);
                if (below >= point[1] && below <= pelvis.position[1]) {
                    surface = below;
                    break;
                }
            }
        }
    }
    // In Delirium 0.9.3 a setter also clears the character's rest timers.
    // Dry pavement is reported as NaN on every sample, including at creation.
    if ((std::isfinite(surface) || std::isfinite(previous_level)) && surface != previous_level)
        nm_agent_set_water(agent, world, surface);
    return surface;
}

struct WorldCollision::State {
    NmWorld *world = nullptr;
    const void *native_world = nullptr;
    std::map<std::uint32_t, Patch> patches;
    std::vector<BoxSlot> box_slots;
    PlayerPose previous_player{}, current_player{};
    Bytes logged_player_shape{};
    player_contact::FootHistory feet;
    bool logged_feet = false;
    bool dirty = true;
    bool reported = false;
    bool reported_vehicle = false;
    bool reported_driving = false;
    std::size_t triangles = 0;
    std::size_t walls = 0;
    unsigned rejected = 0;
    CastCounts last_casts;

    bool reject(const char *reason, std::span<const CollisionFocus> foci, int boxes = 0) {
        if (foci.empty() || rejected++ % 180 != 0)
            return false;
        const auto &c = last_casts;
        const auto &p = foci.front().position;
        char text[550]{};
        std::snprintf(text, sizeof(text),
                      "SR2 collision unavailable (%s). Actors=%zu first=%08lx "
                      "hip=(%.2f, %.2f, %.2f) "
                      "triangles=%zu walls=%zu boxes=%d last sample: rays=%u "
                      "hits=%u excluded=%u "
                      "invalid=%u back=%u outside-ray=%u accepted=%u.",
                      reason, foci.size(), static_cast<unsigned long>(foci.front().owner), p[0], p[1], p[2],
                      triangles, walls, boxes, c.rays, c.raw, c.excluded, c.invalid, c.back, c.off_ray,
                      c.selected);
        host_log(text);
        return false;
    }
};

WorldCollision::WorldCollision() noexcept = default;
WorldCollision::~WorldCollision() = default;
int WorldCollision::active_box_for_vehicle(std::uint32_t vehicle) const noexcept {
    if (!state_ || !vehicle)
        return -1;
    const auto &boxes = state_->box_slots;
    const auto found = std::find_if(boxes.begin(), boxes.end(), [vehicle](const BoxSlot &slot) {
        return slot.present && slot.last.owner == vehicle && (slot.last.kind & ~NM_HIT_PLAYER) == NM_HIT_CAR;
    });
    return found == boxes.end() ? -1 : static_cast<int>(found - boxes.begin());
}

std::uint32_t WorldCollision::vehicle_for_box(int index, float *speed) const noexcept {
    if (speed)
        *speed = 0;
    if (!state_ || index < 0 || static_cast<std::size_t>(index) >= state_->box_slots.size())
        return 0;
    const auto &platform = state_->box_slots[index].last;
    if (!platform.owner || (platform.kind & ~NM_HIT_PLAYER) != NM_HIT_CAR)
        return 0;
    if (speed) {
        const auto &b = platform.geometry;
        *speed = std::sqrt(b[10] * b[10] + b[11] * b[11] + b[12] * b[12]);
    }
    return platform.owner;
}
void WorldCollision::reset() noexcept {
    state_.reset();
}

bool WorldCollision::fast_vehicle_at_impact(Vec position, Vec velocity, float speed_limit) const noexcept {
    if (!state_ || !finite(position) || !finite(velocity) || player_contact::length(velocity) <= speed_limit)
        return false;
    const auto at = sdk_space(position), incoming = sdk_space(velocity);
    return std::any_of(state_->box_slots.begin(), state_->box_slots.end(), [&](const auto &slot) {
        return slot.present && matches_vehicle_launch(slot.last, at, incoming, speed_limit);
    });
}

VehicleWallPress WorldCollision::vehicle_wall_press(HMODULE game, Vec hips, Vec chest,
                                                     const VehicleWallPress &previous, bool brace) const noexcept {
    if (!state_ || !state_->native_world || !game || !finite(hips) || !finite(chest)) return {};
    const std::set<std::uint32_t> excluded;
    CastCounts counts;
    Sampler cast{game, excluded, counts, StaticSurface::wall};
    if (const int box = active_box_for_vehicle(previous.vehicle); box >= 0) {
        if (auto press = detect_vehicle_press(state_->box_slots[box].last, box, hips, chest, previous, cast);
            press.vehicle) {
            if (brace && !press.withdrawing) sample_press_hood(press, state_->box_slots[box].last, hips, game);
            return press;
        }
    }
    VehicleWallPress strongest{};
    for (std::size_t i = 0; i < state_->box_slots.size(); ++i) {
        const auto &slot = state_->box_slots[i];
        if (!slot.present || slot.last.owner == previous.vehicle) continue;
        auto press = detect_vehicle_press(slot.last, static_cast<int>(i), hips, chest, {}, cast, slot.approach);
        if (press.pressure > strongest.pressure) strongest = press;
    }
    if (brace && strongest.vehicle) sample_press_hood(strongest, state_->box_slots[strongest.box].last, hips, game);
    return strongest;
}

void WorldCollision::sample_player(HMODULE game, float elapsed_seconds) noexcept {
    if (!state_)
        return;
    state_->previous_player = state_->current_player;
    state_->current_player = {};
    if (!game || !state_->native_world || state_->patches.empty() || !(elapsed_seconds > 0.f)) {
        state_->feet = {};
        return;
    }
    auto pose = moving_player(game, state_->native_world);
    if (!pose.count || state_->patches.contains(pose.owner)) {
        state_->feet = {};
        return;
    }
    const auto &before = state_->previous_player;
    const bool linked = continuous(before, pose, elapsed_seconds);
    const Vec root_delta = sub(pose.root, before.root);
    const float root_speed = linked ? std::hypot(root_delta[0], root_delta[1]) / elapsed_seconds : 0.f;
    auto palette = foot_palette(game, pose.human);
    if (player_contact::length(sub(sdk_space(palette.origin), pose.root)) > 1.4f)
        palette = {};
    pose.feet = player_contact::sample_feet(state_->feet, palette, elapsed_seconds, root_speed, linked);
    if (pose.feet.present && !state_->logged_feet) {
        host_log("SR2 animated on-foot player contact reads both named calf, ankle and toe chains.");
        state_->logged_feet = true;
    }
    if (pose.shape && pose.shape != state_->logged_player_shape) {
        char log[180];
        std::snprintf(log, sizeof(log),
                      "SR2 on-foot player owner=%08X shape=%u capsules=%u first_radius_m=%.3f", pose.owner,
                      field<unsigned>(pose.shape, 0x0c), pose.count, pose.capsules[0].radius);
        host_log(log);
        state_->logged_player_shape = pose.shape;
    }
    state_->current_player = pose;
}

PlayerTouch WorldCollision::touch_player(NmAgent *agent, std::uint32_t owner,
                                         std::span<const std::array<float, 2>> capsules,
                                         float elapsed_seconds) const noexcept {
    if (!state_ || !owner || owner == state_->current_player.owner)
        return {};
    return body_contact(state_->world, agent, capsules, state_->previous_player, state_->current_player,
                        elapsed_seconds);
}

bool WorldCollision::update(HMODULE game, NmWorld *world, std::span<const CollisionFocus> actors,
                            float elapsed_seconds) noexcept {
    if (!game || !world || game != GetModuleHandleW(nullptr) || actors.size() > 12 ||
        !std::isfinite(elapsed_seconds) || elapsed_seconds < 0)
        return false;
    try {
        if (!state_ || state_->world != world) {
            state_ = std::make_unique<State>();
            state_->world = world;
        }
        const auto native_world = field<Bytes>(at(game, 0x2527d94), 0);
        if (!native_world || !field<Bytes>(native_world, 0x54)) {
            state_->previous_player = state_->current_player = {};
            return state_->reject("game world unavailable", actors);
        }
        std::set<std::uint32_t> active;
        for (const auto &actor : actors) {
            if (!actor.owner || !finite(actor.position) || !active.insert(actor.owner).second)
                return state_->reject("invalid or duplicate focus", actors);
        }
        const bool level_changed = state_->native_world != native_world;
        state_->native_world = native_world;
        state_->dirty |= level_changed;
        if (level_changed || actors.empty()) {
            if (level_changed) state_->box_slots.clear();
            state_->previous_player = state_->current_player = {};
            state_->feet = {};
            if (level_changed) state_->logged_player_shape = nullptr;
        }
        for (auto it = state_->patches.begin(); it != state_->patches.end();) {
            if (level_changed || !active.contains(it->first)) {
                it = state_->patches.erase(it);
                state_->dirty = true;
            } else
                ++it;
        }
        const auto platforms = moving_platforms(game, actors);
        assign_boxes(state_->box_slots, platforms, std::min(elapsed_seconds, 0.05f));
        auto excluded = active;
        std::vector<MovingBox> boxes;
        std::vector<Vec> spins;
        std::vector<std::int32_t> kinds;
        for (const auto &slot : state_->box_slots) {
            // Pending contact indices remain valid when the original car
            // streams out. A point well below the city has no collision hull.
            constexpr MovingBox empty_box{0, 0, -1000000, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0};
            // A detached Havok query can still report the former owner's
            // handle during streaming. Keep that handle out of cached terrain.
            if (slot.last.owner)
                excluded.insert(slot.last.owner);
            boxes.push_back(slot.present ? slot.last.geometry : empty_box);
            spins.push_back(slot.present ? slot.last.spin : Vec{});
            kinds.push_back(slot.last.owner ? slot.last.kind : NM_HIT_OBJECT);
        }
        CastCounts counts;
        Sampler cast{game, excluded, counts};
        for (const auto &actor : actors) {
            auto it = state_->patches.find(actor.owner);
            const Vec anchor = terrain_anchor(actor.position);
            if (it == state_->patches.end() || it->second.origin != anchor ||
                ++it->second.age >= 30 + actor.owner % 13) {
                auto patch = build_patch(anchor, actor.position, cast);
                it = state_->patches.insert_or_assign(actor.owner, std::move(patch)).first;
                state_->dirty = true;
            }
        }
        if (counts.rays)
            state_->last_casts = counts;
        if (state_->dirty) {
            const auto geometry = combine(state_->patches);
            state_->triangles = geometry.indices.size() / 3;
            state_->walls = geometry.walls.size();
            if (!submit_mesh(world, 0, geometry) ||
                nm_world_triangle_count(world) < static_cast<int>(geometry.indices.size() / 3) ||
                nm_world_set_walls(world, geometry.walls.empty() ? nullptr : geometry.walls.front().data(),
                                   static_cast<int>(geometry.walls.size())) != 0)
                return state_->reject("Delirium rejected terrain geometry", actors,
                                      static_cast<int>(boxes.size()));
            state_->dirty = false;
        }
        const int count = static_cast<int>(boxes.size());
        const bool accepted =
            nm_world_set_boxes(world, boxes.empty() ? nullptr : boxes.front().data(), count) == 0 &&
            nm_world_set_box_kinds(world, kinds.data(), count) == 0 &&
            nm_world_set_box_spins(world, spins.empty() ? nullptr : spins.front().data(), count) == 0;
        if (accepted && (state_->triangles || state_->walls || !platforms.empty()) && !state_->reported) {
            char message[180]{};
            std::snprintf(message, sizeof(message),
                          "SR2 collision observed by Delirium: %zu terrain "
                          "triangles, %zu wall slabs, "
                          "%d moving bounds.",
                          state_->triangles, state_->walls, static_cast<int>(platforms.size()));
            host_log(message);
            state_->reported = true;
        }
        if (accepted && !actors.empty() && !state_->reported_driving) {
            for (const auto &platform : platforms) {
                if (platform.kind != NM_HIT_CAR)
                    continue;
                const auto &b = platform.geometry;
                const float speed = std::sqrt(b[10] * b[10] + b[11] * b[11] + b[12] * b[12]);
                if (state_->reported_vehicle && speed < 0.75f)
                    continue;
                char detail[192]{};
                std::snprintf(detail, sizeof(detail),
                              "SR2 vehicle collision bounds observed owner=%08lx "
                              "half=(%.2f,%.2f,%.2f) "
                              "velocity=%.2f m/s.",
                              static_cast<unsigned long>(platform.owner), b[7], b[8], b[9], speed);
                host_log(detail);
                state_->reported_vehicle = true;
                state_->reported_driving = speed >= 0.75f;
                if (state_->reported_driving)
                    break;
            }
        }
        // The native world is available and all SDK submissions succeeded.
        // A fall over open air or deep water can legitimately see no solids.
        if (!accepted)
            return state_->reject("Delirium rejected moving bounds", actors, count);
        state_->rejected = 0;
        return true;
    } catch (...) {
        return false;
    }
}

} // namespace sr2
