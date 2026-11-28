#include "bump_native.hpp"
#include "player_contact.hpp"
#include <windows.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

namespace sr2::bump_native {
namespace {
using native::Object;
using native::Vec;
namespace math = player_contact;

template<class T> T read(Object pointer, unsigned offset = 0) noexcept {
    T value;
    std::memcpy(&value, pointer + offset, sizeof value);
    return value;
}

constexpr unsigned dispatch_call = 0x737d25, original_dispatch = 0x972b70;
Object stock_dispatch{};
std::uint32_t watched_owner{};
struct PlayerSample {
    Object human{};
    Vec position{};
    float step{};
};
PlayerSample player_sample{};
double game_time{};
unsigned motion_epoch{1};
struct SamplePoint {
    Vec position{};
    double time{};
};
struct Travel {
    std::uint32_t owner{};
    unsigned epoch{};
    SamplePoint older{}, anchor{}, last{};
};
std::array<Travel, 4096> travel{};
struct AdmittedPair {
    std::uint32_t owner{};
    float separation_squared{};
};
// The original deferred character/character stream holds at most 100 pairs.
std::array<AdmittedPair, 100> admitted{};
std::size_t admitted_count{};
std::array<Contact, 100> pending{};
std::size_t first_pending{}, pending_count{};

bool single_player() noexcept {
    if (read<int>(native::address(0x2527c08)) > 0 ||
        read<unsigned char>(native::address(0x2527d14)) || read<unsigned char>(native::address(0x2527d15)) ||
        (read<unsigned char>(native::address(0x2528b48)) && !read<unsigned char>(native::address(0x2528b49))))
        return false;
    using Coop = unsigned char(__cdecl*)();
    using Partner = Object(__cdecl*)();
    return !reinterpret_cast<Coop>(native::address(0x7f7ad0))() &&
           !reinterpret_cast<Partner>(native::address(0x9d7bd0))();
}

bool on_foot(Object human) noexcept {
    return human && !(read<unsigned>(human, 0x80) & 0x0b) && !read<unsigned>(human, 0xd74) &&
           read<Object>(human, 0x570) && read<Object>(human, 0x5e0) &&
           native::animated_on_foot(human) && !native::dead({read<unsigned>(human, 0x44), human});
}

bool can_be_bumped(Object human, Object player) noexcept {
    const auto archetype = read<Object>(human, 0xd4);
    if ((read<unsigned>(human, 0x110c) & 0x2000u) || !archetype) return false;
    const auto check = native::address(0x971e80);
    unsigned char native_ragdoll{}, allowed;
    __asm {
        mov esi, human
        lea edx, native_ragdoll
        push player
        call check
        add esp, 4
        mov allowed, al
    }
    if (allowed) return true;
    // For ordinary NPCs, 0x971F20 stops at the order byte before examining
    // any protection: only idle (0) and flee (7) can play its six stock
    // bumped animations. An on-foot walker or combatant still has an actual
    // collision. Apply the remaining recipient checks from 0x971F4C here.
    const auto order = read<unsigned char>(human, 0x149);
    if (order == 0 || order == 7 || (read<unsigned>(human, 0xcc) & 0x10000000u) ||
        (read<unsigned>(human, 0xc0) & 0x4800u) || (read<unsigned short>(archetype, 0x3c) & 0x400u))
        return false;
    if (read<unsigned char>(human, 0x148) == 0x11) {
        const auto lookup = native::address(0x9149a0);
        const auto handle = read<unsigned>(human, 0x2f8);
        Object node;
        __asm {
            mov edx, handle
            call lookup
            mov node, eax
        }
        if (node) {
            const auto action = read<Object>(node, 0x34);
            if (!action || !(read<unsigned char>(action, 0x95) & 0x40)) return false;
        }
    }
    const auto activity = read<Object>(human, 0x1178);
    if (read<unsigned char>(human, 0x3cc) == 2 && activity && read<unsigned>(activity, 0xb8))
        return false;
    const auto is_bumped = native::address(0x96d9b0);
    unsigned char playing_bump;
    __asm {
        mov eax, human
        call is_bumped
        mov playing_bump, al
    }
    return !playing_bump;
}

bool continuous(Vec a, Vec b, float dt) noexcept {
    const float maximum = .25f + 16.f * dt;
    const auto delta = math::sub(a, b);
    return math::dot(delta, delta) <= maximum * maximum;
}

float horizontal_distance_squared(Vec a, Vec b) noexcept {
    const float x = a[0] - b[0], z = a[2] - b[2];
    return x * x + z * z;
}

void record_position(std::uint32_t owner, Vec position) noexcept {
    auto& t = travel[owner & 0xfff];
    const SamplePoint now{position, game_time};
    const float dt = static_cast<float>(game_time - t.last.time);
    if (t.owner != owner || t.epoch != motion_epoch || dt > .15f || !continuous(position, t.last.position, dt)) {
        t = {owner, motion_epoch, now, now, now};
        return;
    }
    if (game_time - t.anchor.time >= .050) {
        t.older = t.anchor;
        t.anchor = now;
    }
    t.last = now;
}

bool incoming_velocity(std::uint32_t owner, Vec current, Vec& velocity) noexcept {
    const auto& t = travel[owner & 0xfff];
    const float age = static_cast<float>(game_time - t.last.time);
    if (t.owner != owner || t.epoch != motion_epoch || age > .09f ||
        !continuous(current, t.last.position, std::max(age, player_sample.step))) return false;
    // Human origins can update once per rendered game frame across several
    // solver ticks. A short world-space chord smooths those repeated samples
    // and ends before the solver displaces the characters at this contact.
    const auto& from = t.last.time - t.anchor.time >= .040 ? t.anchor : t.older;
    const float dt = static_cast<float>(t.last.time - from.time);
    if (dt < .035f || dt > .18f) return false;
    velocity = math::mul(math::sub(t.last.position, from.position), 1.f / dt);
    velocity[1] = 0.f;
    return math::finite(velocity) && math::dot(velocity, velocity) <= 18.f * 18.f;
}

void sample_nearby_humans(Object player, Vec position) noexcept {
    // The same native update that dispatches our contact pairs walks this
    // circular list at 0x9A72F7 / 0x9A7DC0. Sampling records motion only.
    const auto first = read<Object>(native::address(0x215e908));
    auto h = first;
    for (unsigned i = 0; h && i < travel.size(); ++i) {
        const auto owner = read<unsigned>(h, 0x44);
        if (h != player && native::human_for_owner(owner) == h) {
            const auto p = read<Vec>(h, 0x14);
            if (read<unsigned char>(h, 0x595) || read<unsigned>(h, 0xd74) ||
                (read<unsigned>(h, 0x80) & 0x0bu) || !math::finite(p) ||
                horizontal_distance_squared(p, position) > 85.f * 85.f) {
                travel[owner & 0xfff].owner = 0;
            } else {
                record_position(owner, p);
            }
        }
        h = read<Object>(h, 0xb8);
        if (h == first) break;
    }
}

void release_separated(Vec player_position) noexcept {
    // SR2 disables the standing proxy during a ragdoll. Silence in its
    // contact stream therefore cannot establish that two people separated.
    for (std::size_t i = 0; i < admitted_count;) {
        const auto& pair = admitted[i];
        const auto human = native::human_for_owner(pair.owner);
        if (!human || read<unsigned>(human, 0xd74) ||
            (read<unsigned char>(human, 0x595) == 0 &&
             horizontal_distance_squared(player_position, read<Vec>(human, 0x14)) > pair.separation_squared)) {
            admitted[i] = admitted[--admitted_count];
        } else {
            ++i;
        }
    }
}

void __cdecl observe(Object pair) noexcept {
    const auto a = read<unsigned>(pair), b = read<unsigned>(pair, 8);
    const bool player_is_a = a == watched_owner;
    const auto owner = player_is_a ? b : a;
    auto* player = player_sample.human;
    auto* human = native::human_for_owner(owner);
    if (!watched_owner || owner == watched_owner || !read<unsigned>(pair, 0x30) ||
        native::human_for_owner(watched_owner) != player || !native::npc(human) || !on_foot(human) ||
        !on_foot(player) || native::burning({owner, human})) return;

    if (pending_count == pending.size() || admitted_count == admitted.size()) return;
    for (std::size_t i = 0; i < admitted_count; ++i)
        if (admitted[i].owner == owner) return;

    // The character listener copies the original hkContactPoint. Havok's
    // normal points from B to A and its position lies on B's surface.
    const Vec position = read<Vec>(pair, 0x10);
    const Vec normal = math::normalize(read<Vec>(pair, 0x20));
    const float distance = read<float>(pair, 0x2c);
    const Vec player_root = read<Vec>(player, 0x14), human_root = read<Vec>(human, 0x14);
    if (!math::finite(position) || !math::finite(normal) || !std::isfinite(distance) ||
        !math::finite(player_root) || !math::finite(human_root) ||
        !continuous(player_root, player_sample.position, player_sample.step)) return;
    const float side = player_is_a ? -1.f : 1.f;
    Vec direction{normal[0] * side, 0.f, normal[2] * side};
    if (math::dot(direction, direction) < .25f) return;
    direction = math::normalize(direction);
    const auto point = player_is_a ? position : math::add(position, math::mul(normal, distance));
    const auto from_human = math::sub(point, human_root);
    if (math::dot(from_human, from_human) > 9.f ||
        math::dot(direction, math::sub(human_root, player_root)) < -.05f) return;

    Vec player_velocity{}, npc_velocity{};
    if (!incoming_velocity(watched_owner, player_root, player_velocity) ||
        !incoming_velocity(owner, human_root, npc_velocity)) return;
    const Vec relative = math::sub(player_velocity, npc_velocity);
    const float approach = math::dot(player_velocity, direction), closing = math::dot(relative, direction);
    if (approach < .40f || closing < .40f || !can_be_bumped(human, player)) return;
    pending[(first_pending + pending_count) % pending.size()] = {
        owner, watched_owner, human, native::to_sdk(point), native::to_sdk(direction), closing,
        native::next_hit_order(), native::to_sdk(npc_velocity)};
    ++pending_count;
    const float separated = std::sqrt(horizontal_distance_squared(player_root, human_root)) + .20f;
    admitted[admitted_count++] = {owner, separated * separated};
}

// 0x737C10 runs after the character proxies finish stepping. It validates both
// full object handles, loads them in ECX/EDX and passes their 0x40-byte
// deferred listener record in ESI. The original dispatch still runs in full.
__declspec(naked) void dispatch() {
    __asm {
        pushfd
        cmp ecx, watched_owner
        je observed_pair
        cmp edx, watched_owner
        jne original
    observed_pair:
        pushad
        mov ebp, esp
        and esp, -16
        sub esp, 512
        fxsave [esp]
        fninit
        push esi
        call observe
        add esp, 4
        fxrstor [esp]
        mov esp, ebp
        popad
    original:
        popfd
        jmp dword ptr [stock_dispatch]
    }
}

Object destination(Object site) noexcept {
    return read<unsigned char>(site) == 0xe8 ? site + 5 + read<std::int32_t>(site, 1) : nullptr;
}

bool replace(Object expected, Object replacement) noexcept {
    const auto site = native::address(dispatch_call);
    if (destination(site) != expected) return false;
    const auto offset = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(replacement) -
                                                   reinterpret_cast<std::uintptr_t>(site + 5));
    DWORD previous;
    if (!VirtualProtect(site + 1, sizeof offset, PAGE_EXECUTE_READWRITE, &previous)) return false;
    std::memcpy(site + 1, &offset, sizeof offset);
    FlushInstructionCache(GetCurrentProcess(), site, 5);
    DWORD unused;
    VirtualProtect(site + 1, sizeof offset, previous, &unused);
    return true;
}
} // namespace

void clear() noexcept {
    watched_owner = 0;
    player_sample = {};
    game_time = 0.;
    if (++motion_epoch == 0) {
        travel.fill({});
        motion_epoch = 1;
    }
    admitted_count = 0;
    first_pending = pending_count = 0;
}

void sample(float seconds) noexcept {
    const auto human = read<Object>(native::address(0x21703d4));
    if (!std::isfinite(seconds) || seconds <= 0.f || seconds > .25f || !single_player() || !human) {
        if (player_sample.human) clear();
        return;
    }
    const auto owner = read<unsigned>(human, 0x44);
    const auto position = read<Vec>(human, 0x14);
    if (native::human_for_owner(owner) != human || !math::finite(position)) {
        clear();
        return;
    }
    const bool walking = on_foot(human);
    if (player_sample.human != human || (watched_owner && watched_owner != owner) ||
        !continuous(position, player_sample.position, seconds)) {
        clear();
    } else if (walking) {
        watched_owner = owner;
        release_separated(position);
    }
    if (!walking) {
        watched_owner = 0;
        admitted_count = first_pending = pending_count = 0;
    }
    player_sample = {human, position, seconds};
    game_time += seconds;
    if (walking) record_position(owner, position);
    sample_nearby_humans(human, position);
}

native::Vec recent_velocity(native::Object human) noexcept {
    Vec velocity{};
    if (!human || !incoming_velocity(read<unsigned>(human, 0x44), read<Vec>(human, 0x14), velocity))
        return {};
    return native::to_sdk(velocity);
}

bool next(Contact& contact) noexcept {
    while (pending_count) {
        const auto queued = pending[first_pending];
        first_pending = (first_pending + 1) % pending.size();
        --pending_count;
        // The original dispatch may have started its bumped animation in the
        // meantime. Its entry-time eligibility was checked on the contact.
        if (queued.player == watched_owner && native::human_for_owner(queued.owner) == queued.human &&
            on_foot(queued.human) && !(read<unsigned>(queued.human, 0x110c) & 0x2000u)) {
            contact = queued;
            return true;
        }
    }
    return false;
}

bool supported() noexcept {
    constexpr unsigned char next_instructions[]{0x83, 0xc6, 0x40, 0x83, 0xef, 0x01};
    const auto site = native::address(dispatch_call);
    return destination(site) == native::address(original_dispatch) &&
           std::memcmp(site + 5, next_instructions, sizeof next_instructions) == 0;
}

bool install() noexcept {
    if (!supported()) return false;
    stock_dispatch = native::address(original_dispatch);
    return replace(stock_dispatch, reinterpret_cast<Object>(dispatch));
}

bool uninstall() noexcept {
    const auto original = native::address(original_dispatch);
    const bool restored = destination(native::address(dispatch_call)) == original ||
                          replace(reinterpret_cast<Object>(dispatch), original);
    if (restored) clear();
    return restored;
}
} // namespace sr2::bump_native
