#include "hit_events.hpp"
#include "armed_native.hpp"
#include "delirium_physics.h"
#include "player_contact.hpp"
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <string_view>
#include <vector>

namespace sr2::hit_events {
namespace {
using native::Object;
using native::Ragdoll;
using native::Vec;
namespace math = player_contact;

struct Hit {
    int part;
    bool point;
    Vec position, impulse;
};
struct Tracked {
    Ragdoll doll{};
    BodyMap map{};
    std::vector<Hit> hits;
    unsigned skipped{}, errors{};
};

SRWLOCK state_lock = SRWLOCK_INIT;
struct Guard {
    Guard() noexcept { AcquireSRWLockExclusive(&state_lock); }
    ~Guard() { ReleaseSRWLockExclusive(&state_lock); }
};
std::array<Tracked, 12> actors{};
std::deque<Gunshot> gunshots;
void* wake_body{};
void* human_bullet_hit{};
void* human_ray{};
bool installed{};

struct WeaponTask {
    const char* name;
    const char* set;
    float force{50.f}; // The pinned Playroom's fallback for each firearm.
};
std::array<WeaponTask, 5> weapon_tasks{{
    {"pistol", "*"}, {"mp5", "*"}, {"ak47", "POWERFUL_WEAPON"},
    {"shotgun", "SHOTGUN"}, {"sniperrifle", "SNIPER_RIFLE"}
}};

template <class T> T load(const std::byte* from) noexcept {
    T value;
    std::memcpy(&value, from, sizeof(value));
    return value;
}

// 0x98AB90 classifies the animated skeleton. The compact damage record
// (0x97CF30) retains the entrance point and ray origin but omits this result.
// Accept an observation only once for the same full handle and entrance point.
struct RayHit {
    Object human{};
    std::uint32_t owner{}, time{};
    Vec at{}, normal{}, direction{};
    int region{};
};
struct RayHistory {
    std::array<RayHit, 16> recent{};
    unsigned next{};
};
thread_local RayHistory rays;

void __cdecl record_ray(Object human, const Vec* from, const Vec* at, const Vec* normal, int region) noexcept {
    if (!human || region <= 0 || region > 14 || !from || !at || !normal || !native::finite(*at) ||
        !native::finite(*normal))
        return;
    const auto direction = math::normalize(math::sub(*at, *from));
    if (direction != Vec{})
        rays.recent[rays.next++ % rays.recent.size()] =
            {human, load<std::uint32_t>(human + 0x44), GetTickCount(), *at, *normal, direction, region};
}

// Both sites pass the original nine cdecl arguments and select precise mode.
// Retain the resulting EAX, flags, all registers, and the original stack alignment.
__declspec(naked) void firearm_ray() {
    __asm {
        lea esp,[esp-8]
        push dword ptr [esp+2ch]
        push dword ptr [esp+2ch]
        push dword ptr [esp+2ch]
        push dword ptr [esp+2ch]
        push dword ptr [esp+2ch]
        push dword ptr [esp+2ch]
        push dword ptr [esp+2ch]
        push dword ptr [esp+2ch]
        push dword ptr [esp+2ch]
        call dword ptr [human_ray]
        lea esp,[esp+2ch]
        pushfd
        pushad
        mov ebp,esp
        and esp,-16
        sub esp,512
        fxsave [esp]
        fninit
        push dword ptr [ebp+28]
        push dword ptr [ebp+56]
        push dword ptr [ebp+52]
        push dword ptr [ebp+44]
        push dword ptr [ebp+40]
        call record_ray
        add esp,20
        fxrstor [esp]
        mov esp,ebp
        popad
        popfd
        ret
    }
}

// The part numbers match the rig fitter. The last four points disambiguate
// ankles from feet and wrists from hands. Spine part 8 is interpolated.
constexpr std::array landmarks{"Pelvis", "L-Thigh", "L-Calf", "L-Foot", "R-Thigh", "R-Calf",
    "R-Foot", "Spine", "", "Spine1", "Spine2", "Neck", "Head", "L-Clavicle", "L-UpperArmTwist1",
    "L-ForeTwist", "L-Hand", "R-Clavicle", "R-UpperArmTwist1", "R-ForeTwist", "R-Hand",
    "L-Toe0", "R-Toe0", "L-Finger2", "R-Finger2"};
constexpr std::array endpoints{7, 2, 3, 21, 5, 6, 22, 8, 9, 10, 11, 12, 12, 14, 15, 16, 23, 18, 19, 20, 24};
struct BoneFrame {
    Vec at{};
    math::Basis axes{};
    bool valid{};
};
using Bones = std::array<BoneFrame, landmarks.size()>;

Bones read_bones(Object human) noexcept {
    Bones result{};
    const auto anim = load<Object>(human + 0x5e0);
    const int key = anim ? load<int>(anim) : -1;
    if (key < 0)
        return result;
    const auto instance = native::address(0x340d240) + (key % 190) * 0x5e8;
    const auto asset = load<Object>(instance + 0x18), layout = load<Object>(instance + 0x228);
    const auto model = load<Object>(instance + 4);
    if (!asset || !layout || !model || (load<unsigned>(asset + 0x20) & 3) != 3)
        return result;
    const auto records = load<Object>(asset + 0x38), buffer = load<Object>(asset + 0x44);
    const unsigned bytes = load<unsigned>(asset + 0x40);
    const int total = load<int>(asset + 0x24), count = load<int>(layout + 4);
    if (!records || !buffer || count <= 0 || count > total || total > 128)
        return result;
    const auto available = [&](Object at) -> std::size_t {
        const auto offset = reinterpret_cast<std::uintptr_t>(at) - reinterpret_cast<std::uintptr_t>(buffer);
        return offset < bytes ? bytes - offset : 0;
    };
    if (available(records) < 36U * total)
        return result;
    const Vec origin = load<Vec>(human + 0x14);
    const auto axes = load<math::Basis>(human + 0x20);
    if (!native::finite(origin) || std::abs(math::dot(axes[0], math::cross(axes[1], axes[2])) - 1.f) > .12f)
        return result;
    for (int i = 0; i < count; ++i) {
        const int bone = load<short>(layout + 8 + 2 * i);
        if (bone < 0 || bone >= total || load<short>(layout + 0x108 + 2 * bone) != i)
            continue;
        const auto name = load<Object>(records + 36 * bone);
        const auto cap = std::min<std::size_t>(available(name), 32);
        if (!cap)
            continue;
        const auto text = reinterpret_cast<const char*>(name);
        const auto len = strnlen_s(text, cap);
        if (!len || len >= cap)
            continue;
        const auto found = std::find_if(landmarks.begin(), landmarks.end(), [&](const char* candidate) {
            return std::strlen(candidate) == len && _strnicmp(candidate, text, len) == 0;
        });
        if (found == landmarks.end())
            continue;
        const auto matrix = model + 0x30 * i;
        const Vec local = load<Vec>(matrix + 0x24);
        if (!native::finite(local) || math::dot(local, local) > 12.25f)
            continue;
        BoneFrame f;
        f.at = native::to_sdk(math::add(origin, math::turn(axes, local)));
        for (int axis = 0; axis < 3; ++axis)
            f.axes[axis] = math::normalize(native::to_sdk(math::turn(axes, load<Vec>(matrix + 12 * axis))));
        const auto handed = math::dot(f.axes[0], math::cross(f.axes[1], f.axes[2]));
        f.valid = native::finite(f.at) && std::abs(handed) > .95f;
        if (f.valid) {
            f.axes[1] = math::normalize(math::sub(f.axes[1], math::mul(f.axes[0], math::dot(f.axes[0], f.axes[1]))));
            f.axes[2] = math::mul(math::cross(f.axes[0], f.axes[1]), std::copysign(1.f, handed));
        }
        result[found - landmarks.begin()] = f;
    }
    if (result[7].valid && result[9].valid) {
        result[8] = result[7];
        result[8].at = math::mix(result[7].at, result[9].at, .5f);
    }
    return result;
}

bool region_contains(int region, int part) noexcept {
    switch (region) {
    case 1: return part == 12;
    case 2: return part >= 9 && part <= 12;
    case 3: return part == 0;
    case 4: return part == 0 || (part >= 7 && part <= 10);
    case 5: return part == 14;
    case 6: return part == 18;
    case 7: return part == 15 || part == 16;
    case 8: return part == 19 || part == 20;
    case 9: return part == 1;
    // Both right thigh (0x98B6CE) and right shin (0x98B7B8) return 10.
    case 10: return part >= 4 && part <= 6;
    case 11: return part == 2 || part == 3;
    case 13: return part == 20;
    default: return true;
    }
}

void locate_animated(Gunshot& shot) noexcept {
    const auto bones = read_bones(shot.human);
    float best = std::numeric_limits<float>::infinity();
    int sole = -1, candidates = 0;
    for (int i = 0; i < 21; ++i) {
        if (!region_contains(shot.region, i))
            continue;
        sole = i;
        ++candidates;
        const auto& from = bones[i];
        if (!from.valid)
            continue;
        const auto& end = bones[endpoints[i]];
        const auto d = math::sub(end.valid ? end.at : from.at, from.at);
        const float t = std::clamp(math::dot(d, math::sub(shot.at, from.at)) /
                                       std::max(math::dot(d, d), 1.e-10f), 0.f, 1.f);
        const float dist = math::length(math::sub(shot.at, math::add(from.at, math::mul(d, t))));
        if (dist < best && dist < .5f) {
            best = dist;
            shot.part = i;
        }
    }
    if (shot.part < 0 && (candidates == 1 || shot.region == 10 || shot.region == 11))
        shot.part = candidates == 1 ? sole : (shot.region == 10 ? 4 : 2);
    if (shot.part < 0 || !std::isfinite(best))
        return;
    const auto& frame = bones[shot.part];
    shot.bone = shot.part;
    shot.bone_local = math::unturn(frame.axes, math::sub(shot.at, frame.at));
    shot.normal_local = math::unturn(frame.axes, shot.normal);
}

Tracked* find(const Ragdoll& doll) noexcept {
    for (auto& actor : actors)
        if (actor.doll.record == doll.record && native::same_instance(actor.doll, doll))
            return &actor;
    return nullptr;
}

void clear(Tracked& actor) noexcept {
    actor.doll = {};
    actor.hits.clear();
    actor.skipped = actor.errors = 0;
}

const WeaponTask* weapon_task(Object weapon) noexcept {
    const auto table = load<Object>(native::address(0x22d7bcc));
    const auto count = load<unsigned>(native::address(0x22d7bd0));
    const auto offset = reinterpret_cast<std::uintptr_t>(weapon) - reinterpret_cast<std::uintptr_t>(table);
    if (!table || !weapon || offset % 0x498 || offset / 0x498 >= count)
        return nullptr;
    // SR2 parses Weapon_Class into +0x34 and Inv_Slot into +0x3C. Its
    // McManus uses rifle class and the special/launcher inventory slot.
    const auto cls = load<unsigned>(weapon + 0x34);
    if (cls >= 4)
        return nullptr;
    return &weapon_tasks[cls == 2 && load<unsigned>(weapon + 0x3c) == 6 ? 4 : cls];
}

// Called under state_lock. The game can recycle a native slot between our
// updates, so a pointer match alone is insufficient to identify the owner.
Tracked* tracked_body(Object body, std::size_t& index) noexcept {
    for (auto& actor : actors) {
        const auto& doll = actor.doll;
        if (!doll.owner)
            continue;
        for (std::size_t i = 0; i < doll.bodies.size(); ++i) {
            if (doll.bodies[i] != body)
                continue;
            if (load<std::uint32_t>(doll.record + 0xf70) != doll.owner ||
                load<unsigned char>(doll.record + 0x1108) != 1 ||
                load<unsigned>(doll.record + 0xf7c) != doll.bodies.size())
                break;
            const auto list = load<Object>(doll.record + 0xf74);
            if (!list || load<Object>(list + i * sizeof(Object)) != body)
                break;
            index = i;
            return &actor;
        }
    }
    return nullptr;
}

void __cdecl collect(Object body, const Vec* velocity_change, const Vec* at) noexcept {
    Guard guard;
    std::size_t i;
    auto* actor = tracked_body(body, i);
    if (!actor)
        return;
    // A native writer that can actually change the body belongs to the
    // ordinary velocity relay. Only these verified empty methods discard it.
    const auto table = load<Object>(body + 0xd0);
    if (native::motion_type(body) != 6 || !table ||
        load<Object>(table + (at ? 0x4c : 0x48)) != native::address(at ? 0xd4de50 : 0xd4de60)) {
        ++actor->skipped;
        return;
    }
    const auto& binding = actor->map[i];
    if (!native::finite(*velocity_change) || (at && !native::finite(*at)) ||
        binding.part < 0 || binding.part >= 21 || !(binding.mass > 0)) {
        ++actor->errors;
        return;
    }
    auto impulse = native::to_sdk(*velocity_change);
    for (auto& axis : impulse)
        axis *= binding.mass;
    if (!native::finite(impulse)) {
        ++actor->errors;
        return;
    }
    if (impulse == Vec{})
        return;
    try {
        actor->hits.push_back({binding.part, at != nullptr, at ? native::to_sdk(*at) : Vec{}, impulse});
    } catch (...) {
        ++actor->errors;
    }
}

// SR2's whole-ragdoll and nearest-four-body routines have already chosen
// ESI's body, computed the change in velocity, and selected any contact point.
// These are locals of those two routines for every gameplay caller. Capture
// them before the empty keyframed method discards the intended body impulse.
// Preserve the game's live x87/SSE register file and tail-call its original wake.
__declspec(naked) void linear_wake() {
    __asm {
        pushfd
        pushad
        mov ebp, esp
        and esp, -16
        sub esp, 512
        fxsave [esp]
        fninit
        lea eax, [ebp + 40 + 030h]
        push 0
        push eax
        push esi
        call collect
        add esp, 12
        fxrstor [esp]
        mov esp, ebp
        popad
        popfd
        jmp dword ptr [wake_body]
    }
}
__declspec(naked) void point_wake() {
    __asm {
        pushfd
        pushad
        mov ebp, esp
        and esp, -16
        sub esp, 512
        fxsave [esp]
        fninit
        lea ecx, [ebp + 40 + 0c0h]
        lea edx, [ebp + 40 + 05ch]
        push ecx
        push edx
        push esi
        call collect
        add esp, 12
        fxrstor [esp]
        mov esp, ebp
        popad
        popfd
        jmp dword ptr [wake_body]
    }
}

int __cdecl active_before_shot(Object human) noexcept {
    const auto owner = load<std::uint32_t>(human + 0x44);
    const auto first = native::address(0x29600f0);
    for (int i = 0; i < 12; ++i) {
        const auto rec = first + 0x12a0 * i;
        if (load<std::uint32_t>(rec + 0xf70) == owner && load<unsigned char>(rec + 0x1108) == 1)
            return 1;
    }
    return 0;
}

struct BeforeDamage {
    Gunshot shot;
    float previous_health{};
};
static_assert(sizeof(BeforeDamage) + alignof(BeforeDamage) - 1 <= 0x88 && alignof(BeforeDamage) <= 8);

void __cdecl capture_shot(BeforeDamage* before, Object human, Object event) noexcept {
    *before = {};
    auto& shot = before->shot;
    const auto weapon = load<Object>(event);
    const auto task = weapon_task(weapon);
    if (!task)
        return;
    const auto at = load<Vec>(event + 8);
    const auto ray_point = load<Vec>(event + 0x14);
    auto direction = native::subtract(at, ray_point);
    const float length = std::hypot(direction[0], direction[1], direction[2]);
    if (!(length > 1.e-5f) || !std::isfinite(length) || !native::finite(at))
        return;
    for (auto& v : direction)
        v /= length;
    const auto owner = load<std::uint32_t>(human + 0x44);
    if (native::human_for_owner(owner) != human)
        return;
    before->previous_health = load<float>(human + 0x1124);
    shot.owner = owner;
    shot.human = human;
    shot.at = native::to_sdk(at);
    shot.direction = native::to_sdk(direction);
    shot.normal = math::mul(shot.direction, -1.f);
    shot.weapon_force = load<float>(weapon + 0x228);
    shot.set = task->set;
    shot.task_force = task->force;
    shot.was_ragdolled = active_before_shot(human) != 0;
    // The damage response can replace the NPC's attack order and unequip the
    // held item before a ragdoll exists. Read the genuine pre-hit combat state.
    if (before->previous_health > 0.f && std::isfinite(before->previous_health) && native::npc(human))
        armed_native::note_firearm_target(human);
    // The callbacks share a thread. A ray that missed or was used by a
    // different victim/entry point must never supply this victim's body side.
    const DWORD now = GetTickCount();
    for (unsigned i = 0; i < rays.recent.size(); ++i) {
        // An occlusion pass can test several humans before it dispatches
        // damage. Match the most recent successful result for this exact ray.
        auto& ray = rays.recent[(rays.next - i - 1) % rays.recent.size()];
        if (ray.human != human || ray.owner != owner || now - ray.time >= 100 ||
            math::length(math::sub(ray.at, at)) >= .002f || math::dot(direction, ray.direction) < .98f)
            continue;
        shot.region = ray.region;
        const auto normal = math::normalize(native::to_sdk(ray.normal));
        if (normal != Vec{} && math::dot(normal, shot.direction) < 0.f)
            shot.normal = normal;
        ray = {};
        break;
    }
    locate_animated(shot);
}

void __cdecl completed_shot(BeforeDamage* before) noexcept {
    auto& shot = before->shot;
    if (!shot.owner || native::human_for_owner(shot.owner) != shot.human)
        return;
    const auto hp = load<float>(shot.human + 0x1124);
    const int maximum = load<int>(shot.human + 0x1120);
    if (!std::isfinite(hp) || hp <= 0 || !(hp < before->previous_health) || maximum <= 0 ||
        !std::isfinite(shot.weapon_force))
        return;
    const float fraction = hp < maximum ? hp / static_cast<float>(maximum) : 1.f;
    shot.health = 100.f + 100.f * fraction;
    Guard guard;
    try {
        shot.order = native::next_hit_order();
        gunshots.push_back(shot);
    } catch (...) {
        // The original damage and stock response have already run.
    }
}

// SR2's firearm handler supplies EBP=victim and ESI=hit record. Preserve its
// ten original arguments for its own cleanup and use the actual post-damage HP.
__declspec(naked) void firearm_damage() {
    __asm {
        lea esp,[esp-88h]
        pushfd
        pushad
        mov ebp,esp
        and esp,-16
        sub esp,512
        fxsave [esp]
        fninit
        push dword ptr [ebp+4]
        push dword ptr [ebp+8]
        lea eax,[ebp+43]
        and eax,-8
        push eax
        call capture_shot
        add esp,12
        fxrstor [esp]
        mov esp,ebp
        popad
        popfd
        push dword ptr [esp+0b0h]
        push dword ptr [esp+0b0h]
        push dword ptr [esp+0b0h]
        push dword ptr [esp+0b0h]
        push dword ptr [esp+0b0h]
        push dword ptr [esp+0b0h]
        push dword ptr [esp+0b0h]
        push dword ptr [esp+0b0h]
        push dword ptr [esp+0b0h]
        push dword ptr [esp+0b0h]
        call dword ptr [human_bullet_hit]
        lea esp,[esp+28h]
        pushfd
        pushad
        mov ebp,esp
        and esp,-16
        sub esp,512
        fxsave [esp]
        fninit
        lea eax,[ebp+43]
        and eax,-8
        push eax
        call completed_shot
        add esp,4
        fxrstor [esp]
        mov esp,ebp
        popad
        popfd
        lea esp,[esp+88h]
        ret
    }
}

bool same_bytes(std::uintptr_t location, const char* bytes, std::size_t count) noexcept {
    return std::memcmp(native::address(location), bytes, count) == 0;
}
void redirect(Object instruction, const void* target) noexcept {
    auto offset = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(target) -
                                             reinterpret_cast<std::uintptr_t>(instruction + 5));
    std::memcpy(instruction + 1, &offset, sizeof(offset));
}
} // namespace

bool supported() noexcept {
    if (installed)
        return true;
    return same_bytes(0x715f69, "\x0f\x59\x4c\x24\x30\x0f\x29\x4c\x24\x40\xe8\x78\x30\x64\x00", 15) &&
           same_bytes(0x715f78, "\x8b\x4c\x24\x2c\x8b\x01\x8b\x40\x48", 9) &&
           same_bytes(0x7163a9, "\x0f\x29\x8c\x24\xb0\x00\x00\x00\xd9\x9c\x24\xcc\x00\x00\x00"
                                "\xe8\x33\x2c\x64\x00", 20) &&
           same_bytes(0x7163bd, "\x8b\x87\xd0\x00\x00\x00\x8b\x40\x4c", 9) &&
           same_bytes(0x978576, "\x8b\x0e\x8d\x5e\x08\xd9\x1c\x24\x57\x55\x8b\xd3\xe8\x39\xde\xff\xff", 17) &&
           same_bytes(0x9bc2c4, "\x56\xe8\xc6\xe8\xfc\xff\x83\xc4\x24\x85\xc0", 11) &&
           same_bytes(0x9bc3a9, "\x56\xe8\xe1\xe7\xfc\xff\x8b\x8c\x24\x28\x01\x00\x00", 13) &&
           same_bytes(0xd4de50, "\xc2\x08\x00", 3) && same_bytes(0xd4de60, "\xc2\x04\x00", 3);
}

bool install() noexcept {
    if (installed)
        return true;
    if (!supported())
        return false;
    struct Site { Object code; void (*target)(); DWORD protection{}; };
    std::array<Site, 5> sites{{
        {native::address(0x715f73), linear_wake}, {native::address(0x7163b8), point_wake},
        {native::address(0x978582), firearm_damage}, {native::address(0x9bc2c5), firearm_ray},
        {native::address(0x9bc3aa), firearm_ray}}};
    std::size_t writable = 0;
    DWORD unused{};
    const auto restore = [&] {
        // Two of the calls share a page, so restore protections in reverse order.
        while (writable) {
            auto& s = sites[--writable];
            VirtualProtect(s.code, 5, s.protection, &unused);
        }
    };
    for (auto& s : sites) {
        if (!VirtualProtect(s.code, 5, PAGE_EXECUTE_READWRITE, &s.protection)) {
            restore();
            return false;
        }
        ++writable;
    }
    wake_body = native::address(0xd58ff0);
    human_bullet_hit = native::address(0x9763c0);
    human_ray = native::address(0x98ab90);
    for (const auto& s : sites) {
        redirect(s.code, s.target);
        FlushInstructionCache(GetCurrentProcess(), s.code, 5);
    }
    restore();
    nm_set_headshot_kills(0); // SR2 decides whether every hit, including a headshot, is fatal.
    installed = true;
    return true;
}

Binding capture(Object body, int part) noexcept {
    // 0x703580 reads lane W of motion+0xC0. Both SR2 impulse paths
    // invert it to get the original rigid body's mass in kilograms.
    const float inverse = load<float>(body + 0x19c);
    const float mass = std::isfinite(inverse) && inverse > 0 ? 1.0f / inverse : 0.0f;
    return {part, std::isfinite(mass) ? mass : 0.0f};
}

void attach(const Ragdoll& doll, const BodyMap& map) noexcept {
    if (!doll.owner || !doll.record)
        return;
    Guard guard;
    for (auto& actor : actors)
        if (actor.doll.record == doll.record) {
            clear(actor);
            actor.doll = doll;
            actor.map = map;
            return;
        }
    for (auto& actor : actors)
        if (!actor.doll.owner) {
            actor.doll = doll;
            actor.map = map;
            return;
        }
}

void detach(const Ragdoll& doll) noexcept {
    Guard guard;
    if (auto* actor = find(doll))
        clear(*actor);
}

std::uint32_t owned_keyframed_proxy(Object body) noexcept {
    if (!body)
        return 0;
    AcquireSRWLockShared(&state_lock);
    std::size_t index;
    const auto* actor = tracked_body(body, index);
    const auto owner = actor && native::motion_type(body) == 6 ? actor->doll.owner : 0u;
    ReleaseSRWLockShared(&state_lock);
    return owner;
}

Report apply(const Ragdoll& doll, NmAgent* agent) noexcept {
    Report report;
    std::vector<Hit> pending;
    {
        Guard guard;
        auto* actor = find(doll);
        if (!actor)
            return report;
        pending.swap(actor->hits);
        report.skipped = actor->skipped;
        report.errors = actor->errors;
        actor->skipped = actor->errors = 0;
    }
    for (auto& hit : pending) {
        float rotation[4];
        // A pure linear impulse acts at the Delirium body's centre. A point
        // impulse uses the contact on the limb that SR2 actually selected.
        if (!agent || (!hit.point && nm_agent_get_part_transform(agent, hit.part, hit.position.data(), rotation) < 0) ||
            nm_agent_apply_impulse(agent, hit.part, hit.position.data(), hit.impulse.data()) < 0) {
            ++report.errors;
            continue;
        }
        if (hit.point)
            ++report.point;
        else
            ++report.linear;
        report.impulse += std::hypot(hit.impulse[0], hit.impulse[1], hit.impulse[2]);
        if (report.first_part < 0) {
            report.first_part = hit.part;
            report.first_at = hit.position;
            report.first_impulse = hit.impulse;
        }
    }
    return report;
}

bool next_shot(Gunshot& out) noexcept {
    Guard guard;
    if (gunshots.empty())
        return false;
    out = gunshots.front();
    gunshots.pop_front();
    return true;
}

bool load_weapon_tasks(const std::filesystem::path& gta_iv) noexcept {
    for (auto& task : weapon_tasks)
        task.force = 50.f;
    try {
        std::error_code error;
        const auto root = std::filesystem::is_directory(gta_iv, error) ? gta_iv : gta_iv.parent_path();
        const auto file = root / "common" / "data" / "WeaponInfo.xml";
        if (!std::filesystem::is_regular_file(file, error))
            return false;
        const auto path = file.u8string();
        if (nm_weapons_load_info(reinterpret_cast<const char*>(path.c_str())) <= 0)
            return false;
        bool complete = true;
        for (auto& task : weapon_tasks) {
            float values[7]{};
            char set[32]{};
            const auto index = nm_weapon_find(task.name);
            if (index >= 0 && nm_weapon_get(index, nullptr, 0, set, sizeof(set), values) == 0 &&
                std::strcmp(set, task.set) == 0 &&
                std::isfinite(values[0]) && values[0] > 0)
                task.force = values[0];
            else
                complete = false;
        }
        return complete;
    } catch (...) {
        return false;
    }
}

namespace {
struct Surface { Vec point{}, normal{}; };

Surface capsule_surface(Vec p, Vec outward, float radius, float half) noexcept {
    const Vec spine{0.f, std::clamp(p[1], -half, half), 0.f};
    auto n = math::normalize(math::sub(p, spine));
    if (n == Vec{}) {
        n = outward;
        if (std::abs(spine[1]) < half)
            n[1] = 0;
        n = math::normalize(n);
        if (n == Vec{})
            n = {1, 0, 0};
    }
    return {math::add(spine, math::mul(n, radius)), n};
}

Surface box_surface(Vec p, Vec outward, Vec half) noexcept {
    Vec q{};
    for (int k = 0; k < 3; ++k)
        q[k] = std::clamp(p[k], -half[k], half[k]);
    const auto outside = math::normalize(math::sub(p, q));
    if (outside != Vec{})
        return {q, outside};
    int axis = 0;
    for (int k = 1; k < 3; ++k) {
        const float diff = (half[k] - std::abs(p[k])) - (half[axis] - std::abs(p[axis]));
        if (diff < -.0001f || (std::abs(diff) <= .0001f && std::abs(outward[k]) > std::abs(outward[axis])))
            axis = k;
    }
    Vec normal{};
    normal[axis] = std::copysign(1.f, p[axis] != 0.f ? p[axis] : outward[axis]);
    q[axis] = half[axis] * normal[axis];
    return {q, normal};
}

// A ray from outside a convex fitted shape finds its front surface. This also
// handles the case where SR2's coarser volume placed the entrance behind the
// fitted center. Its nearest point alone would land on the back of the limb.
Surface facing_surface(Vec p, Vec outward, float radius, float half, Vec box) noexcept {
    const auto project = [&](Vec at) {
        return box == Vec{} ? capsule_surface(at, outward, radius, half) : box_surface(at, outward, box);
    };
    const auto closest = project(p);
    if (math::dot(closest.normal, outward) >= .3f || outward == Vec{})
        return closest;
    const float reach = (box == Vec{} ? radius + half : math::length(box)) * 2.f + math::length(p) + .01f;
    const Vec start = math::add(p, math::mul(outward, reach));
    float travel = 0.f;
    // Distance to a convex body is a conservative step along any unit ray.
    for (int i = 0; i < 36 && travel < 2.f * reach; ++i) {
        const Vec at = math::sub(start, math::mul(outward, travel));
        const auto hit = project(at);
        const float gap = math::dot(math::sub(at, hit.point), hit.normal);
        if (gap <= .0002f)
            return hit;
        travel += gap;
    }
    return closest;
}

ShotLocation resolve(const Gunshot& shot, NmAgent* agent, std::span<const std::array<float, 2>> sizes) noexcept {
    ShotLocation out;
    Vec at = shot.at, outward = shot.normal;
    if (outward == Vec{})
        outward = math::normalize(math::mul(shot.direction, -1.f));
    if (shot.bone >= 0 && shot.bone < static_cast<int>(landmarks.size()) && shot.human &&
        native::human_for_owner(shot.owner) == shot.human) {
        const auto bone = read_bones(shot.human)[shot.bone];
        if (bone.valid) {
            at = math::add(bone.at, math::turn(bone.axes, shot.bone_local));
            outward = math::normalize(math::turn(bone.axes, shot.normal_local));
        }
    }
    std::array<native::Frame, 21> frames{};
    if (sizes.size() == frames.size() &&
        nm_agent_get_capsule_transforms(agent, frames.front().data(), 21) == 21) {
        float best = std::numeric_limits<float>::infinity();
        for (int part = 0; part < 21; ++part) {
            if (!region_contains(shot.region, part))
                continue;
            const auto& frame = frames[part];
            const auto axes = math::basis(frame.data() + 3);
            const Vec center{frame[0], frame[1], frame[2]};
            const float radius = sizes[part][0], half = sizes[part][1];
            if (!(radius > 0.f) || !(half >= 0.f))
                continue;
            Vec box{};
            if ((part == 3 || part == 6) && nm_agent_get_part_body(agent, part, nullptr, nullptr, box.data()) != 2)
                box = {};
            const Vec local = math::unturn(axes, math::sub(at, center));
            const auto surface = facing_surface(local, math::unturn(axes, outward), radius, half, box);
            // Adjacent fitted shapes overlap at the elbow, wrist and knee. A
            // live named bone breaks ties within two centimeters of their skin.
            const float score = math::length(math::sub(local, surface.point)) + (part == shot.part ? 0.f : .02f);
            if (score < best) {
                best = score;
                out.part = part;
                out.at = math::add(center, math::turn(axes, surface.point));
                out.normal = math::normalize(math::turn(axes, surface.normal));
            }
        }
        if (out.part >= 0)
            out.source = shot.region ? "sr2-region" : (shot.bone >= 0 ? "sr2-bone" : "fitted-surface");
    }
    if (out.part < 0) {
        out.part = shot.part >= 0 ? shot.part : nm_agent_nearest_part(agent, at.data());
        out.at = at;
        out.normal = outward;
        out.source = "native-point";
    }
    Vec center{};
    std::array<float, 4> rotation{};
    if (out.part < 0 || !native::finite(out.at) || !native::finite(out.normal) ||
        nm_agent_get_part_transform(agent, out.part, center.data(), rotation.data()) != 0)
        return {};
    out.local = math::unturn(math::basis(rotation.data()), math::sub(out.at, center));
    return out;
}
} // namespace

bool react(const Gunshot& shot, NmAgent* agent, const NmWorld* scene, bool supply_point_push,
           ShotLocation* location, std::span<const std::array<float, 2>> fitted_capsules, Vec incoming) noexcept {
    if (location)
        *location = {};
    if (!agent || !scene || !shot.set || !native::finite(shot.at) || !native::finite(shot.direction) ||
        !std::isfinite(shot.health) || shot.health < 100.f || !std::isfinite(shot.task_force) ||
        shot.task_force <= 0.f || nm_agent_is_dead(agent) ||
        (shot.human && native::human_for_owner(shot.owner) != shot.human))
        return false;
    auto hit = resolve(shot, agent, fitted_capsules);
    if (hit.part < 0)
        return false;
    if (supply_point_push) {
        // Only the shot for which this mod requested a new native body can
        // arrive here. The original event had no ragdoll to receive its push.
        // Use the same unit-direction times weapon force as the SDK's shoot.
        const float length = std::hypot(shot.direction[0], shot.direction[1], shot.direction[2]);
        if (!(length > 0.f) || !std::isfinite(length))
            return false;
        auto impulse = shot.direction;
        for (auto& axis : impulse)
            axis = (axis / length) * shot.task_force;
        if (nm_agent_apply_impulse(agent, hit.part, hit.at.data(), impulse.data()) < 0)
            return false;
    }
    const int reaction = nm_agent_task_moving_shot(agent, scene, shot.set, hit.part, hit.at.data(),
                                                  shot.direction.data(), shot.health, shot.task_force,
                                                  incoming.data());
    if (reaction < 0)
        return false;
    hit.moving_balance = reaction == 1;
    if (location)
        *location = hit;
    return true;
}
} // namespace sr2::hit_events
