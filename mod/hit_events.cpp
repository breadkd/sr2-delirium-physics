#include "hit_events.hpp"
#include "delirium_physics.h"
#include <Windows.h>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

namespace sr2::hit_events {
namespace {
using native::Object;
using native::Ragdoll;
using native::Vec;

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

void __cdecl completed_shot(Object human, Object event, float previous_health, int was_ragdolled) noexcept {
    const auto weapon = load<Object>(event);
    const auto task = weapon_task(weapon);
    const float hp = load<float>(human + 0x1124);
    const int maximum = load<int>(human + 0x1120);
    if (!task || !std::isfinite(hp) || hp <= 0 || !(hp < previous_health) || maximum <= 0)
        return;
    const auto at = load<Vec>(event + 8);
    const auto ray_point = load<Vec>(event + 0x14);
    auto direction = native::subtract(at, ray_point);
    const float length = std::hypot(direction[0], direction[1], direction[2]);
    if (!(length > 1.e-5f) || !std::isfinite(length) || !native::finite(at))
        return;
    for (auto& v : direction)
        v /= length;
    const float force = load<float>(weapon + 0x228);
    const auto owner = load<std::uint32_t>(human + 0x44);
    if (!owner || !std::isfinite(force))
        return;
    const float fraction = hp < maximum ? hp / static_cast<float>(maximum) : 1.f;
    Guard guard;
    try {
        gunshots.push_back({owner, human, native::to_sdk(at), native::to_sdk(direction),
                            100.f + 100.f * fraction, force, task->set, was_ragdolled != 0, task->force,
                            native::next_hit_order()});
    } catch (...) {
        // The original damage and stock response have already run.
    }
}

// SR2's firearm handler supplies EBP=victim and ESI=hit record. Preserve its
// ten original arguments for its own cleanup and use the actual post-damage HP.
__declspec(naked) void firearm_damage() {
    __asm {
        push 0
        push dword ptr [ebp+1124h]
        pushfd
        pushad
        mov ebp,esp
        and esp,-16
        sub esp,512
        fxsave [esp]
        fninit
        push dword ptr [ebp+8]
        call active_before_shot
        add esp,4
        mov dword ptr [ebp+40],eax
        fxrstor [esp]
        mov esp,ebp
        popad
        popfd
        push dword ptr [esp+30h]
        push dword ptr [esp+30h]
        push dword ptr [esp+30h]
        push dword ptr [esp+30h]
        push dword ptr [esp+30h]
        push dword ptr [esp+30h]
        push dword ptr [esp+30h]
        push dword ptr [esp+30h]
        push dword ptr [esp+30h]
        push dword ptr [esp+30h]
        call dword ptr [human_bullet_hit]
        lea esp,[esp+28h]
        pushfd
        pushad
        mov ebp,esp
        and esp,-16
        sub esp,512
        fxsave [esp]
        fninit
        push dword ptr [ebp+40]
        push dword ptr [ebp+36]
        push dword ptr [ebp+4]
        push dword ptr [ebp+8]
        call completed_shot
        add esp,16
        fxrstor [esp]
        mov esp,ebp
        popad
        popfd
        lea esp,[esp+8]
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
           same_bytes(0xd4de50, "\xc2\x08\x00", 3) && same_bytes(0xd4de60, "\xc2\x04\x00", 3);
}

bool install() noexcept {
    if (installed)
        return true;
    if (!supported())
        return false;
    auto linear = native::address(0x715f73);
    auto point = native::address(0x7163b8);
    auto damage = native::address(0x978582);
    DWORD linear_protection{}, point_protection{}, damage_protection{}, unused{};
    if (!VirtualProtect(linear, 5, PAGE_EXECUTE_READWRITE, &linear_protection))
        return false;
    if (!VirtualProtect(point, 5, PAGE_EXECUTE_READWRITE, &point_protection)) {
        VirtualProtect(linear, 5, linear_protection, &unused);
        return false;
    }
    if (!VirtualProtect(damage, 5, PAGE_EXECUTE_READWRITE, &damage_protection)) {
        VirtualProtect(point, 5, point_protection, &unused);
        VirtualProtect(linear, 5, linear_protection, &unused);
        return false;
    }
    wake_body = native::address(0xd58ff0);
    human_bullet_hit = native::address(0x9763c0);
    redirect(linear, &linear_wake);
    redirect(point, &point_wake);
    redirect(damage, &firearm_damage);
    FlushInstructionCache(GetCurrentProcess(), linear, 5);
    FlushInstructionCache(GetCurrentProcess(), point, 5);
    FlushInstructionCache(GetCurrentProcess(), damage, 5);
    VirtualProtect(damage, 5, damage_protection, &unused);
    VirtualProtect(point, 5, point_protection, &unused);
    VirtualProtect(linear, 5, linear_protection, &unused);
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

bool react(const Gunshot& shot, NmAgent* agent, const NmWorld* scene, bool supply_point_push) noexcept {
    if (!agent || !scene || !shot.set || !native::finite(shot.at) || !native::finite(shot.direction) ||
        !std::isfinite(shot.health) || shot.health < 100.f || !std::isfinite(shot.task_force) ||
        shot.task_force <= 0.f || nm_agent_is_dead(agent))
        return false;
    const int part = nm_agent_nearest_part(agent, shot.at.data());
    if (part < 0)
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
        if (nm_agent_apply_impulse(agent, part, shot.at.data(), impulse.data()) < 0)
            return false;
    }
    return nm_agent_task_shot_force(agent, scene, shot.set, part, shot.at.data(),
                                    shot.direction.data(), shot.health, shot.task_force) == 0;
}
} // namespace sr2::hit_events
