#include "armed_native.hpp"
#include "armed_response.hpp"
#include "driver.hpp"
#include "player_contact.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace sr2::armed_native {
namespace {
using native::Object;
using native::Ragdoll;
using native::Vec;
namespace math = player_contact;

template<class T> T read(Object bytes, unsigned offset = 0) noexcept {
    T value;
    std::memcpy(&value, bytes + offset, sizeof(value));
    return value;
}

struct Equipped {
    Object item{}, instance{}, info{};
    Weapon identity{};
};

struct TargetMemory {
    Weapon weapon{};
    Object human{};
    DWORD time{};
    bool retained{};
};
SRWLOCK memory_lock = SRWLOCK_INIT;
std::array<TargetMemory, 4096> targets{};

bool same(const Weapon& a, const Weapon& b) noexcept {
    return a.owner == b.owner && a.target == b.target && a.item == b.item && a.kind == b.kind && a.left == b.left;
}

float distance(Vec a, Vec b) noexcept { return std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]); }

bool available() noexcept {
    if (!can_retain_wounded_weapon() || read<unsigned char>(native::address(0x2527d14)) ||
        read<unsigned char>(native::address(0x2527d15)) ||
        (read<unsigned char>(native::address(0x2528b48)) && !read<unsigned char>(native::address(0x2528b49))))
        return false;
    using Coop = unsigned char(__cdecl*)();
    using Partner = Object(__cdecl*)();
    return !reinterpret_cast<Coop>(native::address(0x7f7ad0))() &&
           !reinterpret_cast<Partner>(native::address(0x9d7bd0))();
}

bool local_actor(Object human) noexcept {
    const auto owns = native::address(0x806720), follower = native::address(0x98e8a0);
    unsigned char owned, follows_player;
    __asm {
        mov eax, human
        call owns
        mov owned, al
        mov edx, human
        call follower
        mov follows_player, al
    }
    return owned && !follows_player;
}

bool actor_target(Object human, std::uint32_t owner, Object& player) noexcept {
    if (!available() || !native::npc(human) || native::human_for_owner(owner) != human ||
        read<unsigned char>(human, 0x3cc) != 2 || (read<unsigned>(human, 0x80) & 0x0b) ||
        read<unsigned>(human, 0xd74) || !local_actor(human) || native::dead({owner, human}) ||
        native::burning({owner, human}))
        return false;
    player = read<Object>(native::address(0x21703d4));
    if (!player || player == human || !read<Object>(player, 0x5e0))
        return false;
    const auto target = read<unsigned>(player, 0x44);
    return native::human_for_owner(target) == player && read<unsigned>(human, 0xaf0) == target &&
           !native::dead({target, player});
}

bool combat_order(Object human) noexcept {
    // The native attack order's point-only flag explicitly has no human target.
    return read<unsigned char>(human, 0x149) == 0x0d && !(read<unsigned char>(human, 0x150) & 0x20);
}

int asset_bone(Object asset, const char* name) noexcept {
    const auto lookup = native::address(0xce0c80);
    int bone;
    __asm {
        mov edi, asset
        push name
        call lookup
        mov bone, eax
    }
    return bone;
}

bool rendered_torso(Object player, Vec& target, std::array<Vec, 4>* opponent = nullptr) noexcept {
    const auto animation = read<Object>(player, 0x5e0);
    const int handle = animation ? read<int>(animation) : -1;
    if (handle < 0) return false;
    const auto rig = native::address(0x340d240) + (handle % 190) * 0x5e8;
    const auto asset = read<Object>(rig, 0x18), layout = read<Object>(rig, 0x228), model = read<Object>(rig, 4);
    if (!asset || !layout || !model || (read<unsigned>(asset, 0x20) & 3) != 3 || !read<Object>(asset, 0x38))
        return false;
    const int total = read<int>(asset, 0x24), count = read<int>(layout, 4);
    if (count <= 0 || count > total || total > 128) return false;
    const auto origin = read<Vec>(player, 0x14);
    const auto axes = read<math::Basis>(player, 0x20);
    const float determinant = math::dot(axes[0], math::cross(axes[1], axes[2]));
    if (!native::finite(origin) || !std::isfinite(determinant) || std::abs(determinant - 1.f) > .12f)
        return false;
    // The original generic AI aim point can be the player's ground origin.
    // Resolve an actual visible spine joint through both maps of this frame's
    // active LOD; streamed outfits and lower detail may omit the upper joint.
    const auto joint = [&](const char* name, Vec& point) noexcept {
        const int bone = asset_bone(asset, name);
        if (bone < 0 || bone >= total) return false;
        const int compact = read<short>(layout, 0x108 + 2 * bone);
        if (compact < 0 || compact >= count || read<short>(layout, 8 + 2 * compact) != bone) return false;
        const auto row = model + 0x30 * compact;
        const auto local = read<Vec>(row, 0x24);
        const auto basis = read<math::Basis>(row);
        const float volume = math::dot(basis[0], math::cross(basis[1], basis[2]));
        if (!native::finite(local) || math::dot(local, local) > 12.25f || !std::isfinite(volume) ||
            std::abs(volume) < 1.e-6f) return false;
        point = math::add(origin, math::turn(axes, local));
        return native::finite(point);
    };
    if (!joint("Spine2", target) && !joint("Spine1", target) && !joint("Spine", target)) return false;
    if (opponent) {
        *opponent = {};
        Vec pelvis{}, spine{}, head{};
        const bool has_pelvis = joint("Pelvis", pelvis);
        const bool has_spine = joint("Spine", spine) || joint("Spine1", spine);
        if ((has_pelvis || has_spine) && (joint("Head", head) || joint("Neck", head))) {
            if (!has_pelvis) pelvis = spine;
            if (!has_spine) spine = pelvis;
            *opponent = {pelvis, spine, target, head};
        }
    }
    return true;
}

bool equipped(Object human, Object player, Equipped& out, bool changing_order = false) noexcept {
    const auto item = read<Object>(human, 0x10cc);
    if (!item) return false;
    const auto handle = read<unsigned>(item, 0x44);
    const auto instance = read<Object>(item, 0xc4);
    if (!handle || read<Object>(native::address(0x2149c64) + 16 * (handle & 0xfff)) != item || !instance)
        return false;
    const auto info = read<Object>(instance, 8), mesh = read<Object>(item, 0xbc);
    if (!info || !mesh || !read<Object>(mesh, 0x18) || read<int>(mesh, 0x20) < 0 ||
        !read<Object>(human, 0x5e0) || read<short>(human, 0xca4) < 0 ||
        (!changing_order && read<unsigned char>(human, 0x10c8)))
        return false;
    const int kind = read<int>(info, 0x34);
    const float range = read<float>(info, 0xe4);
    // Retail's eight paired pistol/SMG definitions share one magazine and one
    // inventory item. A separate 'draw both hands' prop would still occupy the
    // covering hand even when the genuine secondary pistol is holstered.
    const auto weapon_flags = read<unsigned>(info, 0x0c);
    const bool dual = (read<unsigned char>(instance, 0x0d) & 1) != 0;
    if (kind < 0 || kind > 3 || !std::isfinite(range) || range <= 0.f ||
        (dual && (kind > 1 || !(weapon_flags & 0x800000u) || (read<unsigned>(info, 0x10) & 0x80u))))
        return false;
    // Primary attachment 0x9C31B0 swaps the selected hand when h+CC bit 30
    // is active. This applies to the rendered gun and to its native muzzle.
    const bool left = (read<unsigned>(human, 0xcc) & 0x40000000u) != 0;
    const int mode = read<int>(info, 0xcc);
    const auto trigger = mode >= 0 && mode <= 3 ? static_cast<Trigger>(mode) : Trigger::unknown;
    const auto refire = read<std::uint16_t>(info, 0xee);
    const auto minimum = read<std::uint16_t>(info, 0xf0), maximum = read<std::uint16_t>(info, 0xf2);
    const bool npc_timing = minimum != 0xffff && maximum != 0xffff;
    out = {item, instance, info, {read<unsigned>(human, 0x44), read<unsigned>(player, 0x44), handle, kind,
           left, range, trigger, refire * .001f, npc_timing ? minimum * .001f : -1.f,
           npc_timing ? maximum * .001f : -1.f}};
    return true;
}

TargetMemory memory(std::uint32_t owner) noexcept {
    AcquireSRWLockShared(&memory_lock);
    auto result = targets[owner & 0xfff];
    ReleaseSRWLockShared(&memory_lock);
    return result;
}

bool active(const Ragdoll& doll, Equipped& out, Object& player) noexcept {
    if (!doll.record || !actor_target(doll.human, doll.owner, player) ||
        read<unsigned char>(doll.human, 0x595) != 1 || !equipped(doll.human, player, out, true))
        return false;
    if (combat_order(doll.human)) return true;
    const auto state = memory(doll.owner);
    // A wounded combatant can take up a world spot while preserving its target.
    // The same order on an unrelated NPC gives no shooting intent.
    return read<unsigned char>(doll.human, 0x149) == 0x0a && state.retained &&
           state.human == doll.human && same(state.weapon, out.identity);
}

bool visible(std::uint32_t observer, std::uint32_t subject) noexcept {
    const auto query = native::address(0x453730), start = native::address(0x453400);
    int result;
    __asm {
        mov esi, subject
        mov edi, observer
        call query
        mov result, eax
    }
    // Same cache and return states as the original los_check_do Lua binding.
    if (result == 0) {
        __asm {
            push 1
            mov eax, subject
            mov ecx, observer
            call start
            add esp, 4
        }
    }
    return result == 2;
}

bool tag(Object human, Vec& origin, Vec& forward) noexcept {
    alignas(16) std::array<float, 9> axes{};
    float* pos = origin.data();
    float* mat = axes.data();
    const auto get = native::address(0x9c4430);
    unsigned char ok;
    __asm {
        push mat
        push pos
        mov eax, human
        call get
        add esp, 8
        mov ok, al
    }
    if (!ok || !native::finite(origin)) return false;
    forward = {axes[6], axes[7], axes[8]};
    const float length = distance(forward, {});
    if (!std::isfinite(length) || length < .01f) return false;
    for (auto& coordinate : forward) coordinate /= length;
    return true;
}

struct Shot {
    Object human{}, instance{};
    void* return_address{};
    unsigned rounds{};
};
thread_local Shot* current{};
Object volatile firing_human{};
Object original_drop{}, original_authority{}, original_round{}, original_stow{}, original_dual{};
Object other_lock_checks{};
bool installed{};

bool __cdecl retain_for_wound(Object human) noexcept {
    if (!human || !available()) return false;
    const auto owner = read<unsigned>(human, 0x44);
    const bool attacking = combat_order(human);
    if (!attacking && read<unsigned char>(human, 0x149) != 0x0a) return false;
    Object player{};
    Equipped item{};
    if (!actor_target(human, owner, player) || !equipped(human, player, item)) return false;
    const auto now = GetTickCount();
    AcquireSRWLockExclusive(&memory_lock);
    auto& slot = targets[owner & 0xfff];
    // The attack order is direct, current intent. A world-spot order needs the
    // same real item and target witnessed immediately before incoming damage.
    const bool matched = attacking || (slot.human == human && now - slot.time <= 500 &&
                                       !slot.retained && same(slot.weapon, item.identity));
    if (matched) slot = {item.identity, human, now, true};
    else if (slot.human == human) slot = {};
    ReleaseSRWLockExclusive(&memory_lock);
    return matched;
}

bool __cdecl retain_during_order_change(Object human) noexcept {
    if (!human || read<unsigned char>(human, 0x595) || read<unsigned char>(human, 0x149) != 0x0a) return false;
    const auto owner = read<unsigned>(human, 0x44);
    const auto state = memory(owner);
    if (state.human != human || state.retained || GetTickCount() - state.time > 500) return false;
    Object player{};
    Equipped item{};
    return actor_target(human, owner, player) && equipped(human, player, item, true) && same(state.weapon, item.identity);
}

bool __cdecl physical_trigger(Object human, const void* caller) noexcept {
    return current && current->human == human && current->return_address == caller;
}

void __cdecl count_round(Object human, Object instance, const void* caller) noexcept {
    if (physical_trigger(human, caller) && current->instance == instance) ++current->rounds;
}

// The standing animation checks can defer a native NPC trigger and discard its
// explicit aim point. A physical trigger has already been aimed by its arm.
// Every other call follows the original instruction with its original registers.
// clang-format off
// 0x95FF50 locks both the ragdoll mode and its accompanying on-foot state
// pair (7,17). Keep the other early restrictions and the original tail. Its
// ordinary function prologue has saved EBX, and its input is EDI = human.
__declspec(naked) unsigned char other_weapon_lock(Object) {
    __asm {
        push edi
        mov edi, [esp+8]
        test byte ptr [edi+110ch], 8
        jnz blocked
        cmp byte ptr [edi+591h], 5
        je blocked
        test dword ptr [edi+0c8h], 1000h
        jne blocked
        cmp byte ptr [edi+592h], 0dh
        je blocked
        cmp byte ptr [edi+591h], 7
        jne allowed_state
        cmp byte ptr [edi+592h], 11h
        jne blocked
    allowed_state:
        call native_tail
        pop edi
        ret
    blocked:
        mov al, 1
        pop edi
        ret
    native_tail:
        push ebx
        jmp dword ptr [other_lock_checks]
    }
}

// This replaces the one seven-byte CMP inside the physical trigger. Stock
// input, AI, and reentrant or unrelated weapon calls see the exact byte again.
__declspec(naked) void trigger_lock() {
    __asm {
        pushfd
        cmp ebx, dword ptr [firing_human]
        jne ordinary
        pushad
        push dword ptr [ebp+4]
        push ebx
        call physical_trigger
        add esp, 8
        test al, al
        popad
        jz ordinary
        popfd
        cmp ebx, ebx
        ret
    ordinary:
        popfd
        cmp byte ptr [ebx+10c8h], 0
        ret
    }
}

__declspec(naked) void trigger_with_point(Object, Object, const Vec*, void**, Object) {
    __asm {
        push ebp
        mov ebp, esp
        mov edx, [ebp+14h]
        lea eax, dispatched
        mov [edx], eax
        push 0
        push 0
        push 0
        push 0
        push dword ptr [ebp+10h]
        push dword ptr [ebp+0ch]
        push dword ptr [ebp+08h]
        call dword ptr [ebp+18h]
    dispatched:
        mov esp, ebp
        pop ebp
        ret
    }
}

__declspec(naked) void ready_to_shoot() {
    __asm {
        pushfd
        cmp eax, dword ptr [firing_human]
        jne ordinary
        pushad
        push dword ptr [ebp+4]
        push eax
        call physical_trigger
        add esp, 8
        test al, al
        popad
        jz ordinary
        popfd
        mov al, 0
        ret
    ordinary:
        popfd
        jmp dword ptr [original_authority]
    }
}

// Leave the pair in its original inventory instance with its actual clip.
// The original trigger and renderer each have a dedicated decision for the
// second model/round. The primary's normal attachment and effects stay live.
__declspec(naked) void paired_round() {
    __asm {
        pushfd
        cmp edi, dword ptr [firing_human]
        jne ordinary
        pushad
        push dword ptr [ebp+4]
        push edi
        call physical_trigger
        add esp, 8
        test al, al
        popad
        jz ordinary
        popfd
        mov al, 0
        ret
    ordinary:
        popfd
        jmp dword ptr [original_dual]
    }
}

using armed_response::draw_held_weapon;

__declspec(naked) void paired_models() {
    __asm {
        pushfd
        push eax
        test edi, edi
        jz regular
        mov eax, [edi+10cch]
        test eax, eax
        jz regular
        mov eax, [eax+0c4h]
        test eax, eax
        jz regular
        test byte ptr [eax+0dh], 1
        jz regular
        pop eax
        pushad
        mov ebp, esp
        and esp, -16
        sub esp, 512
        fxsave [esp]
        fninit
        push edi
        call draw_held_weapon
        add esp, 4
        test al, al
        fxrstor [esp]
        mov esp, ebp
        popad
        jz ordinary
        popfd
        mov al, 0
        ret
    regular:
        pop eax
    ordinary:
        popfd
        jmp dword ptr [original_dual]
    }
}

__declspec(naked) void primary_round() {
    __asm {
        pushfd
        push eax
        mov eax, dword ptr [esp+16]
        cmp eax, dword ptr [firing_human]
        jne ordinary
        pushad
        mov ecx, dword ptr [esp+44]
        push dword ptr [ebp+4]
        push ecx
        push eax
        call count_round
        add esp, 12
        popad
    ordinary:
        pop eax
        popfd
        jmp dword ptr [original_round]
    }
}

__declspec(naked) void ragdoll_drop() {
    __asm {
        pushfd
        pushad
        mov ebp, esp
        and esp, -16
        sub esp, 512
        fxsave [esp]
        fninit
        push edx
        call retain_for_wound
        add esp, 4
        test al, al
        fxrstor [esp]
        mov esp, ebp
        popad
        jz ordinary
        popfd
        ret
    ordinary:
        popfd
        jmp dword ptr [original_drop]
    }
}

// The stock wound response sometimes takes a world-spot AI order *before*
// the ragdoll starts. Its inventory call removes the gun before ragdoll_drop.
// All four original stack arguments belong to 0x55A930 (RET 10h).
__declspec(naked) void wound_order_stow() {
    __asm {
        pushfd
        pushad
        mov ebp, esp
        and esp, -16
        sub esp, 512
        fxsave [esp]
        fninit
        push edi
        call retain_during_order_change
        add esp, 4
        test al, al
        fxrstor [esp]
        mov esp, ebp
        popad
        jz ordinary
        popfd
        ret 10h
    ordinary:
        popfd
        jmp dword ptr [original_stow]
    }
}
// clang-format on

struct Site {
    std::uintptr_t instruction, original;
    const void* hook;
};
const std::array<Site, 7> sites{{
    {0x9ac524, 0x9c3d10, ragdoll_drop},
    {0x9c0ab5, 0x806720, ready_to_shoot},
    {0x9c17e4, 0x9be6f0, primary_round},
    {0x41c412, 0x55a930, wound_order_stow},
    {0x9c0712, 0, trigger_lock},
    {0x9c16f6, 0x9c9130, paired_round},
    {0x9ae6f2, 0x9c9130, paired_models}
}};

std::uint32_t displacement(Object call, const void* destination) noexcept {
    return static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(destination) -
                                      reinterpret_cast<std::uintptr_t>(call + 5));
}

bool replace_calls(bool enable) noexcept {
    std::array<DWORD, sites.size()> protection{};
    using Instruction = std::array<unsigned char, 7>;
    const auto encoding = [](const Site& site, bool hooked) -> Instruction {
        if (!site.original && !hooked) return {0x80,0xbb,0xc8,0x10,0x00,0x00,0x00};
        Instruction code{0xe8,0,0,0,0,0x90,0x90};
        const auto operand = displacement(native::address(site.instruction), hooked ? site.hook : native::address(site.original));
        std::memcpy(code.data()+1,&operand,sizeof(operand));
        return code;
    };
    std::size_t writable = 0;
    for (const auto& site : sites) {
        const auto call = native::address(site.instruction);
        const auto length = site.original ? 5u : 7u;
        const auto expected = encoding(site,!enable);
        if (std::memcmp(call,expected.data(),length) || !VirtualProtect(call, length, PAGE_EXECUTE_READWRITE, &protection[writable])) break;
        ++writable;
    }
    const bool complete = writable == sites.size();
    if (complete) {
        for (const auto& site : sites) {
            const auto call = native::address(site.instruction);
            const auto code = encoding(site,enable);
            const auto length = site.original ? 5u : 7u;
            std::memcpy(call,code.data(),length);
            FlushInstructionCache(GetCurrentProcess(), call, length);
        }
    }
    while (writable) {
        --writable;
        DWORD prior;
        const auto& site = sites[writable];
        VirtualProtect(native::address(site.instruction), site.original ? 5u : 7u, protection[writable], &prior);
    }
    return complete;
}
} // namespace

void clear() noexcept {
    AcquireSRWLockExclusive(&memory_lock);
    targets.fill({});
    ReleaseSRWLockExclusive(&memory_lock);
}

void note_firearm_target(Object human) noexcept {
    if (!human || !combat_order(human) || read<unsigned char>(human, 0x595) != 0) return;
    const auto owner = read<unsigned>(human, 0x44);
    Object player{};
    Equipped item{};
    if (!actor_target(human, owner, player) || !equipped(human, player, item)) return;
    AcquireSRWLockExclusive(&memory_lock);
    targets[owner & 0xfff] = {item.identity, human, GetTickCount(), false};
    ReleaseSRWLockExclusive(&memory_lock);
}

bool observe(const Ragdoll& doll, Weapon& weapon, Vec& target, std::array<Vec, 4>* opponent_bones) noexcept {
    Equipped item{};
    Object player{};
    if (!active(doll, item, player) || !rendered_torso(player, target, opponent_bones) ||
        distance(target, native::hip_position(doll)) > item.identity.range) {
        if (opponent_bones) *opponent_bones = {};
        return false;
    }
    weapon = item.identity;
    return true;
}

bool muzzle(const Ragdoll& doll, const Weapon& weapon, Vec& origin, Vec& forward, Vec* up) noexcept {
    Equipped item{};
    Object player{};
    if (!active(doll, item, player) || !same(item.identity, weapon) || !tag(doll.human, origin, forward))
        return false;
    if (!up) return true;

    // SR2 draws the primary mesh with this transform, including its swapped-hand
    // attachment. The AK's muzzle-flash tag itself is rolled nearly 90 degrees.
    alignas(16) math::Basis model{};
    Vec position{};
    float* pos = position.data();
    float* mat = model.front().data();
    Object human = doll.human;
    const auto transform = native::address(0x9c31b0);
    __asm {
        push 0
        push mat
        push pos
        mov edi, human
        call transform
        add esp, 0ch
    }
    const Vec top = math::sub(model[1], math::mul(forward, math::dot(model[1], forward)));
    const float length = distance(top, {});
    if (!std::isfinite(length) || length < .01f) return false;
    *up = math::mul(top, 1.f / length);
    return true;
}

bool fire(const Ragdoll& doll, const Weapon& weapon, Vec source, Vec aim) noexcept {
    if (!installed || current || !native::finite(source) || !native::finite(aim)) return false;
    Equipped item{};
    Object player{};
    Vec actual{}, axis{}, target{};
    if (!active(doll, item, player) || !same(item.identity, weapon) || read<int>(item.instance, 0x10) <= 0 ||
        !visible(weapon.owner, weapon.target) || !tag(doll.human, actual, axis) ||
        !rendered_torso(player, target) || distance(actual, target) > item.identity.range ||
        (read<unsigned char>(doll.human, 0x10c8) && other_weapon_lock(doll.human)))
        return false;
    const auto aim_length = distance(source, aim);
    if (!std::isfinite(aim_length) || aim_length <= .01f) return false;
    Object human = doll.human;
    const auto cooldown = native::address(0x9bcf90);
    unsigned char unavailable;
    __asm {
        push 0
        mov eax, human
        call cooldown
        add esp, 4
        mov unavailable, al
    }
    if (unavailable) return false;
    // The native trace starts half a metre behind the gun tag. Translate the
    // physically aimed ray onto that exact native origin before stock spread.
    for (unsigned i = 0; i < 3; ++i) aim[i] = actual[i] - .5f * axis[i] + (aim[i] - source[i]);
    Shot shot{human, item.instance};
    if (InterlockedCompareExchangePointer(reinterpret_cast<PVOID volatile*>(&firing_human), human, nullptr))
        return false;
    using Release = void(__cdecl*)(Object);
    const auto release = reinterpret_cast<Release>(native::address(0x9c4ef0));
    // An NPC already firing a semi-automatic when wounded can retain a
    // depressed trigger on this very instance. Its clip and refire clock stay live.
    if (!read<int>(item.info, 0xcc) && (read<unsigned char>(item.instance, 0x0c) & 1)) release(human);
    current = &shot;
    trigger_with_point(human, player, &aim, &shot.return_address, native::address(0x9c0500));
    current = nullptr;
    InterlockedExchangePointer(reinterpret_cast<PVOID volatile*>(&firing_human), nullptr);
    if (shot.rounds && read<Object>(human, 0x10cc) == item.item) {
        // Release the native semi-automatic trigger. Its refire clock is kept,
        // and SR2 can perform its usual empty-magazine handling.
        release(human);
    }
    return shot.rounds != 0;
}

bool supported() noexcept {
    return installed ||
        (std::memcmp(native::address(0x9ac522), "\x8b\xd6\xe8\xe7\x77\x01\x00\xeb\x08", 9) == 0 &&
         std::memcmp(native::address(0x9c0ab3), "\x8b\xc3\xe8\x66\x5c\xe4\xff\x84\xc0", 9) == 0 &&
         std::memcmp(native::address(0x9c17dd), "\x8b\x55\x10\x53\x50\x8b\xce\xe8\x07\xcf\xff\xff\x83\xc4\x30",15) == 0 &&
         std::memcmp(native::address(0x41c40b), "\x8d\x8f\xc4\x10\x00\x00\x51\xe8\x19\xe5\x13\x00\x8b\x87\xcc\x10",16) == 0 &&
         std::memcmp(native::address(0x9c0712),"\x80\xbb\xc8\x10\x00\x00\x00\x0f\x85\x32\x02\x00\x00",13) == 0 &&
         std::memcmp(native::address(0x95ffcc),"\x80\xbf\x95\x05\x00\x00\x00\x75\xe5\x8a\x87\x91\x05\x00\x00",15) == 0 &&
         std::memcmp(native::address(0x95fff4),"\x3c\x07\x74\xc2\x8b\x97\xe0\x05\x00\x00\x8b\x9a\x64\x01\x00\x00",16) == 0 &&
         std::memcmp(native::address(0x9c16f4), "\x8b\xfb\xe8\x35\x7a\x00\x00\x84\xc0\x8b\x74\x24\x14\x0f\x84",15) == 0 &&
         std::memcmp(native::address(0x9ae6f0), "\x8b\xfb\xe8\x39\xaa\x01\x00\x84\xc0\x8b\x74\x24\x14\x0f\x85",15) == 0);
}

bool install() noexcept {
    if (installed) return true;
    if (!supported()) return false;
    original_drop = native::address(sites[0].original);
    original_authority = native::address(sites[1].original);
    original_round = native::address(sites[2].original);
    original_stow = native::address(sites[3].original);
    original_dual = native::address(sites[5].original);
    other_lock_checks = native::address(0x95fff8);
    installed = replace_calls(true);
    return installed;
}

bool uninstall() noexcept {
    if (!installed) return true;
    if (!replace_calls(false)) return false;
    installed = false;
    clear();
    return true;
}
} // namespace sr2::armed_native
