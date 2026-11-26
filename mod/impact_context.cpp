#include "impact_context.hpp"
#include "delirium_physics.h"
#include <Windows.h>
#include <array>
#include <cmath>
#include <cstring>
#include <deque>

namespace sr2::impact_context {
namespace {
using native::Object;
using native::Vec;
static_assert(sizeof(void*) == 4);

template<class T> T read(const void* from) noexcept {
    T value;
    std::memcpy(&value, from, sizeof(value));
    return value;
}

SRWLOCK queue_lock = SRWLOCK_INIT;
std::deque<Event> pending;
bool installed{};
void* native_melee{};
void* native_explosion{};

bool has_ragdoll(std::uint32_t owner) noexcept {
    const auto pool = native::address(0x29600f0);
    for (int i = 0; i < 12; ++i) {
        const auto record = pool + 0x12a0 * i;
        if (read<std::uint32_t>(record + 0xf70) == owner && read<unsigned char>(record + 0x1108) == 1)
            return true;
    }
    return false;
}

bool locally_owned(Object human) noexcept {
    const auto ownership_predicate = native::address(0x806720);
    unsigned char result;
    __asm {
        mov eax, human
        call ownership_predicate
        mov result, al
    }
    return result != 0;
}

struct Prior {
    Object human{};
    std::uint32_t owner{}, source_owner{};
    float health{};
    bool active{};
};

void remember(Prior& prior, Object human, Object attacker) noexcept {
    prior = {};
    if (!human || read<unsigned>(human + 0x4c) != 1)
        return;
    prior.owner = read<std::uint32_t>(human + 0x44);
    if (native::human_for_owner(prior.owner) != human || !locally_owned(human))
        return;
    prior.human = human;
    prior.source_owner = attacker ? read<std::uint32_t>(attacker + 0x44) : 0;
    prior.active = has_ragdoll(prior.owner);
    prior.health = read<float>(human + 0x1124);
}

bool accepted(const Prior& prior, Event& event) noexcept {
    if (!(prior.health > 0.f) || !std::isfinite(prior.health) || native::human_for_owner(prior.owner) != prior.human)
        return false;
    const auto after = read<float>(prior.human + 0x1124);
    if (!(after > 0.f) || !(after < prior.health || (!prior.active && has_ragdoll(prior.owner))))
        return false;
    event.owner = prior.owner;
    event.human = prior.human;
    event.source_owner = prior.source_owner;
    event.was_ragdolled = prior.active;
    return true;
}

void enqueue(Event& event) noexcept {
    if (!native::finite(event.point) || !native::finite(event.source) || !native::finite(event.direction))
        return;
    const float length = std::hypot(event.direction[0], event.direction[1], event.direction[2]);
    if (!std::isfinite(length))
        return;
    if (length > 0.f)
        for (auto& component : event.direction)
            component /= length;
    AcquireSRWLockExclusive(&queue_lock);
    try {
        event.order = native::next_hit_order();
        pending.push_back(event);
    } catch (...) {
        // Native hit processing has already completed.
    }
    ReleaseSRWLockExclusive(&queue_lock);
}

// The current LOD palette maps compact animation indices to asset bone indices.
// Use the attacker's actual animated Head as the point the melee task turns to.
bool head_position(Object human, Vec& output) noexcept {
    const auto animation = read<Object>(human + 0x5e0);
    if (!animation)
        return false;
    const int key = read<int>(animation);
    if (key < 0)
        return false;
    const auto instance = native::address(0x340d240) + (key % 190) * 0x5e8;
    const auto asset = read<Object>(instance + 0x18);
    const auto palette = read<Object>(instance + 0x228);
    if (!asset || !palette || !read<Object>(instance + 4))
        return false;
    const int count = read<int>(asset + 0x24);
    const auto records = read<Object>(asset + 0x38);
    const int active = read<int>(palette + 4);
    if (!records || count <= 0 || count > 512 || active <= 0 || active > 128 || active > count)
        return false;
    for (int compact = 0; compact < active; ++compact) {
        const int bone = read<std::int16_t>(palette + 8 + 2 * compact);
        if (bone < 0 || bone >= count)
            return false;
        const auto name = read<const char*>(records + 36 * bone);
        if (!name || _strnicmp(name, "Head", 5) != 0)
            continue;
        const auto transform = native::address(0xcedf10);
        const auto origin = human + 0x14;
        const auto axes = human + 0x20;
        float rotation[9], position[3];
        __asm {
            lea eax, rotation
            push eax
            lea eax, position
            push eax
            push axes
            push origin
            push compact
            mov ecx, key
            call transform
            add esp, 20
        }
        const Vec result{position[0], position[1], position[2]};
        if (!native::finite(result))
            return false;
        output = native::to_sdk(result);
        return true;
    }
    return false;
}

// The two wrappers reserve private scratch ahead of the unchanged game stack.
// The sizes below retain the native stack's original 16-byte alignment when
// calling through with a fresh copy of its three or eight original arguments.
struct MeleeStack {
    Prior before;
    std::array<std::byte, 32 - sizeof(Prior)> padding;
    void* return_address;
    Object human, attacker, record;
};
static_assert(offsetof(MeleeStack, human) == 36);

void __cdecl before_melee(MeleeStack* stack, Object) noexcept {
    remember(stack->before, stack->human, stack->attacker);
}
void __cdecl after_melee(MeleeStack* stack, Object) noexcept {
    Event event{};
    event.kind = Kind::melee;
    const auto attacker = stack->attacker;
    const auto record = stack->record;
    if (!accepted(stack->before, event) || !attacker || !record || native::human_for_owner(event.source_owner) != attacker)
        return;
    event.point = native::to_sdk(read<Vec>(record + 0x0c));
    event.direction = native::to_sdk(read<Vec>(record + 0x18));
    event.source = native::to_sdk(read<Vec>(attacker + 0x14));
    head_position(attacker, event.source);
    enqueue(event);
}

// 0x4C0500 obtains the explosion's affected humans, tests line of sight and
// hands 0x97DCC0 the target in EDI and these eight caller-cleaned stack words.
struct BlastArgs {
    Object attacker;
    std::uint32_t damage;
    Object definition;
    const Vec* epicentre;
    const Vec* impulse;
    const Vec* spin;
    Object weapon;
    const Vec* ray_hit;
};
static_assert(sizeof(BlastArgs) == 32);
struct BlastStack {
    Prior before;
    std::array<std::byte, 28 - sizeof(Prior)> padding;
    void* return_address;
    BlastArgs args;
};
static_assert(offsetof(BlastStack, args) == 32);

float explosion_radius(Object definition) noexcept {
    const auto native_radius = native::address(0x4c2590);
    float result;
    __asm {
        mov esi, definition
        call native_radius
        fstp result
    }
    return result;
}

void __cdecl before_explosion(BlastStack* stack, Object human) noexcept {
    remember(stack->before, human, stack->args.attacker);
}
void __cdecl after_explosion(BlastStack* stack, Object) noexcept {
    Event event{};
    event.kind = Kind::explosion;
    const auto& args = stack->args;
    if (!accepted(stack->before, event) || !args.definition || !args.epicentre || !args.impulse)
        return;
    // Distributed explosion pressure has one source and a per-target vector.
    event.point = native::to_sdk(read<Vec>(event.human + 0x14));
    event.source = native::to_sdk(*args.epicentre);
    event.direction = native::to_sdk(*args.impulse);
    event.radius = explosion_radius(args.definition);
    if (std::isfinite(event.radius) && event.radius > 0.f)
        enqueue(event);
}

// Observer receives (private scratch, game EDI). No observer registers, flags,
// x87 stack or SSE state escape to the original call or its caller.
__declspec(naked) void observe() {
    __asm {
        pushfd
        pushad
        mov ebp, esp
        and esp, -16
        sub esp, 512
        fxsave [esp]
        fninit
        push dword ptr [ebp]
        lea eax, [ebp+44]
        push eax
        call dword ptr [ebp+40]
        add esp, 8
        fxrstor [esp]
        mov esp, ebp
        popad
        popfd
        ret 4
    }
}

// 0x97CCCD is the local dispatch. Network replays call the original at a
// different site. The three native arguments are cdecl and caller-cleaned.
__declspec(naked) void melee_hit() {
    __asm {
        lea esp, [esp-32]
        push offset before_melee
        call observe
        push dword ptr [esp+44]
        push dword ptr [esp+44]
        push dword ptr [esp+44]
        call dword ptr [native_melee]
        lea esp, [esp+12]
        push offset after_melee
        call observe
        lea esp, [esp+32]
        ret
    }
}

__declspec(naked) void explosion_hit() {
    __asm {
        lea esp, [esp-28]
        push offset before_explosion
        call observe
        push dword ptr [esp+60]
        push dword ptr [esp+60]
        push dword ptr [esp+60]
        push dword ptr [esp+60]
        push dword ptr [esp+60]
        push dword ptr [esp+60]
        push dword ptr [esp+60]
        push dword ptr [esp+60]
        call dword ptr [native_explosion]
        lea esp, [esp+32]
        push offset after_explosion
        call observe
        lea esp, [esp+28]
        ret
    }
}

struct Site {
    std::uintptr_t instruction, original;
    const void* hook;
};
const std::array<Site, 2> sites{{
    {0x97cccd, 0x977d50, melee_hit}, {0x4c0e24, 0x97dcc0, explosion_hit}
}};

std::uint32_t operand(Object call, const void* target) noexcept {
    return static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(target) -
                                      reinterpret_cast<std::uintptr_t>(call + 5));
}

bool patch(bool enable) noexcept {
    std::array<DWORD, 2> protections{};
    std::size_t writable = 0;
    for (const auto& site : sites) {
        const auto call = native::address(site.instruction);
        const auto expected = enable ? native::address(site.original) : site.hook;
        if (read<unsigned char>(call) != 0xe8 || read<std::uint32_t>(call + 1) != operand(call, expected) ||
            !VirtualProtect(call, 5, PAGE_EXECUTE_READWRITE, &protections[writable]))
            break;
        ++writable;
    }
    const bool complete = writable == sites.size();
    if (complete) {
        for (const auto& site : sites) {
            const auto call = native::address(site.instruction);
            const auto value = operand(call, enable ? site.hook : native::address(site.original));
            std::memcpy(call + 1, &value, sizeof(value));
            FlushInstructionCache(GetCurrentProcess(), call, 5);
        }
    }
    while (writable) {
        --writable;
        DWORD discarded;
        VirtualProtect(native::address(sites[writable].instruction), 5, protections[writable], &discarded);
    }
    return complete;
}
} // namespace

bool supported() noexcept {
    return installed ||
           (std::memcmp(native::address(0x97ccc6), "\x8d\x4c\x24\x24\x51\x53\x55\xe8\x7e\xb0\xff\xff\x83\xc4\x0c", 15) == 0 &&
            std::memcmp(native::address(0x4c0e19), "\x51\x8b\x4c\x24\x34\x56\x52\x50\x51\x8b\xfb\xe8\x97\xce\x4b\x00\x8b\x44\x24\x4c\x83\xc4\x20", 23) == 0 &&
            std::memcmp(native::address(0x4c25e3), "\xd9\x46\x28\xd8\x0c\x24\xd9\x1c\x24\xd9\x04\x24\x59\xc3", 14) == 0);
}

bool install() noexcept {
    if (installed)
        return true;
    if (!supported())
        return false;
    native_melee = native::address(sites[0].original);
    native_explosion = native::address(sites[1].original);
    installed = patch(true);
    return installed;
}

bool uninstall() noexcept {
    if (!installed)
        return true;
    if (!patch(false))
        return false;
    installed = false;
    AcquireSRWLockExclusive(&queue_lock);
    pending.clear();
    ReleaseSRWLockExclusive(&queue_lock);
    return true;
}

bool next(Event& event) noexcept {
    AcquireSRWLockExclusive(&queue_lock);
    const bool available = !pending.empty();
    if (available) {
        event = pending.front();
        pending.pop_front();
    }
    ReleaseSRWLockExclusive(&queue_lock);
    return available;
}

bool react(const Event& event, NmAgent* agent, const NmWorld* scene) noexcept {
    // SR2 already applied the physical force. Select the named SDK behaviour.
    constexpr Vec zero{};
    if (event.kind == Kind::melee)
        return nm_agent_task_melee_hit(agent, scene, event.point.data(), zero.data(), event.source.data(), 0) == 0;
    return nm_agent_task_explosion(agent, scene, event.source.data(), event.radius, 0.f) == 0;
}
} // namespace sr2::impact_context
