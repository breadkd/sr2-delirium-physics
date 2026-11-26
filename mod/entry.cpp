#include "driver.hpp"
#include "hit_events.hpp"
#include "impact_context.hpp"
#include "native_ragdoll.hpp"
#include "ragdoll_host.hpp"
#include "vehicle_contacts.hpp"
#include <cstdint>
#include <cstring>
#include <exception>

namespace sr2 {
namespace {
void* vehicle_step;
void* character_step;
void* human_pose;
void* bake_inactive_ragdoll;

// SR2 keeps x87 values live across these calls. Preserve its register file,
// give the SDK a clean x87 stack, and then tail-call the original routine with
// the original registers, stack arguments and return address.
// clang-format off
__declspec(naked) void pre_step() {
    __asm {
        pushfd
        pushad
        mov ebp, esp
        and esp, -16
        sub esp, 512
        fxsave [esp]
        fninit
        push dword ptr [ebp+40]
        call before_havok
        add esp, 4
        fxrstor [esp]
        mov esp, ebp
        popad
        popfd
        jmp dword ptr [vehicle_step]
    }
}
__declspec(naked) void post_step() {
    __asm {
        pushfd
        pushad
        mov ebp, esp
        and esp, -16
        sub esp, 512
        fxsave [esp]
        fninit
        push dword ptr [ebp+40]
        call after_havok
        add esp, 4
        fxrstor [esp]
        mov esp, ebp
        popad
        popfd
        jmp dword ptr [character_step]
    }
}
// SR2's per-human update passes the human in EAX. An inactive NPC can keep
// its Delirium pose and still receive a later contact while it occupies a slot.
// Explicit removal and pool eviction have separate native call sites.
__declspec(naked) void inactive_step() {
    __asm {
        pushfd
        // Match the native early-out before saving the floating-point state.
        cmp byte ptr [eax+595h], 0
        je original
        pushad
        mov ebp, esp
        and esp, -16
        sub esp, 512
        fxsave [esp]
        fninit
        push dword ptr [ebp+28]
        call keep_dead_npc_ragdoll
        add esp, 4
        test al, al
        fxrstor [esp]
        mov esp, ebp
        jnz retained
        popad
    original:
        popfd
        jmp dword ptr [bake_inactive_ragdoll]
    retained:
        popad
        popfd
        ret
    }
}
__declspec(naked) void render_step() {
    __asm {
        push esi
        call dword ptr [human_pose]
        pushfd
        pushad
        mov ebp, esp
        and esp, -16
        sub esp, 512
        fxsave [esp]
        fninit
        push dword ptr [ebp+36]
        call after_native_pose
        add esp, 4
        fxrstor [esp]
        mov esp, ebp
        popad
        popfd
        lea esp, [esp+4]
        ret
    }
}
// clang-format on
bool register_physics_steps() noexcept {
    auto* before = native::address(0x6fa182);
    auto* after = native::address(0x6fa25d);
    auto* inactive = native::address(0x9a73d5);
    auto* render = native::address(0x9a74cb);
    vehicle_step = native::address(0xae48a0);
    character_step = native::address(0x9a9b60);
    bake_inactive_ragdoll = native::address(0x9a4ff0);
    human_pose = native::address(0x9a46d0);
    auto calls = [](const std::byte* site, const void* dest) {
        std::int32_t disp;
        std::memcpy(&disp, site + 1, sizeof(disp));
        return site[0] == std::byte{0xe8} && site + 5 + disp == dest;
    };
    if (!calls(before, vehicle_step) || !calls(after, character_step) ||
        !calls(inactive, bake_inactive_ragdoll) || !calls(render, human_pose) ||
        !hit_events::supported() || !impact_context::supported() || !vehicle_contacts::supported()) {
        host_log("The SR2 physics calls differ from the supported build or another mod already owns them.");
        return false;
    }
    // Each pair of callbacks shares a page.
    // InitializeASI runs before the first gameplay update.
    const auto length = static_cast<std::size_t>(after - before) + 5;
    const auto human_length = static_cast<std::size_t>(render - inactive) + 5;
    DWORD previous = 0;
    if (!VirtualProtect(before, length, PAGE_EXECUTE_READWRITE, &previous))
        return false;
    DWORD human_previous = 0, discarded = 0;
    if (!VirtualProtect(inactive, human_length, PAGE_EXECUTE_READWRITE, &human_previous)) {
        VirtualProtect(before, length, previous, &discarded);
        return false;
    }
    if (!vehicle_contacts::install() || !impact_context::install() || !hit_events::install()) {
        if (!impact_context::uninstall())
            host_log("Windows could not restore the original SR2 impact callbacks.");
        if (!vehicle_contacts::uninstall())
            host_log("Windows could not restore the original SR2 vehicle contact callbacks.");
        VirtualProtect(inactive, human_length, human_previous, &discarded);
        VirtualProtect(before, length, previous, &discarded);
        return false;
    }
    const auto redirect = [](std::byte* site, void (*callback)()) {
        const auto offset = reinterpret_cast<std::uintptr_t>(callback) - reinterpret_cast<std::uintptr_t>(site + 5);
        std::memcpy(site + 1, &offset, sizeof(offset));
    };
    redirect(before, pre_step);
    redirect(after, post_step);
    redirect(inactive, inactive_step);
    redirect(render, render_step);
    FlushInstructionCache(GetCurrentProcess(), inactive, human_length);
    FlushInstructionCache(GetCurrentProcess(), before, length);
    if (!VirtualProtect(inactive, human_length, human_previous, &discarded))
        host_log("Windows could not restore protection on the SR2 human update page.");
    if (!VirtualProtect(before, length, previous, &discarded))
        host_log("Windows could not restore protection on the SR2 physics call page.");
    return true;
}
} // namespace

bool start_ragdolls(HMODULE game) noexcept {
    try {
        return open_driver(game) && register_physics_steps();
    } catch (const std::exception& e) {
        host_log(e.what());
        return false;
    } catch (...) {
        host_log("Could not initialize the ragdoll adapter.");
        return false;
    }
}
} // namespace sr2
