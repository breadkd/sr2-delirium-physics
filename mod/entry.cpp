#include "driver.hpp"
#include "bailout_camera.hpp"
#include "armed_native.hpp"
#include "armed_response.hpp"
#include "bump_native.hpp"
#include "hit_events.hpp"
#include "impact_context.hpp"
#include "native_ragdoll.hpp"
#include "ragdoll_host.hpp"
#include "vehicle_contacts.hpp"
#include <array>
#include <cstdint>
#include <cstring>
#include <exception>

namespace sr2 {
namespace {
void* vehicle_step;
void* character_step;
void* human_pose;
void* bake_inactive_ragdoll;
void* capture_recovery_pose;
void* native_getup_eligible;
void* native_getup_finish;
void* normalize_view;
using bailout_camera::update_view;
using armed_response::draw_held_weapon;

static_assert(static_cast<unsigned>(native::GetupDecision::stock) == 0 &&
              static_cast<unsigned>(native::GetupDecision::defer) == 1 &&
              static_cast<unsigned>(native::GetupDecision::complete) == 2);

// SR2 keeps x87 values live across these calls. Preserve its register file,
// give the SDK a clean x87 stack, and then tail-call the original routine with
// the original registers, stack arguments and return address.
// clang-format off
// The renderer receives this snapshot once per frame, after both gameplay
// camera updates. SR2 retains its own simulation camera and look controls.
__declspec(naked) void publish_view() {
    __asm {
        pushfd
        pushad
        mov ebp, esp
        and esp, -16
        sub esp, 512
        fxsave [esp]
        fninit
        call update_view
        fxrstor [esp]
        mov esp, ebp
        popad
        popfd
        jmp dword ptr [normalize_view]
    }
}
// The attachment builder suppresses all held items while h+10C8 is set.
// Keep its normal culling, transform, lighting and mesh submission. Only the
// original item in the physically aimed hand can pass this one comparison.
__declspec(naked) void attachment_lock() {
    __asm {
        cmp byte ptr [ebx+10c8h], 0
        je done
        pushad
        mov ebp, esp
        and esp, -16
        sub esp, 512
        fxsave [esp]
        fninit
        push ebx
        call draw_held_weapon
        add esp, 4
        test al, al
        fxrstor [esp]
        mov esp, ebp
        popad
        jz ordinary
        cmp ebx, ebx
        ret
    ordinary:
        cmp byte ptr [ebx+10c8h], 0
    done:
        ret
    }
}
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
// The ordinary get-up snapshots (human, animation) before rebasing the root.
// Let SR2 capture the same model pose that the player last saw.
__declspec(naked) void recovery_step() {
    __asm {
        pushfd
        pushad
        mov ebp, esp
        and esp, -16
        sub esp, 512
        fxsave [esp]
        fninit
        push dword ptr [ebp+40]
        call before_native_recovery
        add esp, 4
        fxrstor [esp]
        mov esp, ebp
        popad
        popfd
        jmp dword ptr [capture_recovery_pose]
    }
}
// This one natural knockdown update owns both the eligibility test and the
// common release tail. Explicit script cleanup and vehicle ejection bypass it.
__declspec(naked) void natural_getup_step() {
    __asm {
        push eax
        call dword ptr [native_getup_eligible]
        pushfd
        test al, al
        jz stock
        pushad
        mov ebp, esp
        and esp, -16
        sub esp, 512
        fxsave [esp]
        fninit
        push dword ptr [ebp+36]
        call on_native_getup
        add esp, 4
        mov dword ptr [ebp+36], eax
        fxrstor [esp]
        mov esp, ebp
        popad
        cmp dword ptr [esp+4], 1
        je deferred
        cmp dword ptr [esp+4], 2
        je standing
    stock:
        popfd
        lea esp, [esp+4]
        ret
    deferred:
        popfd
        mov al, 0
        lea esp, [esp+4]
        ret
    standing:
        popfd
        // 0x99A54F sets this mask on the clip path. The shared release
        // tests it when resuming AI and expects the enclosing update's ESP.
        mov bl, 80h
        lea esp, [esp+8]
        jmp dword ptr [native_getup_finish]
    }
}

// clang-format on
bool register_physics_steps() noexcept {
    auto* before = native::address(0x6fa182);
    auto* after = native::address(0x6fa25d);
    auto* inactive = native::address(0x9a73d5);
    auto* render = native::address(0x9a74cb);
    auto* recovery = native::address(0x9acd8d);
    auto* eligible = native::address(0x99a355);
    auto* finish = native::address(0x99a690);
    auto* held_attachment = native::address(0x9ae645);
    vehicle_step = native::address(0xae48a0);
    character_step = native::address(0x9a9b60);
    bake_inactive_ragdoll = native::address(0x9a4ff0);
    human_pose = native::address(0x9a46d0);
    capture_recovery_pose = native::address(0x719510);
    native_getup_eligible = native::address(0x99a1e0);
    native_getup_finish = finish;
    auto calls = [](const std::byte* site, const void* dest) {
        std::int32_t disp;
        std::memcpy(&disp, site + 1, sizeof(disp));
        return site[0] == std::byte{0xe8} && site + 5 + disp == dest;
    };
    if (!calls(before, vehicle_step) || !calls(after, character_step) ||
        !calls(inactive, bake_inactive_ragdoll) || !calls(render, human_pose) ||
        !calls(recovery, capture_recovery_pose) ||
        !calls(eligible, native_getup_eligible) ||
        !calls(finish + 2, native::address(0x717ac0)) || !calls(finish + 13, native::address(0x7183d0)) ||
        !calls(finish + 21, native::address(0x9acb10)) ||
        !hit_events::supported() || !impact_context::supported() || !vehicle_contacts::supported() ||
        !armed_native::supported() || !bump_native::supported() ||
        std::memcmp(held_attachment, "\x80\xbb\xc8\x10\x00\x00\x00\x74\x0a\xc6\x44\x24\x0e\x00", 14)) {
        host_log("The SR2 physics calls differ from the supported build or another mod already owns them.");
        return false;
    }
    // Group sites on each code page. Acquire every page before redirecting any
    // calls, and restore its own previous permissions on success or failure.
    struct Page { std::byte* first; std::size_t length; DWORD previous{}; };
    std::array pages{Page{before, static_cast<std::size_t>(after - before) + 5},
                     Page{inactive, static_cast<std::size_t>(render - inactive) + 5},
                     Page{recovery, 5}, Page{eligible, 5},
                     Page{held_attachment, 7}};
    auto restore = [&](std::size_t count) {
        while (count) {
            const auto& p = pages[--count];
            DWORD discarded;
            if (!VirtualProtect(p.first, p.length, p.previous, &discarded))
                host_log("Windows could not restore protection on an SR2 update call page.");
        }
    };
    for (std::size_t i = 0; i < pages.size(); ++i) {
        auto& p = pages[i];
        if (!VirtualProtect(p.first, p.length, PAGE_EXECUTE_READWRITE, &p.previous)) {
            restore(i);
            return false;
        }
    }
    if (!vehicle_contacts::install() || !impact_context::install() ||
        !armed_native::install() || !bump_native::install() || !hit_events::install()) {
        if (!bump_native::uninstall())
            host_log("Windows could not restore the original SR2 pedestrian contact callback.");
        if (!armed_native::uninstall())
            host_log("Windows could not restore the original SR2 firearm callbacks.");
        if (!impact_context::uninstall())
            host_log("Windows could not restore the original SR2 impact callbacks.");
        if (!vehicle_contacts::uninstall())
            host_log("Windows could not restore the original SR2 vehicle contact callbacks.");
        restore(pages.size());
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
    redirect(recovery, recovery_step);
    redirect(eligible, natural_getup_step);
    held_attachment[0] = std::byte{0xe8};
    redirect(held_attachment, attachment_lock);
    held_attachment[5] = held_attachment[6] = std::byte{0x90};
    for (const auto& p : pages) FlushInstructionCache(GetCurrentProcess(), p.first, p.length);
    restore(pages.size());
    auto* view = native::address(0x521c00);
    normalize_view = native::address(0xbe4170);
    DWORD old;
    if (calls(view, normalize_view) && VirtualProtect(view, 5, PAGE_EXECUTE_READWRITE, &old)) {
        redirect(view, publish_view);
        FlushInstructionCache(GetCurrentProcess(), view, 5);
        DWORD unused;
        VirtualProtect(view, 5, old, &unused);
    } else {
        host_log("Bailout camera unavailable. SR2 retains its existing camera.");
    }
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
