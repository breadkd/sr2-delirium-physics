#include "recovery_blend.hpp"
#include "driver.hpp"
#include "recovery_pose.hpp"
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <windows.h>

namespace sr2::recovery_blend {
namespace {
using native::Object;
constexpr unsigned bone_limit = 128;

template<class T> T at(Object object, std::size_t offset) noexcept {
    T value;
    std::memcpy(&value, object + offset, sizeof(value));
    return value;
}
}

struct Track {
    native::Ragdoll doll{};
    Object layout{}, model{}, asset{};
    int rig_handle{-1}, compact_bones{}, asset_bones{};
    float animation_weight{};
    std::array<pose::RecoveryRotation, bone_limit> rotations{};
};

// Only the game-thread caller at 0x9A92AF evaluates the native recovery blend.
// The enclosing trampoline restores the previous scope on return.
namespace {
__declspec(thread) Track* active{};
std::array<Track, 12> tracks;
std::atomic<DWORD> game_thread{};

bool current(const Track& track) noexcept {
    const auto& doll = track.doll;
    return doll.owner && native::human_for_owner(doll.owner) == doll.human &&
           at<std::uint32_t>(doll.record, 0xf70) == doll.owner && native::getting_up(doll.human) &&
           at<unsigned char>(doll.human, 0x591) == 7 && at<unsigned char>(doll.human, 0x592) == 0x12 &&
           native::npc(doll.human) && !native::dead(doll);
}

}

__declspec(noinline) Track** scope_address() noexcept { return &active; }

void forget(unsigned native_slot) noexcept {
    if (native_slot >= tracks.size()) return;
    auto& track = tracks[native_slot];
    if (active == &track) active = nullptr;
    track.doll = {};
}

void seed(unsigned native_slot, const native::Ragdoll& doll) noexcept {
    if (native_slot >= tracks.size() || !doll.owner || !doll.human || !doll.record) return;
    auto& track = tracks[native_slot];
    if (active == &track) active = nullptr;
    track = {};
    track.doll = doll;
    game_thread.store(GetCurrentThreadId(), std::memory_order_relaxed);
}

void prune() noexcept {
    for (unsigned slot = 0; slot < tracks.size(); ++slot)
        if (tracks[slot].doll.owner && !current(tracks[slot])) forget(slot);
}

void begin(Object human, float ragdoll_weight) noexcept {
    active = nullptr;
    if (!human || GetCurrentThreadId() != game_thread.load(std::memory_order_relaxed) ||
        !std::isfinite(ragdoll_weight) || ragdoll_weight < 0.f || ragdoll_weight > 1.f) return;
    for (auto& track : tracks) {
        if (track.doll.human != human || !current(track)) continue;
        // This palette is still the game's incoming action. After 0x7175D0 it
        // contains the stock interpolation and is unsuitable as a muscle target.
        sample_native_getup_target(human);
        const auto animation = at<Object>(human, 0x5e0);
        if (!animation) return;
        const auto handle = at<int>(animation, 0);
        if (handle < 0) return;
        const auto rig = native::address(0x340d240) + (handle % 190) * 0x5e8;
        const auto layout = at<Object>(rig, 0x228), asset = at<Object>(rig, 0x18);
        const auto model = at<Object>(rig, 4);
        if (!layout || !asset || !model) return;
        const auto count = at<int>(layout, 4), total = at<int>(asset, 0x24);
        if (count <= 0 || count > total || total > static_cast<int>(bone_limit)) return;
        const float weight = 1.f - ragdoll_weight;
        if (track.layout != layout || track.asset != asset || track.rig_handle != handle ||
            track.compact_bones != count || track.asset_bones != total || weight < track.animation_weight) {
            for (auto& rotation : track.rotations) rotation.reset();
        }
        track.rig_handle = handle;
        track.layout = layout;
        track.model = model;
        track.asset = asset;
        track.compact_bones = count;
        track.asset_bones = total;
        track.animation_weight = weight;
        active = &track;
        return;
    }
}

void apply_bone(Object model_bone, const float* source, const float* destination,
                float animation_weight, float* result) noexcept {
    if (!active || !source || !destination || !result) return;
    // EBX advances by the engine's 48-byte model matrix stride on both paths.
    const auto start = reinterpret_cast<std::uintptr_t>(active->model);
    const auto position = reinterpret_cast<std::uintptr_t>(model_bone);
    if (position < start) return;
    const auto offset = position - start, compact = offset / 48;
    if (offset % 48 || compact >= static_cast<unsigned>(active->compact_bones)) return;
    const int bone = at<std::int16_t>(active->layout, 8 + 2 * compact);
    if (bone < 0 || bone >= active->asset_bones ||
        at<std::int16_t>(active->layout, 0x108 + 2 * bone) != static_cast<int>(compact)) return;
    active->rotations[bone].interpolate(source, destination, animation_weight, result);
}
} // namespace sr2::recovery_blend
