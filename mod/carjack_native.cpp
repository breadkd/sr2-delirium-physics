#include "carjack_native.hpp"

#include <cmath>
#include <cstring>

namespace sr2::carjack_native {
namespace {
using native::Object;
using native::Vec;

template <class T> T read(Object p, unsigned offset = 0) noexcept {
    T value;
    std::memcpy(&value, p + offset, sizeof(value));
    return value;
}

Object driving(Object player, std::uint32_t vehicle) noexcept {
    if (!player || !vehicle || read<std::uint32_t>(player, 0xd74) != vehicle)
        return nullptr;
    const auto owner = read<std::uint32_t>(player, 0x44);
    const auto car = read<Object>(native::address(0x2149c64) + (vehicle & 0xfff) * 16);
    if (native::human_for_owner(owner) != player || !car || read<std::uint32_t>(car, 0x44) != vehicle ||
        read<unsigned>(car, 0x4c) != 5 || (read<unsigned char>(car, 0x80) & 3) ||
        read<unsigned char>(car, 0x84d8) != 1 || read<int>(car, 0x6ce8) <= 0 ||
        read<std::uint32_t>(car, 0x8abc) != owner)
        return nullptr;
    return car;
}

bool door_position(Object car, int seat, Vec& handle) noexcept {
    if (seat != 0 || !read<Object>(car, 0x84e4)) return false;
    // SR2's seat-to-door lookup rejects absent and detached door parts.
    const auto seat_door = native::address(0xaa77c0);
    int part;
    __asm {
        mov edx, car
        mov ecx, seat
        call seat_door
        mov part, eax
    }
    if (part < 0) return false;
    // The native hand IK at 0x991509 resolves the model's per-seat door_handle
    // tag on the current articulated door. Its low 24 bits identify the tag.
    const auto key = read<std::uint32_t>(car, 0x6d70 + 4 * seat);
    if ((key & 0xffffff) == (read<std::uint32_t>(native::address(0xebcf24)) & 0xffffff))
        return false;
    const auto get_transform = native::address(0xaac5c0);
    alignas(16) float orientation[9]{};
    float* output = handle.data();
    __asm {
        push car
        push output
        mov eax, key
        lea ecx, orientation
        call get_transform
        add esp, 8
    }
    return native::finite(handle);
}

float distance(Vec a, Vec b) noexcept {
    return std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

int asset_bone(Object asset, const char* name) noexcept {
    const auto get_bone = native::address(0xce0c80);
    int bone;
    __asm {
        mov edi, asset
        push name
        call get_bone
        mov bone, eax
    }
    return bone;
}

bool within_reach(Object human, Vec handle) noexcept {
    const auto anim = read<Object>(human, 0x5e0);
    const int rig_id = anim ? read<int>(anim) : -1;
    if (rig_id < 0) return false;
    const auto instance = native::address(0x340d240) + (rig_id % 190) * 0x5e8;
    const auto asset = read<Object>(instance, 0x18), layout = read<Object>(instance, 0x228);
    const auto model = read<Object>(instance, 4);
    if (!asset || !model || !layout || (read<unsigned>(asset, 0x20) & 3) != 3) return false;
    const int total = read<int>(asset, 0x24), count = read<int>(layout, 4);
    if (count <= 0 || count > total || total > 128 || !read<Object>(asset, 0x38)) return false;

    const auto origin = read<Vec>(human, 0x14);
    const auto axes = read<std::array<Vec, 3>>(human, 0x20);
    const auto joint = [&](const char* name, Vec& position) noexcept {
        const int bone = asset_bone(asset, name);
        if (bone < 0 || bone >= total) return false;
        const int index = read<short>(layout, 0x108 + 2 * bone);
        if (index < 0 || index >= count || read<short>(layout, 8 + 2 * index) != bone) return false;
        const Vec local = read<Vec>(model, 0x30 * index + 0x24);
        for (int k = 0; k < 3; ++k)
            position[k] = origin[k] + axes[0][k] * local[0] + axes[1][k] * local[1] + axes[2][k] * local[2];
        return native::finite(position);
    };
    constexpr const char* arm[2][4] = {
        {"L-UpperArmTwist1", "L-ForeTwist", "L-Hand", "L-Finger2"},
        {"R-UpperArmTwist1", "R-ForeTwist", "R-Hand", "R-Finger2"}
    };
    for (const auto& names : arm) {
        Vec shoulder{}, elbow{}, wrist{}, knuckle{};
        if (!joint(names[0], shoulder) || !joint(names[1], elbow) || !joint(names[2], wrist)) continue;
        const bool has_knuckle = joint(names[3], knuckle);
        const float hand_length = has_knuckle ? distance(wrist, knuckle) * .6f : 0.f;
        const float reach = distance(shoulder, elbow) + distance(elbow, wrist) + hand_length;
        if (!std::isfinite(reach) || reach <= 0.f) continue;
        const float stretch = distance(shoulder, handle) - reach;
        if (stretch <= .08f) return true;
        // The animated shoulder can still be back as the hand reaches after a moving door.
        if (has_knuckle && stretch <= .22f) {
            Vec palm{};
            for (int k = 0; k < 3; ++k) palm[k] = std::lerp(wrist[k], knuckle[k], .6f);
            if (distance(palm, handle) <= .38f) return true;
        }
    }
    return false;
}

bool matches_entry(Object rider, Object human, std::uint32_t vehicle, Object player) noexcept {
    if (read<int>(rider, 4) != 1 || read<int>(rider, 0x60) != 0 ||
        read<std::uint32_t>(human, 0xd74) != vehicle || read<int>(human, 0xd7c) != 0)
        return false;
    const int phase = read<int>(rider, 8);
    // 5 approaches the door. Bit 2 is set on the occupied-seat path. At 13
    // the extraction initializer (0xB0E302) records the exact victim handle.
    return (phase == 5 && (read<unsigned>(rider, 0x20) & 4)) ||
           (phase == 13 && read<std::uint32_t>(human, 0x104c) == read<std::uint32_t>(player, 0x44));
}
} // namespace

std::optional<Reach> reachable_attempt() noexcept {
    const auto player = read<Object>(native::address(0x21703d4));
    if (!player) return {};
    const auto vehicle = read<std::uint32_t>(player, 0xd74);
    const auto car = driving(player, vehicle);
    if (!car) return {};
    const auto record = read<Object>(player, 0x10e0);
    if (!record || read<std::uint32_t>(record) != vehicle) return {};
    Vec handle{};
    for (int i = 0; i < 8; ++i) {
        const auto rider = record + 0x34c + i * 0xa8;
        if (read<int>(rider, 4) != 1) continue;
        const auto owner = read<std::uint32_t>(rider);
        const auto human = native::human_for_owner(owner);
        if (!human || human == player || read<unsigned char>(human, 0x3cc) == 1 ||
            read<Object>(human, 0x10e0) != record || read<unsigned char>(human, 0x595) != 0 ||
            !(read<float>(human, 0x1124) > 0.f) || !matches_entry(rider, human, vehicle, player))
            continue;
        if (!door_position(car, 0, handle)) return {};
        if (within_reach(human, handle)) return Reach{{owner, vehicle, human, record, 0}, handle};
    }
    return {};
}

bool handle_for_driver(const Attempt& a, Vec& handle, float& horizontal_speed) noexcept {
    const auto car = driving(read<Object>(native::address(0x21703d4)), a.vehicle);
    if (!car || !door_position(car, a.seat, handle)) return false;
    const auto body = read<Object>(car, 0x554);
    if (!body) return false;
    const auto velocity = read<Vec>(body, 0x1a0);
    horizontal_speed = std::hypot(velocity[0], velocity[2]);
    return std::isfinite(horizontal_speed);
}

bool request_ragdoll(const Attempt& a, int duration_ms) noexcept {
    const auto player = read<Object>(native::address(0x21703d4));
    const auto human = native::human_for_owner(a.owner);
    if (!human || human != a.human || human == player || read<unsigned char>(human, 0x3cc) == 1 ||
        !driving(player, a.vehicle) || a.seat != 0 || duration_ms <= 0)
        return false;
    const auto record = read<Object>(human, 0x10e0);
    if (record) {
        if (record != a.interaction || read<std::uint32_t>(record) != a.vehicle) return false;
        for (int i = 0; i < 8; ++i) {
            const auto rider = record + 0x34c + i * 0xa8;
            if (read<std::uint32_t>(rider) != a.owner || !matches_entry(rider, human, a.vehicle, player)) continue;
            // character_ragdoll performs its normal immunity, ownership and pool checks,
            // then cancels only this entering human's transaction at 0x9AC8F9..0x9AC90D.
            return native::request_native_ragdoll(human, duration_ms);
        }
    }
    // Pulling away can cancel entry before the associated record is cleared.
    // The stock on-foot check still has to accept the just-observed attacker.
    return !read<std::uint32_t>(human, 0xd74) && native::request_hit_ragdoll(human, duration_ms);
}
} // namespace sr2::carjack_native
