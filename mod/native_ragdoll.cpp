#include "native_ragdoll.hpp"
#include "ragdoll_host.hpp"
#include <windows.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <stdexcept>

static_assert(sizeof(void*) == 4);
namespace sr2::native {
namespace {
Object image_base;
template <class T> T read(const void* location) noexcept {
    T result;
    std::memcpy(&result, location, sizeof(result));
    return result;
}
template <class T> T member(Object object, unsigned offset) noexcept { return read<T>(object + offset); }
float dot(const float* a, const float* b) noexcept { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
int rig_index(Object human) noexcept {
    auto* handle = member<Object>(human, 0x5e0);
    return handle ? read<int>(handle) : -1;
}
constexpr unsigned knockdown_timer_offset = 0xae8;
int timer_remaining_ms(Object timer) noexcept {
    const auto remaining_time = address(0xbdd260);
    int remaining;
    // clang-format off
    __asm {
        mov eax, timer
        call remaining_time
        mov remaining, eax
    }
    // clang-format on
    return remaining;
}
} // namespace

void use_image(Object image) noexcept { image_base = image; }
Object address(std::uintptr_t preferred) noexcept { return image_base + (preferred - 0x400000u); }
Vec add(Vec a, Vec b) noexcept { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
Vec subtract(Vec a, Vec b) noexcept { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec cross(Vec a, Vec b) noexcept {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
bool finite(Vec v) noexcept { return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]); }
Vec to_sdk(Vec v) noexcept { return {v[0], v[2], v[1]}; }
Vec to_sdk_spin(Vec v) noexcept { return {-v[0], -v[2], -v[1]}; }

Ragdoll active_slot(unsigned index) noexcept {
    if (index >= 12)
        return {};
    Ragdoll result;
    result.record = address(0x29600f0) + index * 0x12a0;
    result.owner = member<std::uint32_t>(result.record, 0xf70);
    static std::array<std::array<std::uint32_t, 4>, 12> last{};
    const std::array<std::uint32_t, 4> layout{result.owner, member<unsigned char>(result.record, 0x1108),
                                              member<unsigned>(result.record, 0xe8c),
                                              member<unsigned>(result.record, 0xf7c)};
    if (layout != last[index]) {
        last[index] = layout;
        if (result.owner) {
            char line[165];
            std::snprintf(line, sizeof(line), "SR2 slot %u owner=%08X in_world=%u mapped=%u bodies=%u", index,
                          result.owner, layout[1], layout[2], layout[3]);
            host_log(line);
        }
    }
    if (!result.owner || member<unsigned char>(result.record, 0x1108) != 1 ||
        member<int>(result.record, 0xe8c) != 11 || member<int>(result.record, 0xf7c) != 11)
        return {};
    result.human = read<Object>(address(0x2149c64) + 16 * (result.owner & 0xfff));
    if (!result.human || member<std::uint32_t>(result.human, 0x44) != result.owner ||
        member<int>(result.human, 0x4c) != 1)
        return {};
    const auto array = member<Object>(result.record, 0xf74);
    if (!array)
        return {};
    result.bodies = read<Bodies>(array);
    for (auto body : result.bodies) {
        if (!body || !member<Object>(body, 8))
            return {};
    }
    return result;
}

bool same_instance(const Ragdoll& a, const Ragdoll& b) noexcept {
    return a.owner == b.owner && a.human == b.human && a.bodies == b.bodies;
}
pose::Rig bind_rig(const Ragdoll& doll) {
    const int key = rig_index(doll.human);
    if (key < 0)
        throw std::runtime_error("Character has no animation rig");
    const auto instance = address(0x340d240) + (key % 190) * 0x5e8;
    const auto asset = member<Object>(instance, 0x18);
    if (!asset)
        throw std::runtime_error("Character rig is unloaded");
    const int count = member<int>(asset, 0x24);
    const auto records = member<Object>(asset, 0x38);
    if (!records || count <= 0 || count > 512)
        throw std::runtime_error("Unexpected resident bone table");
    std::vector<pose::BindBone> bones;
    bones.reserve(count);
    for (int i = 0; i < count; ++i) {
        auto* r = records + 36 * i;
        const char* name = read<const char*>(r);
        if (!name)
            throw std::runtime_error("Unnamed resident bone");
        const auto size = strnlen_s(name, 256);
        if (size == 256)
            throw std::runtime_error("Invalid resident bone name");
        bones.push_back({{name, size}, 0, member<int>(r, 28), member<Vec>(r, 4), member<Vec>(r, 16)});
    }
    auto rig = pose::from_bind_bones(bones);
    const auto animation = member<Object>(doll.human, 0x5e0);
    const float scale = member<float>(animation, 0x238);
    if (!std::isfinite(scale) || scale <= 0)
        throw std::runtime_error("Invalid live SR2 rig scale");
    for (std::size_t bone = 0; bone < rig.names.size(); ++bone)
        for (int axis = 0; axis < 3; ++axis)
            rig.bind_frames[7 * bone + axis] *= scale;
    char detail[210];
    std::snprintf(detail, sizeof(detail), "SR2 resident rig bones=%zu scale=%.7g hip_z=%.6g", rig.names.size(),
                  scale, rig.bind_frames[7 * rig.hips + 2]);
    host_log(detail);
    return rig;
}

bool sample_skeleton(const Ragdoll& doll, const pose::Rig& rig, std::span<float> frames) noexcept {
    const auto key = rig_index(doll.human);
    if (key < 0 || frames.size() != 7 * rig.names.size() || rig.names.size() > 512)
        return false;
    const auto instance = address(0x340d240) + (key % 190) * 0x5e8;
    const auto descriptor = member<Object>(instance, 0x228);
    if (!descriptor || !member<Object>(instance, 4))
        return false;
    const int active = member<int>(descriptor, 4);
    if (active <= 0 || active > 128 || active > static_cast<int>(rig.names.size()))
        return false;
    std::array<int, 512> compact;
    compact.fill(-1);
    for (int i = 0; i < active; ++i) {
        const int asset_bone = member<std::int16_t>(descriptor, 8 + 2 * i);
        if (asset_bone < 0 || asset_bone >= static_cast<int>(rig.names.size()) || compact[asset_bone] >= 0)
            return false;
        compact[asset_bone] = i;
    }
    const auto origin = doll.human + 0x14;
    const auto axes = doll.human + 0x20;
    const auto get_transform = address(0xcedf10);
    for (int bone = 0; bone < static_cast<int>(rig.names.size()); ++bone) {
        const int index = compact[bone];
        auto* out = frames.data() + 7 * bone;
        if (index < 0) {
            // This LOD omitted the bone. Carry its bind offset through the
            // animated parent, without reading past the compact palette.
            int parent = rig.native_parents[bone];
            if (parent < 0 || parent >= bone)
                return false;
            const float* p = frames.data() + 7 * parent;
            Vec offset{};
            for (int k = 0; k < 3; ++k)
                offset[k] = rig.bind_frames[7 * bone + k] - rig.bind_frames[7 * parent + k];
            Vec q{p[3], p[4], p[5]};
            Vec v = cross(q, offset);
            for (auto& x : v)
                x *= 2.f;
            Vec tilt = cross(q, v);
            for (int k = 0; k < 3; ++k)
                out[k] = p[k] + offset[k] + p[6] * v[k] + tilt[k];
            std::copy_n(p + 3, 4, out + 3);
            continue;
        }
        float rotation[9]{}, position[3]{};
        // clang-format off
        __asm {
            lea eax, rotation
            push eax
            lea eax, position
            push eax
            push axes
            push origin
            push index
            mov ecx, key
            call get_transform
            add esp, 20
        }
        // clang-format on
        if (!pose::from_sr2_transform(rotation, position, out)) return false;
    }
    return true;
}
int start_bone(const Ragdoll& doll, int shape) noexcept { return member<int>(doll.record, 0xe90 + 4 * shape); }
bool dead(const Ragdoll& doll) noexcept {
    return reinterpret_cast<unsigned char(__cdecl*)(Object)>(address(0x985630))(doll.human) != 0;
}
bool local_player(const Ragdoll& doll) noexcept { return read<Object>(address(0x21703d4)) == doll.human; }
bool npc(Object human) noexcept {
    // The stock player-human predicate at 0x926600 checks both fields.
    return human && member<unsigned>(human, 0x4c) == 1 && member<unsigned char>(human, 0x3cc) != 1;
}
bool recovery_actor(Object human) noexcept {
    return npc(human) || (human && human == read<Object>(address(0x21703d4)) && member<unsigned>(human, 0x4c) == 1);
}
bool getting_up(Object human) noexcept {
    return human && member<unsigned char>(human, 0x595) == 3;
}
Object human_for_owner(std::uint32_t owner) noexcept {
    if (!owner)
        return nullptr;
    const auto human = read<Object>(address(0x2149c64) + (owner & 0xfff) * 16);
    return human && member<std::uint32_t>(human, 0x44) == owner && member<unsigned>(human, 0x4c) == 1 ? human
                                                                                                      : nullptr;
}
namespace {
bool owned_locally(Object human) noexcept {
    const auto check = address(0x806720);
    unsigned char result;
    __asm {
        mov eax, human
        call check
        mov result, al
    }
    return result != 0;
}

bool free_on_foot(Object human) noexcept {
    const auto check = address(0x95f500);
    unsigned char result;
    __asm {
        mov eax, human
        call check
        mov result, al
    }
    return result != 0;
}

bool request_on_foot_ragdoll(Object human, int duration_ms) noexcept {
    return human && free_on_foot(human) && request_native_ragdoll(human, duration_ms);
}
} // namespace

bool animated_on_foot(Object human) noexcept {
    return human && member<unsigned char>(human, 0x595) == 0 && free_on_foot(human);
}

// Native root-motion placement at 0x9A5276 keeps the avatar, camera target
// and phantom together without starting a new action on the character.
static void set_character_origin(Object human, const Vec& position) noexcept {
    const auto set_origin = address(0x95f090);
    const Vec* origin = &position;
    __asm {
        push 0
        push -1
        push 0
        push origin
        mov eax, human
        call set_origin
        add esp, 16
    }
}

bool place_exiting_player(const Ragdoll& doll, Vec origin) noexcept {
    const auto human = doll.human;
    if (!human || !local_player(doll) || human_for_owner(doll.owner) != human || !owned_locally(human) ||
        member<unsigned char>(human, 0x595) || !finite(origin)) return false;
    const auto controller = member<Object>(human,0x570);
    if (!controller || !member<Object>(controller,8) || !member<Object>(controller,0x10) ||
        !member<Object>(controller,0x14)) return false;
    set_character_origin(human,origin);
    return true;
}

bool place_upright(const Ragdoll& doll, Vec ground_origin, Vec forward) noexcept {
    const auto human = doll.human;
    if (!human || !doll.record || human_for_owner(doll.owner) != human ||
        member<std::uint32_t>(doll.record, 0xf70) != doll.owner || !recovery_actor(human) ||
        !finite(ground_origin) || !finite(forward) || !owned_locally(human) || !free_on_foot(human) ||
        dead(doll) || member<unsigned char>(human, 0x591) != 7) return false;
    const auto mode = member<unsigned char>(human, 0x595), state = member<unsigned char>(human, 0x592);
    const bool from_ground = mode == 3 && state == 0x12;
    const bool from_standing = (mode == 1 || mode == 2) && state == 0x11;
    const auto controller = member<Object>(human, 0x570);
    const float length = std::hypot(forward[0], forward[2]);
    if ((!from_ground && !from_standing) || !controller || !member<Object>(controller, 8) ||
        !member<Object>(controller, 0x10) || !member<Object>(controller, 0x14) ||
        !std::isfinite(length) || length < 0.0001f) return false;

    if (from_standing) {
        // The direct handoff skips 0x9AD190. Restore the standing character
        // shape and its ordinary interaction filter as the stock get-up does.
        const auto set_posture = address(0x735ef0), set_filter = address(0x963090);
        __asm {
            mov ecx, controller
            xor edi, edi
            push 1
            call set_posture
            push 0
            push 1
            mov eax, human
            call set_filter
            add esp, 8
        }
    }
    forward = {forward[0] / length, 0.f, forward[2] / length};
    constexpr Vec up{0.f, 1.f, 0.f};
    using SetBasis = void(__stdcall*)(Object, const Vec*, const Vec*);
    reinterpret_cast<SetBasis>(address(0xbe4c80))(human + 0x20, &forward, &up);

    // Use the same character/controller placement as stock recovery root
    // motion at 0x9A5276. SR2 maintains three origin copies and the phantom.
    set_character_origin(human,ground_origin);
    constexpr std::array<int, 2> expired{-1, -1};
    constexpr float complete = 1.f;
    std::memcpy(human + 0xae8, expired.data(), sizeof(expired));
    std::memcpy(human + 0x628, &complete, sizeof(complete));
    return true;
}

bool request_native_ragdoll(Object human, int duration_ms) noexcept {
    if (!human || duration_ms <= 0 || member<unsigned char>(human, 0x595) != 0 ||
        !(member<float>(human, 0x1124) > 0.f) || !owned_locally(human)) return false;
    // Same entry and options as the native character_ragdoll action. Its own
    // checks honor immunity, actor state, and the available ragdoll pool.
    using ApplyHit = unsigned char(__cdecl*)(Object, int, int, int, int, int, int, int);
    return reinterpret_cast<ApplyHit>(address(0x9ac180))(human, duration_ms, 0, 0, 0, 0, 1, 0) != 0;
}

bool can_begin_recovery(Object human) noexcept {
    if (!recovery_actor(human)) return false;
    const auto mode = member<unsigned char>(human, 0x595);
    // SR2 can retain a live slot while blending into an explicit get-up (3).
    return mode != 0 && mode != 3 && owned_locally(human) && free_on_foot(human);
}

bool can_hold_pose(Object human) noexcept {
    return npc(human) && can_begin_recovery(human);
}

bool request_hit_ragdoll(Object human, int duration_ms) noexcept {
    return npc(human) && request_on_foot_ragdoll(human, duration_ms);
}

int tase_remaining_ms(const Ragdoll& doll) noexcept {
    // SR2's stun hit uses convulsion mode (2) with the native knockdown timer.
    if (!doll.human || member<unsigned char>(doll.human, 0x595) != 2)
        return 0;
    const auto timer = doll.human + knockdown_timer_offset;
    return read<int>(timer) < 0 ? 0 : std::max(0, timer_remaining_ms(timer));
}

void keep_knockdown_for(Object human, int duration_ms) noexcept {
    // State 7/0x11 is the ordinary knockdown, before the get-up animation.
    // As in human_apply_hit at 0x9ac68c, extend its ordinary recovery clock.
    // SR2 separately manages emergencies, mission transitions and slot eviction.
    if (!can_hold_pose(human) || member<unsigned char>(human, 0x591) != 7 ||
        member<unsigned char>(human, 0x592) != 0x11 || member<unsigned char>(human, 0x595) != 1)
        return;
    const auto timer = human + knockdown_timer_offset;
    if (read<int>(timer) < 0)
        return;
    const auto set_time = address(0xbdd100);
    // clang-format off
    if (timer_remaining_ms(timer) < duration_ms) {
        __asm {
            mov ecx, timer
            mov eax, duration_ms
            call set_time
        }
    }
    // clang-format on
}

std::uint32_t request_player_ragdoll() noexcept {
    // SR2's pause depth and cutscene flags also cover a loaded player in menus.
    if (read<int>(address(0x2527c08)) > 0 || read<unsigned char>(address(0x2527d14)) ||
        read<unsigned char>(address(0x2527d15)))
        return 0;
    const auto human = read<Object>(address(0x21703d4));
    if (!human)
        return 0;
    const auto owner = member<std::uint32_t>(human, 0x44);
    return human_for_owner(owner) == human && request_on_foot_ragdoll(human, 6000) ? owner : 0;
}
bool burning(const Ragdoll& doll) noexcept {
    // The native character_is_on_fire binding tests this flags word.
    return (member<unsigned>(doll.human, 0xc0) & 0x400u) != 0;
}
float health_fraction(const Ragdoll& doll) noexcept {
    const int maximum = member<int>(doll.human, 0x1120);
    const float current = member<float>(doll.human, 0x1124);
    if (maximum <= 0 || !std::isfinite(current))
        return 1.f;
    return std::clamp(current / static_cast<float>(maximum), 0.f, 1.f);
}
Transform body_transform(Object b) noexcept { return member<Transform>(b, 0xe0); }
Vec hip_position(const Ragdoll& doll) noexcept { return member<Vec>(doll.bodies[1], 0x110); }
Vec linear_velocity(Object b) noexcept { return member<Vec>(b, 0x1a0); }
Vec angular_velocity(Object b) noexcept { return member<Vec>(b, 0x1b0); }
Vec center_of_mass(Object b) noexcept { return member<Vec>(b, 0x130); }
unsigned motion_type(Object b) noexcept { return member<unsigned char>(b, 0xd8); }
bool set_motion_type(Object body, unsigned type) noexcept {
    // Same arguments as SR2's dynamic/keyframed transition in 0x6fd1e0.
    using Change = void(__fastcall*)(Object, int, unsigned, int);
    reinterpret_cast<Change>(address(0xd60df0))(body, 0, type, 1);
    return motion_type(body) == type;
}
void set_body_state(Object body, const Transform& t, Vec velocity, Vec spin) noexcept {
    const auto motion = body + 0xd0;
    const auto table = read<Object>(motion);
    using SetValue = void(__thiscall*)(Object, const void*);
    const auto transform = read<SetValue>(table + 0x3c);
    const auto linear = read<SetValue>(table + 0x40);
    const auto angular = read<SetValue>(table + 0x44);
    alignas(16) float v[4]{velocity[0], velocity[1], velocity[2], 0};
    alignas(16) float w[4]{spin[0], spin[1], spin[2], 0};
    transform(motion, &t);
    linear(motion, v);
    angular(motion, w);
    // Complete Havok's transform change, including its broadphase notification.
    const auto moved = address(0xd607b0);
    // clang-format off
    __asm {
        mov eax, body
        call moved
    }
    // clang-format on
}
Transform native_transform(const Frame& sdk) {
    float axes[9];
    Transform t{};
    if (!pose::to_sr2_transform(sdk.data(), axes, t.axis[3]))
        throw std::runtime_error("Invalid solver transform");
    for (int i = 0; i < 3; ++i)
        std::copy_n(axes + 3 * i, 3, t.axis[i]);
    return t;
}
Transform compose(const Transform& a, const Transform& b) noexcept {
    Transform t{};
    for (int j = 0; j < 4; ++j)
        for (int i = 0; i < 3; ++i) {
            t.axis[j][i] =
                a.axis[0][i] * b.axis[j][0] + a.axis[1][i] * b.axis[j][1] + a.axis[2][i] * b.axis[j][2];
            if (j == 3)
                t.axis[j][i] += a.axis[3][i];
        }
    return t;
}
Transform relative_to(const Transform& parent, const Transform& child) noexcept {
    Transform r{};
    for (int j = 0; j < 4; ++j) {
        Vec v{child.axis[j][0], child.axis[j][1], child.axis[j][2]};
        if (j == 3)
            for (int k = 0; k < 3; ++k)
                v[k] -= parent.axis[3][k];
        for (int i = 0; i < 3; ++i)
            r.axis[j][i] = dot(parent.axis[i], v.data());
    }
    return r;
}
} // namespace sr2::native
