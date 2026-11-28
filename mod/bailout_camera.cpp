#include "bailout_camera.hpp"
#include "player_contact.hpp"
#include "ragdoll_host.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <numbers>

namespace sr2::bailout_camera {
namespace {
using namespace player_contact;
using native::Object;

struct Transition {
    std::uint32_t player{}, vehicle{}, started{}, updated{}, yielding{};
    Vec torso{}, initial_framing{}, last_native_forward{};
    float duration{}, driving_fov{}, driving_radius{}, driving_yaw{}, driving_pitch{}, yaw{};
    bool giving_control_back{}, left_seat{};
} state;

template<class T> T read(Object src, unsigned offset = 0) noexcept {
    T value;
    std::memcpy(&value, src + offset, sizeof(value));
    return value;
}

template<class T> T game_value(unsigned va) noexcept {
    return read<T>(native::address(va));
}

Object vehicle_for(std::uint32_t handle) noexcept {
    const Object vehicle = read<Object>(native::address(0x2149c64), (handle & 0xfff) * 16);
    return vehicle && read<std::uint32_t>(vehicle, 0x44) == handle && read<unsigned>(vehicle, 0x4c) == 5
               ? vehicle : nullptr;
}

float ease(float t) noexcept {
    // GTA IV CCamInterp selects this half-cosine for both channels of the
    // FollowVehicle -> FollowPed transition.
    return .5f * (1.f - std::cos(std::numbers::pi_v<float> * std::clamp(t, 0.f, 1.f)));
}

float azimuth(Vec v) noexcept { return std::atan2(v[0], v[2]); }
float elevation(Vec v) noexcept { return std::atan2(v[1], std::hypot(v[0], v[2])); }
float angle_delta(float a, float b) noexcept {
    return std::remainder(a - b, 2.f * std::numbers::pi_v<float>);
}

float elapsed(std::uint32_t now, std::uint32_t then) noexcept {
    // SR2's simulation clock wraps at 1,800,000,000 ms.
    return static_cast<float>(now >= then ? now - then : 1800000000u - then + now) * .001f;
}

void finish(const char* reason) noexcept {
    char line[132];
    std::snprintf(line, sizeof(line), "Bailout camera returned to gameplay at %.2f s (%s).",
                  elapsed(game_value<std::uint32_t>(0xe843ac), state.started), reason);
    host_log(line);
    state = {};
}

bool __cdecl visible_to_camera(std::uint32_t owner, unsigned shape, int special) noexcept {
    // After SR2 detaches the seat its normal filter immediately treats the
    // departing car as a wall, even while our outgoing eye still follows it.
    if (!special && owner == state.vehicle) return false;
    using Filter = bool(__cdecl*)(std::uint32_t, unsigned, int);
    return reinterpret_cast<Filter>(native::address(0x4941f0))(owner, shape, special);
}

Vec clip_eye(const Vec& anchor, const Vec& eye) noexcept {
    // Same sphere cast and visibility filter as SR2's normal follow camera.
    const auto clip = native::address(0x4938c0);
    const auto filter = &visible_to_camera;
    Vec result{};
    auto* output = result.data();
    const auto* start = anchor.data();
    const auto* end = eye.data();
    __asm {
        push filter
        push output
        mov edi, end
        mov eax, start
        call clip
        add esp, 8
    }
    return result;
}
} // namespace

void reset() noexcept { state = {}; }

void begin(std::uint32_t player, std::uint32_t vehicle, Vec torso, float speed) noexcept {
    reset();
    const auto car = vehicle_for(vehicle);
    if (!car || game_value<unsigned>(0x25f5ae8) != 0) return;
    const auto target = game_value<std::uint32_t>(0x25f5bb0);
    if (target != player && target != vehicle) return;

    const Vec eye = game_value<Vec>(0x25f5b14);
    const Vec forward = game_value<Vec>(0x25f5b50);
    const float depth = dot(sub(torso, eye), forward);
    const float fov = game_value<float>(0xe9d650);
    if (!finite(torso) || !finite(eye) || !finite(forward) ||
        !(depth > .2f && depth < 30.f && fov > 5.f && fov < 150.f)) return;

    state.player = player;
    state.vehicle = vehicle;
    state.torso = torso;
    state.started = state.updated = game_value<std::uint32_t>(0xe843ac);
    const Vec boom = sub(eye, torso);
    state.driving_radius = length(boom);
    state.yaw = state.driving_yaw = azimuth(boom);
    state.driving_pitch = elevation(boom);
    state.last_native_forward = forward;
    state.initial_framing = sub(add(eye, mul(forward, depth)), torso);
    state.driving_fov = fov;
    // The moving road-vehicle branch in GTA IV uses three seconds above 3 m/s.
    state.duration = speed > 3.f ? 3.f : 1.f;
}

void track(std::uint32_t player, Vec torso) noexcept {
    if (!state.player || player != state.player) return;
    if (!finite(torso) || length(sub(torso, state.torso)) > 16.f) return finish("actor moved discontinuously");
    state.torso = torso;
    state.updated = game_value<std::uint32_t>(0xe843ac);
}

void update_view() noexcept {
    if (!state.player) return;
    const auto human = game_value<Object>(0x21703d4);
    const auto target = game_value<std::uint32_t>(0x25f5bb0);
    if (!human || read<std::uint32_t>(human, 0x44) != state.player ||
        !(read<float>(human, 0x1124) > 0.f) || game_value<unsigned>(0x25f5ae8) != 0 ||
        (target != state.player && target != state.vehicle) || game_value<int>(0x2527c08) > 0 ||
        game_value<unsigned char>(0x2527d14) || game_value<unsigned char>(0x2527d15)) return finish("camera or player changed");
    const auto riding = read<std::uint32_t>(human, 0xd74);
    if (riding && (riding != state.vehicle || state.left_seat)) return finish("entered vehicle");
    if (!riding) state.left_seat = true;

    const auto now = game_value<std::uint32_t>(0xe843ac);
    const float age = elapsed(now, state.started);
    if (!state.giving_control_back && elapsed(now, state.updated) > .15f) {
        state.giving_control_back = true;
        state.yielding = now;
    }
    const float handback = state.giving_control_back ? ease(elapsed(now, state.yielding) / .22f) : 0.f;
    const float t = std::lerp(ease(age / state.duration), 1.f, handback);

    // Both endpoints stay live during the original camera interpolation.
    // Use SR2's already collision-tested, player-controlled eye as the destination.
    auto* snapshot = native::address(0xe9d620);
    const Vec foot_eye = read<Vec>(snapshot);
    const Vec foot_forward = read<Vec>(snapshot, 36);
    const Vec foot_up = read<Vec>(snapshot, 24);
    const float foot_fov = read<float>(snapshot, 48);
    if (!finite(foot_eye) || !finite(foot_up) || !finite(foot_forward) ||
        length(sub(foot_eye, state.torso)) > 32.f || !std::isfinite(foot_fov)) return finish("invalid view");
    const auto look = game_value<std::array<float, 2>>(0x2348534);
    const float dt = std::clamp(game_value<float>(0xe8437c), 0.f, .1f);
    if (std::hypot(look[0], look[1]) > .05f) {
        // Apply the orbit the native input code actually produced, including
        // mouse sensitivity and inversion. Automatic recentering at seat
        // release can also change these axes, so bound a single input sample.
        const float yaw_limit = std::min(3.5f, std::abs(look[0]) * 2.5f) * dt;
        const float pitch_limit = std::min(3.5f, std::abs(look[1]) * 2.5f) * dt;
        const float yaw_step = std::clamp(angle_delta(azimuth(foot_forward), azimuth(state.last_native_forward)),
                                          -yaw_limit, yaw_limit);
        const float pitch_step = std::clamp(elevation(foot_forward) - elevation(state.last_native_forward),
                                            -pitch_limit, pitch_limit);
        state.yaw += yaw_step;
        state.driving_yaw += yaw_step;
        state.driving_pitch = std::clamp(state.driving_pitch - pitch_step, -1.48f, 1.48f);
    }
    state.last_native_forward = foot_forward;
    // Carry the driver's orbit with the visible torso. Once they separate,
    // an empty car turning or hitting a kerb must not tow the view sideways.
    const Vec foot_boom = sub(foot_eye, state.torso);
    const float foot_yaw = std::hypot(foot_boom[0], foot_boom[2]) > .5f ? azimuth(foot_boom) : state.yaw;
    const float target_yaw = state.driving_yaw + t * angle_delta(foot_yaw, state.driving_yaw);
    const float max_turn = std::lerp(.85f, 3.2f, t) * dt;
    state.yaw += std::clamp(angle_delta(target_yaw, state.yaw), -max_turn, max_turn);
    if (t >= 1.f && (std::abs(angle_delta(foot_yaw, state.yaw)) < .02f || age > state.duration + 1.f))
        return finish(state.giving_control_back ? "physical pose ended" : "blend complete");
    const float radius = std::lerp(state.driving_radius, length(foot_boom), t);
    const float pitch = std::lerp(state.driving_pitch, elevation(foot_boom), t);
    const float horizontal = radius * std::cos(pitch);
    const Vec desired = add(state.torso, {horizontal * std::sin(state.yaw), radius * std::sin(pitch),
                                          horizontal * std::cos(state.yaw)});
    const Vec focus = add(state.torso, mul(state.initial_framing, 1.f - t));
    const Vec anchor = add(state.torso, Vec{0.f, .28f, 0.f});
    const Vec eye = clip_eye(anchor, desired);
    if (!finite(eye)) return finish("invalid camera collision result");
    const float depth = std::max(.4f, dot(sub(state.torso, foot_eye), foot_forward));
    const Vec foot_aim = add(foot_eye, mul(foot_forward, depth));
    const Vec forward = normalize(sub(mix(focus, foot_aim, t), eye));
    const Vec world_up{0.f, 1.f, 0.f};
    const Vec level_right = normalize(cross(world_up, forward));
    const Vec native_right = normalize(cross(world_up, foot_forward));
    if (dot(level_right, level_right) < .9f || dot(native_right, native_right) < .9f) return;
    // Preserve the game's actual roll around its own view direction. Reusing
    // its tilted up vector with a different view direction banks a level road.
    const float roll_cos = dot(foot_up, cross(foot_forward, native_right));
    const float roll_sin = -dot(foot_up, native_right);
    const Vec right = normalize(add(mul(level_right, roll_cos), mul(cross(forward, level_right), roll_sin)));
    const Basis basis{right, cross(forward, right), forward};
    const float fov = std::lerp(state.driving_fov, foot_fov, t);
    std::memcpy(snapshot, eye.data(), sizeof(eye));
    std::memcpy(snapshot + 12, basis.data(), sizeof(basis));
    std::memcpy(snapshot + 48, &fov, sizeof(fov));
}
} // namespace sr2::bailout_camera
