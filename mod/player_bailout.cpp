#include "player_bailout.hpp"
#include "bailout_camera.hpp"
#include "player_contact.hpp"
#include "world_collision.hpp"
#include "vehicle_exit.hpp"
#include "render_pose.hpp"
#include "ragdoll_host.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace sr2::player_bailout {
namespace {
using native::Object;
using native::Vec;
using player_contact::dot;
using player_contact::mul;

enum class Phase { idle, driving, exiting, requested };
struct Driver {
    Phase phase{};
    std::uint32_t owner{};
    Departure release{};
    Vec lower{}, upper{};
    float elapsed{}, requested_age{};
    bool measured_bounds{};
    pose::Rig rig;
    int chest{-1};
    std::vector<float> current, previous, scratch;
    Vec local_hip{}, exit_velocity{};
    float sampled_at{-1.f}, pose_interval{};
    pose::VehicleExit clip;
    std::vector<float> skin;
} driver;
const NmVehicleExits* clips{};

template<class T> T read(Object object, unsigned offset = 0) noexcept {
    T value;
    std::memcpy(&value, object + offset, sizeof(value));
    return value;
}

Object automobile(std::uint32_t id) noexcept {
    if (!id) return nullptr;
    const auto car = read<Object>(native::address(0x2149c64) + (id & 0xfff) * 16);
    if (!car || read<std::uint32_t>(car, 0x44) != id || read<unsigned>(car, 0x4c) != 5 ||
        (read<unsigned>(car, 0x80) & 0xb) || read<unsigned char>(car, 0x84d8) != 1) return nullptr;
    const auto info = read<Object>(car, 0x84e4);
    // The PC get_char_vehicle_type binding maps info kind zero to VT_AUTOMOBILE.
    return info && read<int>(info, 0x9c) == 0 ? car : nullptr;
}

Object interaction(Object human, std::uint32_t owner, std::uint32_t vehicle) noexcept {
    const auto record = read<Object>(human, 0x10e0);
    if (!record || read<std::uint32_t>(record) != vehicle) return nullptr;
    for (int i = 0; i < 8; ++i) {
        const auto rider = record + 0x34c + i * 0xa8;
        if (read<std::uint32_t>(rider) == owner) return rider;
    }
    return nullptr;
}

bool voluntary_exit(Object rider) noexcept {
    if (!rider || read<int>(rider, 4) != 2 || read<int>(rider, 8) != 0x1e) return false;
    // SR2's animated exit selects standard, fast, at-speed or dive here.
    // Carjacking uses phase 0x1c. A script teleport skips this phase altogether.
    const int motion = read<int>(rider, 0xc);
    return motion >= 0xe && motion <= 0x11;
}

Vec bone_position(std::span<const float> frames, int bone) noexcept {
    const auto p = frames.data() + 7 * bone;
    return native::to_sdk({p[0], p[1], p[2]}); // The native/SDK axis swap is its own inverse.
}

bool chassis_frame(Object body, native::Frame& frame) {
    float axes[9];
    for (int i=0; i<3; ++i) std::memcpy(axes+3*i,body+0xe0+16*i,3*sizeof(float));
    return pose::from_sr2_transform(axes,read<Vec>(body,0x110).data(),frame.data());
}

void begin_pose(const native::Ragdoll& human, Object body) {
    driver.rig = native::bind_rig(human);
    const auto chest = std::find(driver.rig.parts.begin(), driver.rig.parts.end(), 9);
    if (chest == driver.rig.parts.end()) return;
    driver.chest = static_cast<int>(chest - driver.rig.parts.begin());
    const auto size = 7 * driver.rig.names.size();
    driver.scratch.resize(size);
    driver.current.reserve(size);
    driver.previous.reserve(size);
    native::Frame car;
    if (!clips || !driver.measured_bounds || !chassis_frame(body,car) ||
        !native::sample_skeleton(human,driver.rig,driver.scratch)) return;
    const auto delta=native::subtract(bone_position(driver.scratch,driver.rig.hips),read<Vec>(body,0x110));
    const float side=dot(delta,read<Vec>(body,0xe0));
    if (!driver.clip.begin(clips,driver.rig,driver.scratch,car,side>0.f)) return;
    driver.skin.resize(size);
    driver.previous.resize(size);
    driver.current.resize(size);
    driver.release.authored=true;
    driver.release.variant=driver.clip.variant();
}

void sample_pose(const native::Ragdoll& human, Object body) {
    if (driver.chest < 0 || driver.elapsed - driver.sampled_at < 1.f / 75.f ||
        !native::sample_skeleton(human, driver.rig, driver.scratch)) return;
    const auto hip = bone_position(driver.scratch, driver.rig.hips);
    const auto delta = native::subtract(hip, read<Vec>(body, 0x110));
    const std::array<Vec, 3> axes{read<Vec>(body, 0xe0), read<Vec>(body, 0xf0), read<Vec>(body, 0x100)};
    const Vec local{dot(axes[0], delta), dot(axes[1], delta), dot(axes[2], delta)};
    if (!native::finite(local) || dot(local, local) > 100.f) return;
    if (!driver.current.empty() && driver.scratch == driver.current) return;
    const float dt = driver.elapsed - driver.sampled_at;
    if (!driver.current.empty() && dt <= .10f) {
        driver.previous.swap(driver.current);
        driver.pose_interval = dt;
        // Measure the actor's movement through the door in the rotating car frame.
        // SR2 brakes an abandoned vehicle even while the exit animation is playing.
        auto step = mul(native::subtract(local, driver.local_hip), 1.f / dt);
        step[0] = std::clamp(step[0], -5.f, 5.f);
        step[1] = std::clamp(step[1], -4.f, 2.f);
        step[2] = std::clamp(step[2], -2.f, 2.f);
        driver.exit_velocity = player_contact::turn(axes, step);
    } else {
        driver.previous.clear();
        driver.pose_interval = 0.f;
        driver.exit_velocity = {};
    }
    driver.current.assign(driver.scratch.begin(), driver.scratch.end());
    driver.local_hip = local;
    driver.sampled_at = driver.elapsed;
}

bool outside_door(Object body) noexcept {
    if (!driver.measured_bounds || driver.current.empty()) return false;
    const auto side = read<Vec>(body, 0xe0);
    const auto origin = read<Vec>(body, 0x110);
    const float hip = driver.local_hip[0];
    const float chest = dot(native::subtract(bone_position(driver.current, driver.chest), origin), side);
    // The entity origin can cross the door while its animated pelvis is still in the seat.
    // Leave room for the torso capsule on the solver's solid chassis box.
    constexpr float torso_radius = .23f;
    return std::max(hip, chest) < driver.lower[0] - torso_radius ||
           std::min(hip, chest) > driver.upper[0] + torso_radius;
}

bool sample_clip(Object body, float seconds) noexcept {
    native::Frame car;
    if (!chassis_frame(body,car) || !driver.clip.sample(driver.rig,car,driver.elapsed,driver.current)) return false;
    driver.pose_interval=std::min(driver.elapsed,seconds);
    if (!driver.clip.sample(driver.rig,car,driver.elapsed-driver.pose_interval,driver.previous)) return false;
    const auto hip=bone_position(driver.current,driver.rig.hips);
    const auto delta=native::subtract(hip,read<Vec>(body,0x110));
    driver.local_hip[0]=dot(delta,read<Vec>(body,0xe0));
    driver.sampled_at=driver.elapsed;
    for (std::size_t i=0;i<driver.skin.size();i+=7)
        pose::change_frame_basis(driver.current.data()+i,driver.skin.data()+i);
    driver.release.spin=native::angular_velocity(body);
    driver.release.pivot=hip;
    driver.release.velocity=native::add(native::linear_velocity(body),native::cross(driver.release.spin,
                                       native::subtract(hip,native::center_of_mass(body))));
    driver.release.clip_seconds=driver.elapsed;
    return native::finite(driver.release.velocity) && native::finite(driver.release.spin);
}
} // namespace

void clear() noexcept { driver = {}; }

void set_animations(const NmVehicleExits* installed) noexcept { clips=installed; }

bool animating(std::uint32_t owner) noexcept {
    return driver.phase==Phase::exiting && driver.release.authored && driver.owner==owner;
}

std::optional<CollisionFocus> collision_focus() noexcept {
    if ((driver.phase==Phase::exiting || driver.phase==Phase::requested) &&
        driver.release.authored && driver.sampled_at>=0.f)
        return CollisionFocus{driver.owner,driver.release.pivot};
    return {};
}

void render(Object human) noexcept {
    if ((driver.phase!=Phase::exiting && driver.phase!=Phase::requested) || !driver.release.authored ||
        driver.sampled_at<0.f || read<Object>(native::address(0x21703d4))!=human ||
        read<std::uint32_t>(human,0x44)!=driver.owner) return;
    pose::RenderMetrics metrics{};
    if (pose::write_render_pose(native::address(0x400000),human,driver.skin,metrics,{},pose::RenderState::vehicle_exit))
        ++driver.release.draws;
}

void sample(float seconds) noexcept {
    const auto human = read<Object>(native::address(0x21703d4));
    if (!human || !(seconds > 0.f && seconds <= .25f) || read<int>(native::address(0x2527c08)) > 0 ||
        read<unsigned char>(native::address(0x2527d14)) || read<unsigned char>(native::address(0x2527d15)) ||
        !(read<float>(human, 0x1124) > 0.f)) return clear();
    const auto owner = read<std::uint32_t>(human, 0x44);
    if (native::human_for_owner(owner) != human) return clear();
    const auto vehicle = read<std::uint32_t>(human, 0xd74);
    if (owner != driver.owner || (vehicle && vehicle != driver.release.vehicle)) clear();
    if (driver.phase == Phase::requested) {
        driver.requested_age += seconds;
        if (driver.requested_age > .5f) clear();
        return;
    }
    const auto car_id = vehicle ? vehicle : driver.release.vehicle;
    const auto car = automobile(car_id);
    const auto body = car ? read<Object>(car, 0x554) : nullptr;
    if (!body || !read<Object>(body, 8)) return clear();

    const Vec position = read<Vec>(human, 0x14);
    const Vec offset = native::subtract(position, read<Vec>(body, 0x110));
    const Vec side = read<Vec>(body, 0xe0);
    const float lateral = dot(offset, side);
    if (!native::finite(offset) || !std::isfinite(lateral) ||
        dot(offset, offset) > (driver.release.authored ? 1600.f : 100.f)) return clear();
    const auto mode = read<unsigned char>(human, 0x595);
    const auto rider = interaction(human, owner, car_id);
    const bool exiting = voluntary_exit(rider);
    if (!exiting && vehicle && !mode && read<std::uint32_t>(car, 0x8abc) == owner &&
        (!rider || read<int>(rider, 4) == 3)) {
        const auto radius = native::subtract(position, native::center_of_mass(body));
        const auto velocity = native::add(native::linear_velocity(body), native::cross(native::angular_velocity(body), radius));
        if (!native::finite(velocity)) return clear();
        if (driver.phase != Phase::driving) clear();
        driver.phase = Phase::driving;
        driver.owner = owner;
        driver.release.vehicle = vehicle;
        driver.release.velocity = velocity;
        driver.elapsed = 0.f;
        return;
    }
    if (driver.phase == Phase::driving) {
        if (!exiting) {
            // The seat stays occupied while SR2 prepares some multi-stage exits.
            if (!vehicle || !rider || read<int>(rider, 4) != 2 || read<int>(rider, 8) == 0x1c ||
                (driver.elapsed += seconds) > 1.f) clear();
            return;
        }
        const auto& v = driver.release.velocity;
        if (std::hypot(v[0], v[2]) < 3.f) return clear();
        driver.phase = Phase::exiting;
        driver.elapsed = 0.f;
        driver.measured_bounds = body_local_bounds(body, driver.lower, driver.upper);
        try { begin_pose({owner, human},body); } catch (...) { driver.chest = -1; driver.release.authored=false; }
    }
    if (driver.phase != Phase::exiting) return;
    driver.elapsed += seconds;
    if (driver.elapsed > 2.f || (vehicle && rider && !exiting) || mode > 1) return clear();
    if (driver.release.authored) {
        const bool first_frame = driver.sampled_at < 0.f;
        if (!sample_clip(body,seconds)) return clear();
        const auto torso = player_contact::mix(driver.release.pivot, bone_position(driver.current, driver.chest), .5f);
        if (first_frame)
            bailout_camera::begin(owner, car_id, torso, player_contact::length(native::linear_velocity(body)));
        else
            bailout_camera::track(owner, torso);
        // The stock ground exit can leave the entity several metres behind
        // the moving car. Keep SR2's own camera and future ragdoll origin on
        // the rendered player while retaining its native door/seat transaction.
        if (!mode && read<std::uint32_t>(car,0x8abc)!=owner &&
            native::sample_skeleton({owner,human},driver.rig,driver.scratch)) {
            const auto delta=native::subtract(driver.release.pivot,bone_position(driver.scratch,driver.rig.hips));
            const float distance2=dot(delta,delta);
            if (distance2>.0001f && distance2<100.f)
                native::place_exiting_player({owner,human},native::add(position,delta));
        }
        if (driver.elapsed < driver.clip.marker() || !outside_door(body) ||
            read<std::uint32_t>(car,0x8abc)==owner) return;
    } else if (!mode) {
        if (read<std::uint32_t>(car, 0x8abc) == owner) return;
        if (driver.chest >= 0) {
            sample_pose({owner, human}, body);
            if (!outside_door(body)) return;
        } else if (vehicle || exiting) {
            return;
        }
    }
    if (mode != 1 && !native::request_native_ragdoll(human, 2600)) {
        if (!vehicle) clear();
        return;
    }
    if (!driver.release.authored && driver.elapsed - driver.sampled_at <= .10f)
        driver.release.velocity = native::add(driver.release.velocity, driver.exit_velocity);
    driver.phase = Phase::requested;
}

std::optional<Departure> pending(const native::Ragdoll& doll, const pose::Rig& rig) noexcept {
    if (driver.phase != Phase::requested || doll.owner != driver.owner || !native::local_player(doll)) return {};
    auto result = driver.release;
    // SR2 blends the player's scale during some dives. These are world-space
    // animation samples, so compare bone identity and hierarchy across that blend.
    if (driver.elapsed + driver.requested_age - driver.sampled_at <= .10f &&
        driver.rig.names == rig.names && driver.rig.native_parents == rig.native_parents) {
        result.pose = driver.current;
        result.previous_pose = driver.previous;
        result.pose_interval = driver.pose_interval;
    } else result.authored=false;
    return result;
}
} // namespace sr2::player_bailout
