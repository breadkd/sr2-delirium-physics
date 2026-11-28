#include "delirium_world.hpp"
#include "rig.hpp"
#include "vehicle_exit.hpp"
#include "rig_math.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>

namespace {
using sr2::engine::Reaction;
using sr2::engine::World;
using sr2::pose::Rig;
using Vec = std::array<float, 3>;
enum class Posture { standing, airborne, prone };
enum class Pass { front, tyre, glancing, lateral_miss, receding, parked };

void require(bool okay, const char* message) {
    if (!okay) throw std::runtime_error(message);
}

struct Response {
    float forward_speed{}, forward_travel{};
    float peak_speed{}, backward_speed{}, lift{};
    unsigned reactions{};
};

void verify_wall_press(World& world, const Rig& rig, float speed, bool brace = false) {
    constexpr unsigned owner = 831;
    constexpr int road = 520;
    constexpr std::array<float,12> plane{-12,-12,0, 12,-12,0, 12,12,0, -12,12,0};
    constexpr std::array<std::uint32_t,6> winding{0,1,2, 2,3,0};
    constexpr std::array<float,10> wall{0,.15f,1.55f, 0,0,0,1, 4,.15f,1.55f};
    const Vec wall_point{0,0,1}, wall_normal{0,-1,0};
    const std::array<float, 6> hood{.24f,-.49f,1.12f, -.24f,-.49f,1.12f};
    require(nm_world_set_mesh(world.scene(), road, plane.data(), 4, winding.data(), 2, nullptr) == 0 &&
            nm_world_set_walls(world.scene(), wall.data(), 1) == 0, "Cannot set wall pressure fixture");
    auto pose = rig.bind_frames;
    const Vec start{0,-.39f,.97f};
    const auto* hip = rig.bind_frames.data() + 7 * rig.hips;
    for (std::size_t i = 0; i < pose.size(); i += 7)
        for (int axis = 0; axis < 3; ++axis) pose[i + axis] += start[axis] - hip[axis];
    std::string error;
    if (!world.start(owner, {rig.parents, rig.parts, rig.bind_frames}, pose, {}, 0, Reaction::balance, error))
        throw std::runtime_error(error);
    auto* actor = world.actor(owner);
    auto advance = [&] { if (!world.advance(1. / 60, error)) throw std::runtime_error(error); };
    for (int tick = 0; tick < 45; ++tick) advance();
    float max_sideways = 0, highest = 0, speed_after_impact = 0;
    float left_gap = 0, right_gap = 0, sustained_height = 0;
    Vec pelvis{};
    bool pressing = false;
    constexpr float half_length = 2.60f;
    constexpr int kind = NM_HIT_CAR;
    const int last = brace ? 130 : 95;
    for (int tick = 0; tick < last; ++tick) {
        const float front = std::min(-.22f, -1.55f + tick * speed / 60.f);
        const std::array<float,13> car{0,front-half_length,.70f, 0,0,0,1, 1.05f,half_length,.64f,
                                       0,front < -.22f ? speed : 0.f,0};
        require(nm_world_set_boxes(world.scene(), car.data(), 1) == 0 &&
                nm_world_set_box_kinds(world.scene(), &kind, 1) == 0, "Cannot move wall-test chassis");
        if (front >= -.50f) {
            require(nm_agent_vehicle_press(actor, world.scene(), 0, wall_point.data(), wall_normal.data(), .9f,
                                           brace ? hood.data() : nullptr) == 0,
                    "Cannot load ragdoll between wall and chassis");
            pressing = true;
        }
        advance();
        Vec velocity{};
        require(nm_agent_get_part_transform(actor, 0, pelvis.data(), nullptr) == 0 &&
                nm_agent_get_part_velocity(actor, 0, velocity.data(), nullptr) == 0,
                "Cannot measure pinned torso");
        if (pressing) {
            require(pelvis[1] <= -.045f && pelvis[1] >= -.70f, "Pinned torso escaped the contact gap");
            max_sideways = std::max(max_sideways, std::abs(pelvis[0]));
            highest = std::max(highest, pelvis[2]);
        }
        if (tick >= 40)
            speed_after_impact = std::max(speed_after_impact, std::hypot(velocity[0], velocity[1], velocity[2]));
        if (brace && tick >= last - 20) {
            std::array<Vec,2> hands{};
            require(nm_agent_get_part_transform(actor, 16, hands[0].data(), nullptr) == 0 &&
                    nm_agent_get_part_transform(actor, 20, hands[1].data(), nullptr) == 0, "Cannot measure hood bracing");
            left_gap += std::hypot(hands[0][0]-hood[0], hands[0][1]-hood[1], hands[0][2]-hood[2]);
            right_gap += std::hypot(hands[1][0]-hood[3], hands[1][1]-hood[4], hands[1][2]-hood[5]);
            sustained_height += pelvis[2];
        }
    }
    const float pinned_side = pelvis[1];
    std::printf("Wall press %.0f m/s: pelvis %.3f m from wall, sideways %.3f m, highest %.3f m, settled speed %.3f m/s.\n",
                speed, -pinned_side, max_sideways, highest, speed_after_impact);
    require(pressing && -pinned_side < .34f && max_sideways < .45f && highest < 1.35f && speed_after_impact < 1.2f,
            "Vehicle pressure flung or failed to restrain the torso against the wall");
    if (brace) {
        std::printf("Upright hood brace: hip %.3f m, mean left and right hand gaps %.3f/%.3f m.\n",
                    sustained_height / 20, left_gap / 20, right_gap / 20);
        require(sustained_height / 20 > .72f && left_gap / 20 < .16f && right_gap / 20 < .16f,
                "The pin did not hold the standing character with both hands on the hood");
    }
    const Vec away{0,-3,0};
    require(nm_agent_vehicle_press(actor, world.scene(), -1, nullptr, nullptr, 0.f, nullptr) == 0 &&
            nm_world_set_boxes(world.scene(), nullptr, 0) == 0 && nm_agent_add_velocity(actor, away.data()) == 0,
            "Cannot release the pinning vehicle");
    for (int tick = 0; tick < 28; ++tick) advance();
    require(nm_agent_get_part_transform(actor, 0, pelvis.data(), nullptr) == 0 && pelvis[1] < pinned_side - .21f,
            "Ragdoll remained held after the car left");
    require(world.stop(owner) && nm_world_set_walls(world.scene(), nullptr, 0) == 0 &&
            nm_world_set_mesh(world.scene(), road, nullptr, 0, nullptr, 0, nullptr) == 0,
            "Cannot clear wall pressure fixture");
}

Response drive_past(World& world, const Rig& rig, Posture posture, Pass pass, int departure_box = -1,
                    float approach_speed = 10.f) {
    constexpr unsigned owner = 818;
    constexpr int road = 519;
    constexpr std::array<float,12> plane{-70,-70,0, 70,-70,0, 70,70,0, -70,70,0};
    constexpr std::array<std::uint32_t,6> winding{0,1,2, 2,3,0};
    require(nm_world_set_boxes(world.scene(), nullptr, 0) == 0, "Cannot clear test traffic");
    const bool airborne = posture == Posture::airborne;
    require(nm_world_set_mesh(world.scene(), road, airborne ? nullptr : plane.data(), airborne ? 0 : 4,
                              airborne ? nullptr : winding.data(), airborne ? 0 : 2, nullptr) == 0,
            "Cannot set vehicle-test road");
    auto pose = rig.bind_frames;
    const Vec start{0,0,airborne ? 2.1f : .97f};
    const auto* hip = rig.bind_frames.data() + 7 * rig.hips;
    for (std::size_t i = 0; i < pose.size(); i += 7)
        for (int axis = 0; axis < 3; ++axis) pose[i + axis] += start[axis] - hip[axis];
    const sr2::engine::SkeletonView skeleton{rig.parents, rig.parts, rig.bind_frames};
    const bool prone = posture == Posture::prone;
    const auto reaction = prone ? Reaction::dead : airborne ? Reaction::catch_fall : Reaction::balance;
    std::string error;
    if (!world.start(owner, skeleton, pose, {}, 0, reaction, error)) throw std::runtime_error(error);
    auto advance = [&] { if (!world.advance(1./60, error)) throw std::runtime_error(error); };
    for (int tick = 0; tick < (prone ? 600 : airborne ? 0 : 90); ++tick) advance();
    auto* actor = world.actor(owner);
    if (departure_box >= 0)
        require(nm_agent_set_departure_box(actor, departure_box) == 0, "Cannot set the departing driver's car");
    if (prone) require(nm_agent_is_resting(actor, world.scene()) == 1, "The vehicle must approach an already settled body");
    Vec origin{}, speed{};
    require(nm_agent_get_com(actor, origin.data(), speed.data()) == 0, "Cannot sample the initial pedestrian");

    // Chassis half-extents and 10 m/s were sampled from a native SR2 vehicle.
    // The small test box isolates a wheel-sized contact independently of a chassis.
    const bool tyre = pass == Pass::tyre;
    const Vec half = tyre ? Vec{.14f,.35f,.35f} : Vec{1.15f,2.86f,.58f};
    const float vehicle_speed = pass == Pass::receding ? -approach_speed : pass == Pass::parked ? 0.f : approach_speed;
    const float start_y = origin[1] - half[1] - .88f;
    float x = origin[0] + (pass == Pass::lateral_miss ? half[0] + 1.f : 0.f);
    if (pass == Pass::glancing) x += half[0] - .18f;
    if (tyre && !airborne) {
        std::array<float, 21*7> frames{};
        require(nm_agent_get_part_transforms(actor, frames.data(), 21) == 21, "Cannot locate pedestrian foot");
        x = frames[3*7];
    }
    const float z = (tyre ? .36f : .68f) + (airborne ? .9f : 0.f);
    constexpr int kind = NM_HIT_CAR;
    Response response{};
    for (int tick = 1; tick <= 80; ++tick) {
        const std::array<float,13> car{x, start_y + vehicle_speed * tick / 60.f, z, 0,0,0,1,
                                       half[0],half[1],half[2], 0,vehicle_speed,0};
        require(nm_world_set_boxes(world.scene(), car.data(), 1) == 0 &&
                nm_world_set_box_kinds(world.scene(), &kind, 1) == 0, "Cannot submit the kinematic vehicle");
        advance();
        Vec pos{};
        require(nm_agent_get_com(actor, pos.data(), speed.data()) == 0, "Cannot sample vehicle contact response");
        response.forward_speed = std::max(response.forward_speed, speed[1]);
        response.forward_travel = std::max(response.forward_travel, pos[1] - origin[1]);
        response.peak_speed = std::max(response.peak_speed, std::hypot(speed[0], speed[1], speed[2]));
        response.backward_speed = std::max(response.backward_speed, -speed[1]);
        response.lift = std::max(response.lift, pos[2] - origin[2]);
        if (!prone) {
            int index = -1;
            float damage = 0;
            const int event = nm_agent_car_hit(actor, world.scene(), 180, 5, 0, &damage, &index);
            require(event == 0 || (event == 1 && index == 0 && damage >= 1.f), "Invalid vehicle reaction");
            response.reactions += static_cast<unsigned>(event);
        }
    }
    require(world.stop(owner) && nm_world_set_boxes(world.scene(), nullptr, 0) == 0 &&
            nm_world_set_mesh(world.scene(), road, nullptr, 0, nullptr, 0, nullptr) == 0,
            "Cannot clear vehicle contact fixture");
    return response;
}
} // namespace

void verify_vehicle_contacts(sr2::engine::World& world, const sr2::pose::Rig& rig) {
    for (auto posture : {Posture::standing, Posture::airborne, Posture::prone}) {
        const auto front = drive_past(world, rig, posture, Pass::front);
        const auto tyre = drive_past(world, rig, posture, Pass::tyre);
        const unsigned expected = posture == Posture::prone ? 0 : 1;
        require(front.forward_speed > 4.f && tyre.forward_speed > 1.f &&
                front.forward_travel > 1.f && tyre.forward_travel > .5f &&
                front.reactions == expected && tyre.reactions == expected,
                "The kinematic vehicle failed to displace the pedestrian and deliver the appropriate reaction");
        for (auto pass : {Pass::lateral_miss, Pass::receding, Pass::parked}) {
            const auto miss = drive_past(world, rig, posture, pass);
            require(miss.reactions == 0 && miss.forward_speed < .35f && miss.forward_travel < .12f,
                    "A passing, departing or parked vehicle pushed a separated pedestrian");
        }
        const auto label = posture == Posture::prone ? "settled" : posture == Posture::airborne ? "airborne" : "standing";
        std::printf("10 m/s vehicle, %s pedestrian: chassis %.3f m/s, wheel-sized fixture %.3f m/s, clear passes 0 hits.\n",
                    label, front.forward_speed, tyre.forward_speed);
    }
    for (const float speed : {30.f, 42.f}) {
        for (auto posture : {Posture::standing, Posture::airborne, Posture::prone}) {
            const auto front = drive_past(world, rig, posture, Pass::front, -1, speed);
            const auto label = posture == Posture::prone ? "settled" : posture == Posture::airborne ? "airborne" : "standing";
            std::printf("%.0f m/s vehicle, %s pedestrian: forward %.2f, peak %.2f, backward %.2f m/s, lift %.2f m, %u reactions.\n",
                        speed, label, front.forward_speed, front.peak_speed, front.backward_speed, front.lift, front.reactions);
            require(front.forward_speed > 8.f && front.forward_travel > 1.f && front.peak_speed < 21.f &&
                    front.backward_speed < 2.f && front.lift < 1.5f &&
                    front.reactions == (posture == Posture::prone ? 0u : 1u),
                    "A fast car missed a pedestrian or imparted excessive motion");
        }
        const auto miss = drive_past(world, rig, Posture::standing, Pass::lateral_miss, -1, speed);
        require(miss.reactions == 0 && miss.forward_speed < .35f && miss.forward_travel < .12f,
                "A fast car hit a pedestrian outside its path");
    }
    const auto clip = drive_past(world, rig, Posture::standing, Pass::glancing, -1, 42.f);
    std::printf("42 m/s glancing car: %.2f m/s peak, %.2f m lift, %u reactions.\n",
                clip.peak_speed, clip.lift, clip.reactions);
    require(clip.peak_speed > 1.f && clip.peak_speed < 21.f && clip.lift < 1.5f && clip.reactions == 1,
            "A glancing fast vehicle missed or launched the pedestrian");
    verify_wall_press(world, rig, 8.f);
    verify_wall_press(world, rig, 32.f);
    verify_wall_press(world, rig, 12.f, true);
}

void verify_bailout_contacts(sr2::engine::World& world, const sr2::pose::Rig& rig) {
    const auto departing = drive_past(world, rig, Posture::airborne, Pass::front, 0);
    const auto other = drive_past(world, rig, Posture::airborne, Pass::front, 1);
    require(departing.reactions == 0 && departing.forward_speed > 4.f && other.reactions == 1,
            "Leaving a car must preserve physical contact and reactions from other cars");
}

void verify_vehicle_animation(std::filesystem::path gta, const sr2::pose::Rig& rig) {
    using namespace sr2::pose;
    using namespace sr2::pose::detail;
    if (std::filesystem::is_directory(gta)) gta /= L"GTAIV.exe";
    const auto path = gta.u8string();
    std::unique_ptr<NmVehicleExits, decltype(&nm_vehicle_exits_destroy)> clips(
        nm_vehicle_exits_open(reinterpret_cast<const char*>(path.c_str())), nm_vehicle_exits_destroy);
    require(bool(clips), "Could not open the installed GTA IV car exits");
    for (int v = 0; v < 8; ++v) {
        ExitJoints first, last;
        float marker{};
        require(nm_vehicle_exit_sample(clips.get(), v, 0, first.front().data(), 25, &marker) == 25 &&
                marker > 0 && nm_vehicle_exit_sample(clips.get(), v, marker, last.front().data(), 25, nullptr) == 25,
                "Could not sample this vehicle's original exit marker");
        require(std::abs(last[0][0] - first[0][0]) > .25f, "The moving door clip lost its root trajectory");
    }
    const ExitFrame identity{0,0,0, 0,0,0,1};
    for (bool passenger_side : {false, true}) {
        VehicleExit retarget;
        require(retarget.begin(clips.get(), rig, rig.bind_frames, identity, passenger_side), "Invalid SR2 door rig");
        auto frames=rig.bind_frames, turned=frames;
        require(retarget.sample(rig,identity,0,frames), "Could not sample initial door pose");
        for (std::size_t i=0;i<frames.size();++i)
            require(std::abs(frames[i]-rig.bind_frames[i])<1.e-4f, "Door animation snapped on its first frame");
        const ExitFrame corner{17,-21,4, 0,0,.70710678f,.70710678f};
        for (float t : {retarget.marker()*.5f,retarget.marker(),retarget.marker()+.1f}) {
            require(retarget.sample(rig,identity,t,frames) && retarget.sample(rig,corner,t,turned),
                    "Cannot play the exit through the handoff");
            for (std::size_t i=0;i<rig.names.size();++i) {
                const auto f=frames.data()+7*i;
                const auto expected=read3(corner.data())+rotate(read4(corner.data()+3),read3(f));
                require(length(expected-read3(turned.data()+7*i))<.0001f,"The character slipped off a turning chassis");
                const int parent=rig.parents[i];
                if (parent<0) continue;
                const float actual=length(read3(f)-read3(frames.data()+7*parent));
                const float rest=length(read3(rig.bind_frames.data()+7*i)-read3(rig.bind_frames.data()+7*parent));
                require(std::abs(actual-rest)<.0002f,"The retarget stretched an SR2 limb");
            }
        }
    }
    std::puts("GTA IV driver/passenger exit markers, seated handoff, SR2 limb lengths and turning vehicles passed.");
}
