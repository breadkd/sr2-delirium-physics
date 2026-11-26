#include "delirium_world.hpp"
#include "rig.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <stdexcept>

namespace {
using sr2::engine::Reaction;
using sr2::engine::World;
using sr2::pose::Rig;
using Vec = std::array<float, 3>;
enum class Posture { standing, airborne, prone };
enum class Pass { front, tyre, lateral_miss, receding, parked };

void require(bool okay, const char* message) {
    if (!okay) throw std::runtime_error(message);
}

struct Response {
    float forward_speed{}, forward_travel{};
    unsigned reactions{};
};

Response drive_past(World& world, const Rig& rig, Posture posture, Pass pass) {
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
    if (prone) require(nm_agent_is_resting(actor, world.scene()) == 1, "The vehicle must approach an already settled body");
    Vec origin{}, speed{};
    require(nm_agent_get_com(actor, origin.data(), speed.data()) == 0, "Cannot sample the initial pedestrian");

    // Chassis half-extents and 10 m/s were sampled from a native SR2 vehicle.
    // The small test box isolates a wheel-sized contact independently of a chassis.
    const bool tyre = pass == Pass::tyre;
    const Vec half = tyre ? Vec{.14f,.35f,.35f} : Vec{1.15f,2.86f,.58f};
    const float vehicle_speed = pass == Pass::receding ? -10.f : pass == Pass::parked ? 0.f : 10.f;
    const float start_y = origin[1] - half[1] - .88f;
    float x = origin[0] + (pass == Pass::lateral_miss ? half[0] + 1.f : 0.f);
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
}
