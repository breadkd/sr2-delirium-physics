#include "delirium_world.hpp"
#include "rig.hpp"
#include "../host/player_contact.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace {
using sr2::engine::World;
using sr2::pose::Rig;
using namespace sr2::player_contact;
using Hands = std::array<Vec, 2>;
constexpr double step_seconds = 1. / 60.;
constexpr int road = 521;

void require(bool ok, const char* why) {
    if (!ok)
        throw std::runtime_error(why);
}

void step(World& world) {
    std::string error;
    unsigned steps{};
    if (!world.advance(step_seconds, error, &steps))
        throw std::runtime_error(error);
    require(steps == 1, "Door fixture lost a fixed solver step");
}

Vec rotated(Vec v, float a) {
    const float c = std::cos(a), s = std::sin(a);
    return {c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]};
}

struct Car {
    Vec center;
    float yaw{}, speed{}, spin{}, hinge{}, half_width = .91f, half_length = 2.27f, half_height = .56f;

    Vec handle() const {
        // The independent 0.72 m hinge arm swings outwards on the near side.
        const Vec hinge_axis{-.91f, -.61f, .39f};
        const Vec offset = rotated({-.09f, .72f, 0}, hinge);
        return add(center, rotated(add(hinge_axis, offset), yaw));
    }

    void advance() {
        yaw += spin / 60.f;
        center = add(center, mul(rotated({0, 1, 0}, yaw), speed / 60.f));
    }
};

void submit(World& world, const std::array<Car, 2>& cars, int count) {
    std::array<float, 26> boxes{};
    std::array<float, 6> spins{};
    for (int i = 0; i < count; ++i) {
        const Car& car = cars[i];
        auto* box = boxes.data() + 13 * i;
        std::copy(car.center.begin(), car.center.end(), box);
        box[5] = std::sin(car.yaw * .5f);
        box[6] = std::cos(car.yaw * .5f);
        box[7] = car.half_width;
        box[8] = car.half_length;
        box[9] = car.half_height;
        const Vec velocity = mul(rotated({0, 1, 0}, car.yaw), car.speed);
        std::copy(velocity.begin(), velocity.end(), box + 10);
        spins[i * 3 + 2] = car.spin;
    }
    require(nm_world_set_boxes(world.scene(), boxes.data(), count) == 0 &&
                nm_world_set_box_spins(world.scene(), spins.data(), count) == 0,
            "Cannot submit door fixture chassis");
}

void stand(World& world, const Rig& rig, unsigned id, Vec hip,
           sr2::engine::Reaction reaction = sr2::engine::Reaction::balance) {
    // An unrotated SR2 actor faces +Y. Turn him towards the near side of the car.
    constexpr float yaw = -1.57079632679f;
    const float z = std::sin(.5f * yaw), w = std::cos(.5f * yaw);
    auto frames = rig.bind_frames;
    const auto* pelvis = rig.bind_frames.data() + 7 * rig.hips;
    for (std::size_t i = 0; i < frames.size(); i += 7) {
        const auto* b = rig.bind_frames.data() + i;
        const Vec p = add(hip, rotated({b[0] - pelvis[0], b[1] - pelvis[1], b[2] - pelvis[2]}, yaw));
        std::copy(p.begin(), p.end(), frames.data() + i);
        frames[i + 3] = w * b[3] - z * b[4];
        frames[i + 4] = w * b[4] + z * b[3];
        frames[i + 5] = w * b[5] + z * b[6];
        frames[i + 6] = w * b[6] - z * b[5];
    }
    const sr2::engine::SkeletonView skeleton{rig.parents, rig.parts, rig.bind_frames};
    std::string error;
    if (!world.start(id, skeleton, frames, {}, 0, reaction, error))
        throw std::runtime_error(error);
}

Vec part(NmAgent* actor, int index) {
    Vec p{};
    require(nm_agent_get_part_transform(actor, index, p.data(), nullptr) == 0 && finite(p),
            "Invalid physical hand or pelvis");
    return p;
}

Hands rendered_palms(const World& world, unsigned id, const Rig& rig) {
    std::vector<float> local(rig.parents.size() * 4 + 3), frames(rig.parents.size() * 7);
    std::string error;
    const int hip = world.pose(id, local, error);
    require(hip >= 0 &&
                sr2::pose::world_frames(rig, local.data(), local.size(), hip, frames.data(), frames.size()),
            "Cannot reconstruct the door fixture's SR2 skeleton");
    for (std::size_t i = 0; i < frames.size(); i += 7)
        sr2::pose::change_frame_basis(frames.data() + i, frames.data() + i);
    Hands result{};
    for (int j = 0; j < 2; ++j) {
        const auto palm = sr2::pose::palm_center(rig, frames, j == 0);
        require(palm.has_value() && finite(*palm), "Cannot measure SR2 door-grip palm");
        result[j] = *palm;
    }
    return result;
}

Vec hand_point(NmAgent* actor, int side, Vec value, bool to_world) {
    Vec centre{};
    std::array<float, 4> rot{};
    require(nm_agent_get_part_transform(actor, side == 0 ? 16 : 20, centre.data(), rot.data()) == 0,
            "Cannot transform a fitted palm marker");
    return to_world ? add(centre, turn(basis(rot.data()), value))
                    : unturn(basis(rot.data()), sub(value, centre));
}

Hands calibrate(World& world, unsigned id, const Rig& rig) {
    const Hands palms = rendered_palms(world, id, rig);
    auto* actor = world.actor(id);
    require(nm_agent_car_door_palms(actor, palms[0].data(), palms[1].data()) == 0,
            "Cannot register the two actual SR2 palm centres on the door");
    return {hand_point(actor, 0, palms[0], false), hand_point(actor, 1, palms[1], false)};
}

struct Errors {
    std::array<float, 2> physical{}, skin{}, handle_sum{};
    std::array<std::vector<float>, 2> skin_samples;
    unsigned samples{};
    void observe(const World& world, unsigned id, const Rig& rig, const Car& car, const Hands& offsets,
                 const Hands& measured) {
        const Hands palms = rendered_palms(world, id, rig);
        Hands car_pins{};
        require(nm_agent_car_door_pins(world.actor(id), world.scene(), car_pins[0].data(),
                                       car_pins[1].data()) == 1,
                "An acquired grip has no car-side pins");
        for (int j = 0; j < 2; ++j) {
            const Vec pin = add(car.handle(), rotated(offsets[j], car.yaw));
            require(length(sub(pin, car_pins[j])) < .025f,
                    "The reported pin differs from its own chassis and hinge trajectory");
            physical[j] =
                std::max(physical[j], length(sub(hand_point(world.actor(id), j, measured[j], true), pin)));
            skin[j] = std::max(skin[j], length(sub(palms[j], pin)));
            skin_samples[j].push_back(length(sub(palms[j], pin)));
            handle_sum[j] += length(sub(palms[j], car.handle()));
        }
        ++samples;
    }
    float p90(int hand) const {
        auto values = skin_samples[hand];
        require(!values.empty(), "No door grip samples");
        auto position = values.begin() + (values.size() - 1) * 9 / 10;
        std::nth_element(values.begin(), position, values.end());
        return *position;
    }
};

int active(NmAgent* a) {
    return nm_agent_car_door_state(a, nullptr, nullptr, nullptr);
}

void check_displaced_hands(World& world, const Rig& rig) {
    constexpr unsigned id = 868;
    std::array<Car, 2> cars{{{{1.4f, 0, .74f}}, {{10, 0, 2}}}};
    submit(world, cars, 1);
    stand(world, rig, id, {0, 0, .97f});
    auto* a = world.actor(id);
    auto acquire = [&] {
        require(nm_agent_task_car_door(a, world.scene(), 0, cars[0].handle().data()) == 0 &&
                    nm_agent_car_door_pins(a, world.scene(), nullptr, nullptr) == 0,
                "A new grip reused an earlier pair of car-side pins");
        for (int i = 0; i < 48; ++i)
            step(world);
    };
    acquire();
    Hands pins{};
    require(nm_agent_car_door_pins(a, world.scene(), pins[0].data(), pins[1].data()) == 1,
            "Cannot sample the acquired physical attachment");
    std::array<float, 21 * 7> frames{};
    require(nm_agent_get_part_transforms(a, frames.data(), 21) == 21,
            "Cannot sample the original fitted pose");
    // Reapply the same externally obstructed physical pose immediately before
    // each solve. This tests the loss window independently of a particular crash.
    auto obstruct = [&](float left, float right) {
        std::array<float, 21 * 13> states{};
        for (int k = 0; k < 21; ++k)
            std::copy_n(frames.data() + 7 * k, 7, states.data() + 13 * k);
        for (int hand = 0; hand < 2; ++hand) {
            float* p = states.data() + 13 * (hand == 0 ? 16 : 20);
            const Vec at = add(pins[hand], {0, 0, hand == 0 ? left : right});
            std::copy(at.begin(), at.end(), p);
        }
        require(nm_agent_set_part_states(a, states.data(), 21) == 0,
                "Cannot apply the fitted obstruction pose");
        step(world);
    };

    obstruct(.55f, .55f);
    obstruct(0, 0);
    require(active(a) == 1, "A one-tick physical obstruction broke the grip");
    for (int i = 0; i < 9; ++i)
        obstruct(.62f, 0);
    require(active(a) == 1, "One remaining supporting hand failed to keep the grip");
    for (int i = 0; i < 5; ++i) {
        obstruct(.58f, .58f);
        require(active(a) == 1, "Grip released before the loss window");
    }
    obstruct(.58f, .58f);
    require(active(a) == 0 && nm_agent_car_door_pins(a, world.scene(), nullptr, nullptr) == 0,
            "A wholly dislodged character kept pulling against a lost handle");
    for (int i = 0; i < 12; ++i)
        step(world);
    require(active(a) == 0 &&
                nm_agent_car_door_target(a, world.scene(), 0, cars[0].handle().data()) == NM_E_STATE,
            "A released grip reattached when the character came near again");
    require(world.stop(id), "Cannot remove the dislodged character");

    stand(world, rig, id, {0, 0, .97f});
    a = world.actor(id);
    acquire();
    require(nm_agent_car_door_pins(a, world.scene(), pins[0].data(), pins[1].data()) == 1 &&
                nm_agent_get_part_transforms(a, frames.data(), 21) == 21,
            "Cannot sample the second grip");
    obstruct(.95f, .95f);
    require(active(a) == 0 && world.stop(id), "An extreme separation did not release before the next solve");
}

void check_other_contacts(World& world, const Rig& rig) {
    constexpr unsigned id = 867;
    std::array<Car, 2> cars{{{{1.4f, 0, .74f}}, {{10, 0, 2}}}};
    submit(world, cars, 1);
    stand(world, rig, id, {0, 0, .97f});
    auto* actor = world.actor(id);
    const Vec tag = cars[0].handle();
    require(nm_agent_task_car_door(actor, world.scene(), 0, tag.data()) == 0,
            "Cannot acquire stationary door");
    for (int i = 0; i < 60; ++i)
        step(world);
    const Vec hand = part(actor, 16);
    cars[1].half_width = cars[1].half_length = cars[1].half_height = .04f;
    bool touched = false;
    for (int i = 0; i < 24; ++i) {
        // A second, separate box passes through just the left-hand grip.
        cars[1].center = add(hand, {-.16f + .011f * i, 0, 0});
        submit(world, cars, 2);
        step(world);
        touched |= nm_agent_get_part_contact(actor, 16) > 0;
    }
    require(touched && active(actor) == 1, "Holding the door suppressed the hand's other vehicle contact");
    std::string error;
    require(world.react(id, sr2::engine::Reaction::dead, error) && active(actor) == 0 && world.stop(id),
            "Death retained a held door or its constraint");

    // Direct armHang from the original room keeps its own half-metre reach time
    // and its wider hand spacing. SR2 car-door registration is opt-in.
    submit(world, cars, 1);
    stand(world, rig, id, {0, 0, .97f});
    actor = world.actor(id);
    char message[160]{};
    std::snprintf(message, sizeof(message),
                  "armHang start=true constraintPosition=%.4f,%.4f,%.4f instanceIndex=0", tag[0], tag[1],
                  tag[2]);
    require(nm_msg_send_text(actor, world.scene(), message) >= 0, "Cannot run the original room armHang");
    for (int i = 0; i < 60; ++i)
        step(world);
    const float span = length(sub(part(actor, 16), part(actor, 20)));
    require(span > .26f && span < .34f && active(actor) == 0 && world.stop(id),
            "Standalone armHang lost its original two-hand spacing");
}
} // namespace

void verify_car_doors(World& world, const Rig& rig) {
    constexpr std::array<unsigned, 2> ids{865, 866};
    constexpr float floor[]{-90, -90, 0, 90, -90, 0, 90, 90, 0, -90, 90, 0};
    constexpr std::uint32_t triangles[]{0, 1, 2, 2, 3, 0};
    require(nm_world_set_mesh(world.scene(), road, floor, 4, triangles, 2, nullptr) == 0,
            "Cannot set door-test road");
    std::array<Car, 2> cars{{{{1.40f, 0, .74f}}, {{9.40f, -2, .74f}}}};
    submit(world, cars, 2);
    for (int k = 0; k < 2; ++k) {
        stand(world, rig, ids[k], {cars[k].center[0] - 1.4f, cars[k].center[1], .97f});
        auto* actor = world.actor(ids[k]);
        require(active(actor) == 0 &&
                    nm_agent_task_car_door(actor, world.scene(), k, cars[k].handle().data()) == 0 &&
                    nm_agent_car_door_target(actor, world.scene(), k, cars[k].handle().data()) == 0,
                "Cannot start an actual two-hand door grip");
    }
    for (int i = 0; i < 48; ++i)
        step(world);
    std::array<Hands, 2> offsets{};
    std::array<Vec, 2> pelvis{};
    for (int k = 0; k < 2; ++k) {
        auto* actor = world.actor(ids[k]);
        int box = -1;
        float elapsed = -1, moving = -1;
        require(nm_agent_car_door_state(actor, &box, &elapsed, &moving) == 1 && box == k &&
                    std::abs(elapsed - .8f) < .02f && moving == 0.f,
                "A parked door advanced the moving grip clock");
        require(nm_agent_car_door_target(actor, world.scene(), 1 - k, cars[1 - k].handle().data()) ==
                    NM_E_STATE,
                "A different chassis retargeted the held door");
        for (int j = 0; j < 2; ++j)
            offsets[k][j] = rotated(sub(part(actor, j == 0 ? 16 : 20), cars[k].handle()), -cars[k].yaw);
        const float width = length(sub(offsets[k][0], offsets[k][1]));
        require(width > .14f && width < .18f && length(mul(add(offsets[k][0], offsets[k][1]), .5f)) < .025f,
                "The two hands failed to acquire separate points about the actual handle");
        pelvis[k] = part(actor, 0);
    }

    std::array<Errors, 2> errors{};
    // A real SR2 SUV has a 1.26 m half-width about its chassis. Its stationary
    // handle is about 1.03 m from the origin. The hand contacts the inset door,
    // while the torso and other parts still meet the surrounding collision box.
    cars[1].half_width = 1.26f;
    for (int i = 1; i <= 156; ++i) {
        const float t = i / 60.f;
        cars[0].speed = std::min(6.f, 5.f * t);
        cars[0].spin = .24f;
        cars[0].hinge = 1.10f * std::sin(std::min(t * 1.2f, 1.5707963f));
        cars[1].speed = std::min(3.5f, 3.f * t);
        cars[1].spin = -.17f;
        for (auto& car : cars)
            car.advance();
        submit(world, cars, 2);
        // The second vehicle has an unchanged chassis-local handle, so the
        // original armHang should follow it without any host retarget calls.
        require(nm_agent_car_door_target(world.actor(ids[0]), world.scene(), 0, cars[0].handle().data()) == 0,
                "Lost the genuine animated handle while the door swung open");
        const std::array<Hands, 2> measured{calibrate(world, ids[0], rig), calibrate(world, ids[1], rig)};
        step(world);
        for (int k = 0; k < 2; ++k) {
            require(active(world.actor(ids[k])) == 1, "A moving car lost its held character early");
            errors[k].observe(world, ids[k], rig, cars[k], offsets[k], measured[k]);
        }
    }
    for (int k = 0; k < 2; ++k) {
        float elapsed = 0, moving = 0;
        require(nm_agent_car_door_state(world.actor(ids[k]), nullptr, &elapsed, &moving) == 1 &&
                    elapsed > 3.38f && elapsed < 3.42f && moving > 2.39f && moving < 2.55f,
                "Animating the handle restarted its genuine grip timers");
        const float travel = length(sub(part(world.actor(ids[k]), 0), pelvis[k]));
        std::printf(
            "Door %d, pelvis travel %.2f m, max physical L/R %.3f/%.3f m, rendered palms max %.3f/%.3f "
            "and p90 %.3f/%.3f m, mean palm distance to handle centre %.3f/%.3f m.\n",
            k, travel, errors[k].physical[0], errors[k].physical[1], errors[k].skin[0], errors[k].skin[1],
            errors[k].p90(0), errors[k].p90(1), errors[k].handle_sum[0] / errors[k].samples,
            errors[k].handle_sum[1] / errors[k].samples);
        require(travel > 3.f, "The car moved without dragging its character");
    }

    auto* first = world.actor(ids[0]);
    auto* second = world.actor(ids[1]);
    require(nm_agent_car_door_release(first, world.scene()) == 0 && active(first) == 0 &&
                nm_agent_car_door_release(first, world.scene()) == 0 && active(second) == 1,
            "Releasing one door affected another grip or repeated the release");
    float after_release = 0;
    Errors stopped;
    for (int i = 0; i < 250 && active(second); ++i) {
        cars[1].speed = std::max(0.f, cars[1].speed - 5.f / 60.f);
        if (cars[1].speed == 0.f)
            cars[1].spin = 0.f;
        for (auto& car : cars)
            car.advance();
        submit(world, cars, 2);
        const Hands measured = calibrate(world, ids[1], rig);
        step(world);
        if (cars[1].speed == 0.f && active(second))
            stopped.observe(world, ids[1], rig, cars[1], offsets[1], measured);
        after_release += 1.f / 60.f;
    }
    require(active(second) == 0 && after_release > 3.4f && after_release < 3.7f,
            "The second grip failed to release six seconds after its own car pulled away");
    require(stopped.samples > 100, "Not enough samples of the SUV grip after it stopped");
    std::printf("Stopped recessed door, palm-to-pin p90 L/R %.3f/%.3f m, mean to handle %.3f/%.3f m.\n",
                stopped.p90(0), stopped.p90(1), stopped.handle_sum[0] / stopped.samples,
                stopped.handle_sum[1] / stopped.samples);
    for (const Errors* report : std::array<const Errors*, 3>{&errors[0], &errors[1], &stopped}) {
        for (int hand = 0; hand < 2; ++hand) {
            require(report->p90(hand) < .10f && report->handle_sum[hand] / report->samples < .14f &&
                        report->physical[hand] < .23f && report->skin[hand] < .23f,
                    "A physical hand or its rendered SR2 palm failed to hold the moving or stopped door");
        }
    }
    for (int j = 0; j < 2; ++j)
        require(length(sub(part(first, j == 0 ? 16 : 20), cars[0].handle())) > 2.f,
                "A released physical hand remained pinned to the departing car");

    require(nm_agent_car_door_target(first, world.scene(), 0, cars[0].handle().data()) == NM_E_STATE &&
                world.stop(ids[0]) && world.stop(ids[1]),
            "An expired grip accepted a new handle position");

    // The SR2 entry attempt may already be moving when NM takes ownership.
    cars = {{{{1.40f, 0, .74f}}, {{9.40f, -2, .74f}}}};
    cars[0].speed = 2.f;
    cars[1].speed = 1.5f;
    cars[1].half_width = 1.26f;
    submit(world, cars, 2);
    for (int k = 0; k < 2; ++k) {
        stand(world, rig, ids[k], {cars[k].center[0] - 1.4f, cars[k].center[1], .97f},
              k == 0 ? sr2::engine::Reaction::balance : sr2::engine::Reaction::catch_fall);
        require(nm_agent_task_car_door(world.actor(ids[k]), world.scene(), k, cars[k].handle().data()) == 0,
                "Cannot admit a character on a car that is already moving");
    }
    for (int i = 0; i < 40; ++i) {
        for (auto& car : cars) {
            car.speed = std::min(8.f, car.speed + 10.f / 60.f);
            car.advance();
        }
        submit(world, cars, 2);
        for (unsigned id : ids)
            calibrate(world, id, rig);
        step(world);
        if (i == 17) {
            for (unsigned id : ids) {
                Hands pins{};
                const auto palms = rendered_palms(world, id, rig);
                require(nm_agent_car_door_pins(world.actor(id), world.scene(), pins[0].data(), pins[1].data()) == 1,
                        "Pullaway grab lost its two pins");
                const float left = length(sub(palms[0], pins[0])), right = length(sub(palms[1], pins[1]));
                std::printf("Pullaway grip after 0.30 s, left/right palm-to-pin %.3f/%.3f m.\n", left, right);
                require(left < .23f && right < .23f,
                        "Both hands must reach the moving door during the initial pullaway");
            }
        }
    }
    first = world.actor(ids[0]);
    second = world.actor(ids[1]);
    for (auto* actor : {first, second}) {
        float elapsed = 0, moving = 0;
        require(nm_agent_car_door_state(actor, nullptr, &elapsed, &moving) == 1 && moving > .64f &&
                    std::abs(elapsed - moving) < .001f && nm_agent_is_balancing(actor) == 0,
                "Grip on an already-moving car re-entered standing balance after 0.1 s");
    }
    cars[0].speed = 13.f;
    submit(world, cars, 1);
    step(world);
    require(active(first) == 0 && active(second) == 0,
            "Grip survived a high-speed release or vanished chassis");
    require(world.stop(ids[0]) && world.stop(ids[1]), "Cannot remove door fixture actors");
    check_other_contacts(world, rig);
    check_displaced_hands(world, rig);
    require(nm_world_set_boxes(world.scene(), nullptr, 0) == 0 &&
                nm_world_set_mesh(world.scene(), road, nullptr, 0, nullptr, 0, nullptr) == 0,
            "Cannot remove car door fixture");
}
