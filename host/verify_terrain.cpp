// Exercise the production sampler with a deterministic SR2-coordinate ray
// source. Including the implementation keeps its native-only internals private.
#include "world_collision.cpp"

#include <filesystem>
#include <stdexcept>
#include <string>

void sr2::host_log(const char *line) noexcept {
    std::puts(line);
}

namespace {
using namespace sr2;
constexpr float road = -3.999f;
constexpr float lower_deck = -7.5f;
constexpr float low_cover = -3.53f;

void require(bool condition, const char *message) {
    if (!condition)
        throw std::runtime_error(message);
}

std::optional<Hit> street(Vec from, Vec to) {
    if (to[1] >= from[1])
        return {};
    for (float height : {low_cover, road, lower_deck}) {
        const float along = (height - from[1]) / (to[1] - from[1]);
        if (along < 0 || along > 1)
            continue;
        const Vec point = add(from, mul(sub(to, from), along));
        if (height == low_cover && (point[0] < 0.25f || point[0] > 1.05f))
            continue;
        if (height == road && point[0] > 1.2f && point[0] < 2.0f)
            continue;
        return Hit{point, point, {0, 1, 0}, along, 0, 0, 0, 0, 0};
    }
    return {};
}

bool surface_at(NmWorld *world, float x, float from_y, float expected) {
    const Vec start{x, 0, from_y}, down{0, 0, -1};
    float distance = 0;
    return nm_world_raycast(world, start.data(), down.data(), 10, &distance, nullptr) == 1 &&
           std::abs((from_y - distance) - expected) < 0.002f;
}

void verify_double_sided_pavement() {
    // SR2 city section 460, shape key F8081591 returned the very same
    // pavement at -3.9994557 m with +Y and -Y normals, depending on the ray.
    // Also include a separate overhead deck and a lower street floor.
    constexpr float roof = -2.48f;
    const auto two_sided = [&](Vec from, Vec to) -> std::optional<Hit> {
        if (std::abs(to[1] - from[1]) < 1.e-7f)
            return {};
        std::optional<Hit> nearest;
        for (float height : {roof, road, lower_deck}) {
            const float t = (height - from[1]) / (to[1] - from[1]);
            if (t < 0 || t > 1 || (nearest && t >= nearest->fraction))
                continue;
            const Vec p = add(from, mul(sub(to, from), t));
            if (height == roof && p[0] > 0.7f)
                continue;
            nearest = Hit{p, p, {0, from[1] > to[1] ? 1.f : -1.f, 0}, t, 0, 460, 0xf8081591u, 0, 0};
        }
        return nearest;
    };
    const auto faces = [](const Patch &patch, float height, bool up) {
        int count = 0;
        for (std::size_t i = 0; i < patch.indices.size(); i += 3) {
            const Vec a = patch.vertices[patch.indices[i]], b = patch.vertices[patch.indices[i + 1]],
                      c = patch.vertices[patch.indices[i + 2]];
            if (std::abs(a[2] - height) < .001f && std::abs(b[2] - height) < .001f &&
                std::abs(c[2] - height) < .001f && (cross(sub(b, a), sub(c, a))[2] > 0) == up)
                ++count;
        }
        return count;
    };
    for (float y : {-3.84f, -3.882f, -3.997f}) {
        const Vec focus{0, y, 0};
        const Patch top = build_patch(terrain_anchor(focus), focus, two_sided);
        std::printf("Street probe hip %.3f: pavement %d up/%d down, roof %d up/%d down, lower deck %d.\n", y,
                    faces(top, road, true), faces(top, road, false), faces(top, roof, true),
                    faces(top, roof, false), faces(top, lower_deck, true));
        require(faces(top, road, true) == 144 && faces(top, road, false) == 0 &&
                    faces(top, roof, false) > 0 && faces(top, roof, true) == 0 &&
                    (terrain_anchor(focus)[1] - .38f >= road || faces(top, lower_deck, true) == 144),
                "The sampled street gained an inverted face or lost a true ceiling/lower deck.");
    }
    const Vec below{0, -5.5f, 0};
    const Patch under = build_patch(terrain_anchor(below), below, two_sided);
    require(faces(under, road, false) > 0 && faces(under, road, true) == 0 &&
                faces(under, lower_deck, true) == 144,
            "The underside of a real overhead deck vanished from the lower street.");
    const Vec above{0, -3.882f, 0};
    const Patch shared = combine({{1, build_patch(terrain_anchor(above), above, two_sided)}, {2, under}});
    require(faces(shared, road, true) == 144 && faces(shared, road, false) == 0 &&
                faces(shared, road - .08f, false) == 64 && faces(shared, roof, false) > 0 &&
                faces(shared, lower_deck, true) == 144,
            "Ragdolls on opposite sides reintroduced a zero-thickness deck or changed another floor.");
    // A differently tessellated partial triangle can touch the same material
    // or just share an edge with it. Moving the latter would fill the opening.
    const Triangle coarse{Vec{0, 0, 0}, Vec{.7f, 0, 0}, Vec{0, .7f, 0}};
    const Triangle partial{Vec{.50f, .15f, 0}, Vec{.70f, .15f, 0}, Vec{.60f, .05f, 0}};
    const Triangle abutting{Vec{.50f, .20f, 0}, Vec{.60f, .10f, 0}, Vec{.70f, .30f, 0}};
    require(overlapping_footprints(coarse, partial) && !overlapping_footprints(coarse, abutting),
            "An adjacent or partially overlapping deck triangle was misclassified.");
    // A distinct, one-sided support remains available when a raised ray sees
    // its top from a ragdoll standing beside it.
    const Vec focus{0, -3.84f, 0};
    const Patch cover = build_patch(terrain_anchor(focus), focus, street);
    require(faces(cover, low_cover, true) > 0, "An independent one-sided tabletop was discarded.");
    std::puts("Double-sided native pavement retained one winding, the overhead underside and lower deck.");
}

void verify_walls_and_openings() {
    constexpr float plane = .25f;
    const auto wall = [=](Vec from, Vec to) -> std::optional<Hit> {
        const float step = to[0] - from[0];
        if (std::abs(step) < 1.e-6f)
            return {};
        const float t = (plane - from[0]) / step;
        if (t < 0 || t > 1)
            return {};
        const auto p = add(from, mul(sub(to, from), t));
        if (std::abs(p[2]) < .45f && p[1] < 2.f)
            return {}; // Doorway.
        return Hit{p, p, {step > 0 ? -1.f : 1.f, 0, 0}, t, 0, 12, 23, 0, 0};
    };
    auto cast = wall;
    const Vec focus{.28f, 1.f, .85f};
    const auto patch = build_patch(terrain_anchor(focus), focus, cast);
    require(terrain_anchor(focus)[0] < plane && !patch.walls.empty(),
            "A wall between the actor and its rounded anchor was skipped.");
    for (const auto& slab : patch.walls)
        require(slab[0] < plane, "A wall slab protruded from the native face towards the actor.");

    Vec normal{}, correction{};
    require(confirmed_wall_crossing(cast, focus, {-.85f, .8f, .9f}, normal, correction) && normal == Vec{1, 0, 0} &&
                std::abs(-.85f + correction[0] - (plane + .08f)) < .001f &&
                confirmed_wall_crossing(cast, {-.2f, .8f, .9f}, {1.25f, .6f, .9f}, normal, correction) &&
                normal == Vec{-1, 0, 0}, "A fast crossing was not caught on both sides of the native wall.");
    require(confirmed_wall_crossing(cast, {.255f, 1.f, .6f}, {.245f, .95f, 1.4f}, normal, correction) &&
                std::abs(1.4f + correction[2] - 1.f) < .001f &&
                !confirmed_wall_crossing(cast, {.28f, 1.f, 0.f}, {-.85f, .8f, 0.f}, normal, correction) &&
                !confirmed_wall_crossing(cast, focus, {.28f, .8f, 1.1f}, normal, correction) &&
                !confirmed_wall_crossing(cast, focus, {.29f, .8f, .9f}, normal, correction),
            "The sweep misread a glancing crossing, open doorway or separating path.");
    std::puts("Near-side wall slabs and fast and glancing sweeps passed with an open doorway.");
}

void verify_fast_chassis_handoff() {
    constexpr float q = .70710678f;
    Platform car{17, {10, 20, .65f, 0, 0, q, q, 1.2f, 2.8f, .6f, -30, 0, 0}, {}, NM_HIT_CAR};
    require(matches_vehicle_launch(car, {6.7f, 20, 1.0f}, {-26, 1, 0}, 16.f) &&
                !matches_vehicle_launch(car, {6.7f, 20, 1.0f}, {26, 1, 0}, 16.f) &&
                !matches_vehicle_launch(car, {6.7f, 23, 1.0f}, {-26, 1, 0}, 16.f) &&
                !matches_vehicle_launch(car, {6.7f, 20, 1.0f}, {0, 0, -26}, 16.f),
            "A nearby fast chassis was missed or confused with an unrelated launch.");
    car.kind = NM_HIT_OBJECT;
    require(!matches_vehicle_launch(car, {6.7f, 20, 1.0f}, {-26, 1, 0}, 16.f),
            "A loose object was misclassified as a high-speed chassis.");
    std::puts("Native fast-chassis handoff matched the oriented bounds and incoming direction.");
}

void verify_vehicle_wall_press() {
    const auto wall = [](Vec from, Vec to) -> std::optional<Hit> {
        const auto ray = sub(to, from);
        if (ray[2] <= 0 || from[2] > 0 || to[2] < 0) return {};
        const float time = -from[2] / ray[2];
        const auto at = add(from, mul(ray, time));
        if (std::abs(at[0]) > 1.2f) return {};
        return Hit{at, at, {0, 0, -1}, time, 0, 0, 0, 0, 0};
    };
    const Vec hips{0, -.20f, .92f}, chest{0, -.25f, 1.32f};
    Platform car{23, {0, -3.11f, .71f, 0, 0, 0, 1, 1.05f, 2.86f, .60f, 0, 18, 0}, {}, NM_HIT_CAR};
    const auto pressed = detect_vehicle_press(car, 5, hips, chest, {}, wall);
    require(pressed.vehicle == car.owner && pressed.box == 5 && pressed.normal == Vec{0, -1, 0} &&
                pressed.pressure > .70f, "A closing vehicle failed to load the character against the static wall.");
    car.geometry[11] = 0;
    require(detect_vehicle_press(car, 5, hips, chest, pressed, wall).vehicle == car.owner &&
                !detect_vehicle_press(car, 5, hips, chest, {}, wall).vehicle,
            "Loaded contact did not distinguish a fresh parked car from a stalled squeeze.");
    auto approaching = car;
    approaching.geometry[1] -= .34f;
    approaching.geometry[11] = 18.f;
    std::vector<BoxSlot> boxes;
    assign_boxes(boxes, std::span(&approaching, 1), 1.f / 30.f);
    assign_boxes(boxes, std::span(&car, 1), 1.f / 30.f);
    require(detect_vehicle_press(car, 5, hips, chest, {}, wall, boxes.front().approach).vehicle == car.owner,
            "A car that stopped during its impact lost the previous frame's approach.");
    assign_boxes(boxes, std::span(&car, 1), 1.f / 30.f);
    require(!detect_vehicle_press(car, 5, hips, chest, {}, wall, boxes.front().approach).vehicle,
            "An old approach made a stationary car apply a new squeeze.");
    car.geometry[11] = -.65f;
    require(detect_vehicle_press(car, 5, hips, chest, pressed, wall).vehicle == car.owner,
            "A small rebound discarded pressure before the chassis had opened the gap.");
    car.geometry[11] = -4.f;
    const auto backing = detect_vehicle_press(car, 5, hips, chest, pressed, wall);
    require(backing.vehicle == car.owner && backing.withdrawing && backing.pressure == 0.f,
            "Backing away failed to release the load while the chassis still overlaps the body.");
    car.geometry[11] = 18.f;
    car.geometry[1] -= .60f;
    require(!detect_vehicle_press(car, 5, hips, chest, pressed, wall).vehicle,
            "An open gap kept the character under vehicle pressure.");
    car.geometry[1] += .6f;
    const Vec adjacent{1.25f, -.20f, 0};
    require(!detect_vehicle_press(car, 5, add(adjacent, {0, 0, .9f}), add(adjacent, {0, 0, 1.30f}), {}, wall).vehicle,
            "A passing chassis or the edge of the wall applied false pressure.");
    std::puts("Vehicle pressure matched the wall and approaching chassis, held at a stop and released on reverse.");
}

std::string utf8(const std::filesystem::path &path) {
    const auto bytes = path.u8string();
    return {reinterpret_cast<const char *>(bytes.data()), bytes.size()};
}

PlayerPose test_player(float x, float y) {
    PlayerPose pose{};
    pose.owner = 1;
    // Stock standing-player pair from the game's 0x7373A8 / 0x7339F0 builder.
    pose.count = 2;
    pose.capsules[0] = {{x, y, 0.430f}, {x, y, 1.430f}, 0.425f};
    pose.capsules[1] = {{x, y, 0.2175f}, {x, y, 1.6425f}, 0.2125f};
    return pose;
}

void verify_animated_feet() {
    using namespace player_contact;
    constexpr float dt = 1.f / 60;
    FootPalette pose{};
    pose.rig.handle = 190;
    pose.axes = {Vec{1, 0, 0}, Vec{0, 1, 0}, Vec{0, 0, 1}};
    // SR2 is Y-up. Put the left toe out in front of the standing phantom.
    pose.local = {Vec{.12f, .49f, .13f}, Vec{.12f, .09f, .16f}, Vec{.12f, .04f, .315f},
                  Vec{-.12f, .47f, 0}, Vec{-.12f, .07f, 0}, Vec{-.12f, .04f, .16f}};
    FootHistory history{};
    auto old = sample_feet(history, pose, dt, 1.5f, false);
    require(old.present && !old.continuous && std::abs(old.shapes[0].b[2] - .04f) < .0001f,
            "A new animated foot generated travel, or its native up axis was lost.");
    old = sample_feet(history, pose, dt, 1.5f, true);
    for (int i = 0; i < 3; ++i) pose.local[i][2] += .12f;
    const auto middle = sample_feet(history, pose, dt, 1.5f, true);
    const auto next = sample_feet(history, pose, dt, 1.5f, true);
    require(middle.continuous && next.continuous &&
                std::abs(middle.shapes[0].b[1] - old.shapes[0].b[1] - .06f) < .001f &&
                std::abs(next.shapes[0].b[1] - middle.shapes[0].b[1] - .06f) < .001f,
            "An animation frame shared by two physics ticks generated a spike or lost its shoe sweep.");
    Body victim{};
    victim.center = {.12f, .453f, .069f};
    victim.axes = pose.axes;
    victim.radius = .044f;
    victim.mass = 3.f;
    victim.inertia = {.018f, .01f, .018f};
    const auto contact = sweep(middle.shapes[0], next.shapes[0], victim, dt, {0, 0, 1}, true);
    const auto phantom = test_player(0, 0);
    require(contact.impulse > 0 && contact.player_speed < 4.f && contact.normal[1] > .5f,
            "A real advancing shoe missed the grounded limb just outside the controller.");
    for (unsigned k = 0; k < phantom.count; ++k)
        require(sweep(phantom.capsules[k], phantom.capsules[k], victim, dt, {}).impulse == 0,
                "The stationary standing controller unexpectedly reached the shoe-only target.");
    for (int i = 0; i < 15; ++i) {
        for (int j = 0; j < 3; ++j) pose.local[j][2] += .0006f;
        old = sample_feet(history, pose, dt, 0.f, true);
    }
    require(!old.continuous, "Idle animation kept pushing after the player stopped walking.");
    pose.rig.compact[2] = 12;
    require(!sample_feet(history, pose, dt, 4.f, true).continuous,
            "Changing LOD created an animated shoe velocity.");
    require(!sample_feet(history, {}, dt, 4.f, true).present &&
                !sample_feet(history, pose, dt, 4.f, true).continuous,
            "A missing or newly returned palette inherited an earlier foot sweep.");
    pose.origin = {10, 0, -2};
    require(!sample_feet(history, pose, dt, 4.f, false).continuous,
            "A teleported controller generated an animated strike.");
    std::puts("Animated shoe contacted beyond the standing controller with stable 30/60 Hz cadence; idle, missing LOD and warp controls passed.");
}

void verify_native_shape_reader() {
    const auto write = []<class T>(auto &bytes, std::size_t off, const T &value) {
        std::memcpy(bytes.data() + off, &value, sizeof(value));
    };
    std::array<std::byte, 0x40> capsule{}, sphere{}, translated{};
    std::array<std::byte, 0x70> list{};
    std::array<std::byte, 32> children{};
    write(capsule, 0x0c, 6u);
    write(capsule, 0x10, .425f);
    write(capsule, 0x20, Vec{0, .43f, 0});
    write(capsule, 0x30, Vec{0, 1.43f, 0});
    write(sphere, 0x0c, 2u);
    write(sphere, 0x10, .2f);
    write(translated, 0x0c, 12u);
    write(translated, 0x18, sphere.data());
    write(translated, 0x20, Vec{0, .25f, 0});
    write(children, 0, capsule.data());
    write(children, 16, translated.data());
    write(list, 0x0c, 10u);
    write(list, 0x18, children.data());
    write(list, 0x1c, 2);
    write(list, 0x50, 3u);
    const CharacterTransform transform{{Vec{1, 0, 0}, Vec{0, 1, 0}, Vec{0, 0, 1}}, Vec{10, 3, -18}};
    PlayerPose read{};
    require(read_capsules(list.data(), transform, {}, read, 0) && read.count == 2 &&
                read.capsules[0].radius == .425f && std::abs(read.capsules[0].b[2] - 4.43f) < .0001f &&
                read.capsules[1].a == Vec{10, -18, 3.25f},
            "Incorrect Havok child shape transform or world axes.");
    write(list, 0x50, 2u);
    read = {};
    require(read_capsules(list.data(), transform, {}, read, 0) && read.count == 1 &&
                read.capsules[0].radius == .2f,
            "A disabled Havok child shape produced a player collision.");
    auto a = test_player(12, 10), b = test_player(12.06f, 10);
    require(continuous(a, b, 1.f / 60) && !continuous(a, test_player(18, 10), 1.f / 60),
            "Player movement continuity accepted a warp or rejected running.");
    b.owner = 2;
    require(!continuous(a, b, 1.f / 60), "A different player inherited another actor's contact speed.");
}

void verify_player(NmBuild *build, float walk_speed) {
    constexpr float dt = 1.f / 60;
    std::unique_ptr<NmWorld, decltype(&nm_world_destroy)> scene(nm_world_create(), nm_world_destroy);
    require(scene && nm_world_add_floor(scene.get(), 0, 0, 0, 25) >= 0,
            "Unable to create player contact floor.");
    constexpr Vec start{0, 0, 0.15f};
    std::unique_ptr<NmAgent, decltype(&nm_agent_destroy)> victim(
        nm_agent_create(build, start.data(), 0, 0.52f), nm_agent_destroy);
    require(victim && nm_agent_set_dead(victim.get(), 1) == 0, "Unable to create a contact target.");
    NmAgent *agents[]{victim.get()};
    const auto step = [&] {
        require(nm_world_step_agents(scene.get(), agents, 1, dt, 0) >= 0,
                "Player contact simulation failed.");
    };
    std::array<std::array<float, 2>, 21> capsules{};
    for (int i = 0; i < 21; ++i)
        require(nm_build_part_info(build, i, nullptr, &capsules[i][0], &capsules[i][1], nullptr) == 0,
                "Unable to read fitted capsule size.");
    for (int i = 0; i < 1800 && nm_agent_is_resting(victim.get(), scene.get()) != 1; ++i)
        step();
    require(nm_agent_is_resting(victim.get(), scene.get()) == 1,
            "Corpse never rested on an unoccupied floor.");
    Vec initial{}, speed{};
    require(nm_agent_get_com(victim.get(), initial.data(), speed.data()) == 0,
            "Unable to read resting centre.");
    const auto at = [&](const PlayerPose &a, const PlayerPose &b) {
        return body_contact(scene.get(), victim.get(), capsules, a, b, dt);
    };
    auto fixed = test_player(initial[0], initial[1]);
    for (int tick = 0; tick < 120; ++tick) {
        require(at(fixed, fixed).part == -1, "A stationary player disturbed a resting body.");
        const auto previous = test_player(initial[0] - 1.f + tick * .025f, initial[1] + 2.2f);
        const auto next = test_player(initial[0] - 1.f + (tick + 1) * .025f, initial[1] + 2.2f);
        require(at(previous, next).part == -1, "A body received an impulse from a near miss.");
        step();
    }
    require(nm_agent_is_resting(victim.get(), scene.get()) == 1,
            "A nearby motion with no contact woke the body.");
    auto warp = test_player(initial[0] - 8.f, initial[1]);
    require(at(warp, fixed).part == -1, "A position warp produced a physical push.");
    unsigned contacts = 0;
    float impulse = 0, low = initial[2];
    for (int tick = 0; tick < static_cast<int>(2.8f / (walk_speed * dt)); ++tick) {
        const auto previous = test_player(initial[0] - 1.3f + tick * walk_speed * dt, initial[1]);
        const auto next = test_player(initial[0] - 1.3f + (tick + 1) * walk_speed * dt, initial[1]);
        const auto contact = at(previous, next);
        if (contact.part >= 0) {
            ++contacts;
            impulse += contact.impulse;
        }
        step();
        Vec com{};
        require(nm_agent_get_com(victim.get(), com.data(), speed.data()) == 0,
                "Unable to sample displaced body.");
        low = std::min(low, com[2]);
    }
    Vec final{};
    require(nm_agent_get_com(victim.get(), final.data(), speed.data()) == 0,
            "Unable to sample final centre.");
    std::printf(
        "Player %.2f m/s, %u contact steps, %.2f N s, body delta (%.3f,%.3f,%.3f), low centre %.3f m.\n",
        walk_speed, contacts, impulse, final[0] - initial[0], final[1] - initial[1], final[2] - initial[2],
        low);
    require(contacts > 0 && initial[0] + .035f < final[0] && low > 0 &&
                nm_agent_is_resting(victim.get(), scene.get()) == 0,
            "Actual player contact did not wake and displace the body forward on its floor.");
}

void verify(const std::filesystem::path &gta_iv, const std::filesystem::path &data) {
    constexpr Vec debris{.00898f,.00919f,.05289f};
    require(small_loose_item(2, debris, {-.00095f,-.00129f,.01024f}, {}) &&
                !small_loose_item(2, debris, {0,2,0}, {}) && !small_loose_item(2, debris, {}, {0,16,0}) &&
                !small_loose_item(2, {.35f,.22f,.18f}, {}, {}) && !small_loose_item(5, debris, {}, {}),
            "Slow loose debris, thrown objects and substantial platforms were not distinguished.");
    verify_native_shape_reader();
    verify_animated_feet();
    verify_double_sided_pavement();
    verify_walls_and_openings();
    verify_fast_chassis_handoff();
    verify_vehicle_wall_press();
    require(nm_unlock(utf8(gta_iv).c_str()) == 0 && nm_init(utf8(data / L"character.xrt").c_str()) == 0,
            "Unable to initialize the SDK with the private GTA IV data.");
    std::unique_ptr<NmBuild, decltype(&nm_build_destroy)> build(
        nm_build_load(utf8(data / L"build.txt").c_str()), nm_build_destroy);
    std::unique_ptr<NmWorld, decltype(&nm_world_destroy)> world(nm_world_create(), nm_world_destroy);
    require(build && world, "Unable to create the SDK test world or character build.");

    // The street soak first failed when the resting hip crossed the -3.85 m
    // grid boundary. The original cast started under the road at -4.2 m.
    Vec anchor{0, -4.2f, 0};
    auto patch = build_patch(anchor, {0, -3.882f, 0}, street);
    require(submit_mesh(world.get(), 1, patch), "The SDK rejected the sampled road.");
    require(surface_at(world.get(), 0, -3.2f, road) && surface_at(world.get(), 0, -5.2f, lower_deck) &&
                surface_at(world.get(), 0.65f, -3.2f, low_cover) &&
                surface_at(world.get(), 0.65f, -3.7f, road) &&
                surface_at(world.get(), 1.59f, -3.2f, lower_deck) &&
                surface_at(world.get(), -1.9f, -3.2f, road),
            "A support surface, extended limb contact, or opening was reconstructed incorrectly.");
    float height = 0;
    require(confirmed_floor_crossing(street, {0, -3.75f, 0}, {0.1f, -4.15f, 0}, height) &&
                std::abs(height - road) < 0.001f &&
                !confirmed_floor_crossing(street, {0, -4.1f, 0}, {0, -4.3f, 0}, height) &&
                !confirmed_floor_crossing(street, {0.9f, -3.99f, 0}, {1.5f, -4.5f, 0}, height) &&
                !confirmed_floor_crossing(street, {0, -4.1f, 0}, {0, -3.8f, 0}, height),
            "The continuous surface check mishandled a crossing or a genuine ledge.");

    const Vec start{-0.65f, 0, -2.9f};
    std::unique_ptr<NmAgent, decltype(&nm_agent_destroy)> body(
        nm_agent_create(build.get(), start.data(), 0, 0.52f), nm_agent_destroy);
    require(body && nm_agent_set_dead(body.get(), 1) == 0, "Unable to start the corpse simulation.");
    NmAgent *agents[]{body.get()};
    Vec pelvis{};
    Quat rotation{};
    float lowest = std::numeric_limits<float>::infinity();
    for (int i = 0; i < 1800; ++i) {
        require(nm_agent_get_part_transform(body.get(), 0, pelvis.data(), rotation.data()) >= 0,
                "Unable to read the simulated pelvis.");
        const Vec next = terrain_anchor({pelvis[0], pelvis[2], pelvis[1]});
        if (next != anchor) {
            patch = build_patch(next, {pelvis[0], pelvis[2], pelvis[1]}, street);
            require(submit_mesh(world.get(), 1, patch), "Unable to refresh terrain around the body.");
            anchor = next;
        }
        require(nm_world_step_agents(world.get(), agents, 1, 1.0f / 60, 0) >= 0, "Simulation failed.");
        lowest = std::min(lowest, pelvis[2]);
    }
    require(lowest >= road - 0.03f && pelvis[2] < road + 0.6f, "The body lost contact with the road.");
    std::printf("Passed 1800 fixed steps. Road %.3f m, lowest pelvis %.3f m.\n", road, lowest);
    verify_player(build.get(), 1.5f);
    verify_player(build.get(), 5.0f);
}
} // namespace

int wmain(int argc, wchar_t **argv) {
    if (argc != 3) {
        std::fputs("Usage: sr2_verify_terrain <GTAIV.exe> <private data directory>\n", stderr);
        return 2;
    }
    try {
        verify(argv[1], argv[2]);
        return 0;
    } catch (const std::exception &error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
