#include "armed_spread.hpp"

#include <cstdio>
#include <cstdlib>
#include <limits>

namespace {
using namespace sr2::armed_response;
using namespace sr2::pose::detail;

void require(bool ok, const char* message) {
    if (!ok) {
        std::fprintf(stderr, "%s\n", message);
        std::exit(1);
    }
}

float check_cone(Vector forward, float degrees) {
    std::minstd_rand random(0x4632);
    const auto axis = unit(read3(forward.data()));
    const auto right = perpendicular(axis);
    const auto up = cross(axis, right);
    const float limit = std::cos(degrees * std::numbers::pi_v<float> / 180.f);
    float squared_radius = 0.f;
    std::array<int, 4> quadrants{};
    for (int i = 0; i < 2048; ++i) {
        const auto ray = spread_direction(forward, degrees, random);
        const auto v = read3(ray.data());
        const float d = dot(v, axis);
        require(std::abs(length(v) - 1.f) < .00001f && d >= limit - .00001f,
                "A shot escaped its muzzle cone");
        ++quadrants[(dot(v, right) > 0 ? 1 : 0) + (dot(v, up) > 0 ? 2 : 0)];
        squared_radius += 1.f - d * d;
    }
    for (int count : quadrants) require(count > 360, "The cone is biased to one side");
    return squared_radius / 2048.f;
}
}

int main() {
    constexpr Vector axis{0, 1, 0};
    constexpr float forward_head[]{0,1,0, 0,0,0,1};
    constexpr float grounded_head[]{0,.2f,0, .7071068f,0,0,.7071068f}; // face against the road
    require(head_can_see(forward_head, {0,1,4}) && head_can_see(forward_head, {4,1,0}) &&
            !head_can_see(forward_head, {0,1,-4}) && !head_can_see(grounded_head, {2,2,0}) &&
            !head_can_see(nullptr, {2,2,0}) && !head_can_see(forward_head, {0,1,0}),
            "Blind shot allowed or legitimate peripheral target lost");
    constexpr Vector pelvis{}, chest{0,0,.5f}, left{-.2f,0,.5f}, right{.2f,0,.5f}, top{0,0,1};
    require(torso_can_aim(pelvis,chest,left,right,{0,5,.4f},top) && torso_can_aim(pelvis,chest,left,right,{5,0,1},{0,1,0}),
            "Upright NPC lost a front or side target");
    require(!torso_can_aim(pelvis,chest,left,right,{0,-5,.6f},top) &&
            !torso_can_aim(pelvis,chest,left,right,{0,5,.4f},{0,0,-1}) &&
            !torso_can_aim(pelvis,chest,left,left,{0,5,.4f},top), "Backwards, inverted or degenerate upright shot permitted");
    require(torso_can_aim(pelvis,{0,.5f,0},{-.2f,.5f,0},{.2f,.5f,0},{4,.5f,.5f},{1,0,0}),
            "Grounded NPC could not aim across their shoulder");
    const float stable = spread_degrees(axis, {2, 3, 0}, {2, 3, 0}, {0, 7, 0});
    const float moving = spread_degrees(axis, {3, 1, 2}, {1, 0, 0}, {7, 0, 0});
    require(stable == 2.f && moving > stable && moving <= 10.f, "Movement did not affect game spread");
    for (Vector facing : {axis, Vector{0, 0, 1}, Vector{0, 0, -1}, Vector{.2f, -.8f, .4f}}) {
        require(check_cone(facing, moving) > 5.f * check_cone(facing, stable),
                "An unstable arm was as accurate as a steady one");
    }
    std::minstd_rand rng(12);
    require(spread_direction({}, stable, rng) == Vector{} &&
            spread_direction(axis, std::numeric_limits<float>::quiet_NaN(), rng) == Vector{},
            "Invalid muzzle input produced a direction");
    std::puts("PASS: spread follows the moving muzzle in all directions, widens with arm motion and stays bounded.");
}
