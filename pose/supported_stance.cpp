#include "supported_stance.hpp"
#include "rig_math.hpp"

namespace sr2::pose {
using namespace detail;

bool supported_stance(const Rig& rig, std::span<const float> clip, std::array<float, 3> ground,
                      std::array<float, 3> forward, std::span<float> output) noexcept {
    const auto count = rig.parts.size();
    if (!count || count > 128 || rig.parents.size() != count || rig.bind_frames.size() != 7 * count ||
        clip.size() != 7 * count || output.size() != clip.size()) return false;
    const auto index = [&](int part) {
        return static_cast<std::size_t>(std::find(rig.parts.begin(), rig.parts.end(), part) - rig.parts.begin());
    };
    const auto left = index(14), right = index(18), left_foot = index(3), right_foot = index(6);
    if (left >= count || right >= count || left_foot >= count || right_foot >= count) return false;
    const auto facing = [&](const float* poses) {
        const Vec3 across = read3(poses + 7*right) - read3(poses + 7*left);
        return unit({-across.y, across.x, 0});
    };
    const auto heading = unit({forward[0], forward[1], 0});
    const auto bind_heading = facing(rig.bind_frames.data()), clip_heading = facing(clip.data());
    if (length(heading) < .9f || length(bind_heading) < .9f || length(clip_heading) < .9f) return false;
    const auto bind_turn = swing(bind_heading, heading, {0, 0, 1});
    const auto arm_turn = swing(clip_heading, heading, {0, 0, 1});
    const auto bind_feet = (read3(rig.bind_frames.data() + 7*left_foot) + read3(rig.bind_frames.data() + 7*right_foot)) * .5f;
    const Vec3 origin{ground[0], ground[1], ground[2]};
    const Vec3 bind_origin{bind_feet.x, bind_feet.y, 0}; // SR2 bind positions are measured above the soles.
    std::array<bool, 128> arm{};
    for (std::size_t i = 0; i < count; ++i) {
        const int p = rig.parents[i];
        if (p < -1 || p >= static_cast<int>(i)) return false;
        const auto* bind = rig.bind_frames.data() + 7*i;
        auto* out = output.data() + 7*i;
        arm[i] = (rig.parts[i] >= 13 && rig.parts[i] <= 20) || (p >= 0 && arm[p]);
        Vec3 position = origin + rotate(bind_turn, read3(bind) - bind_origin);
        Quat rotation = compose(bind_turn, read4(bind + 3));
        if (arm[i]) {
            rotation = compose(arm_turn, read4(clip.data() + 7*i + 3));
            if (p >= 0 && arm[p]) {
                const auto delta = read3(clip.data() + 7*i) - read3(clip.data() + 7*p);
                position = read3(output.data() + 7*p) + rotate(arm_turn, delta);
            }
        }
        if (!normalize(rotation) || !std::isfinite(position.x) || !std::isfinite(position.y) ||
            !std::isfinite(position.z)) return false;
        write(out, position);
        write(out + 3, rotation);
    }
    return true;
}
} // namespace sr2::pose
