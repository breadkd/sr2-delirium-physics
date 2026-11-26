#pragma once

#include <cstddef>
#include <span>

namespace sr2::pose {

struct RenderMetrics {
    unsigned bones{};
    float max_position_error{}, max_axis_error{}, max_skin_shift{};
};

// Run on the game thread after the stock human ragdoll pose is written. Frames
// are the native-world xyz + xyzw output of world_frames, indexed by asset bone.
bool write_render_pose(std::byte* image_base, std::byte* human,
                       std::span<const float> sr2_world_frames, RenderMetrics& metrics) noexcept;

} // namespace sr2::pose
