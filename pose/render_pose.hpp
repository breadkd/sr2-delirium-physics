#pragma once

#include <array>
#include <cstddef>
#include <span>

namespace sr2::pose {

struct RenderMetrics {
    unsigned bones{};
    float max_position_error{}, max_axis_error{}, max_skin_shift{};
};

enum class RenderState { ragdoll, physical_rise, standing_handoff, vehicle_exit };

// Run on the game thread after the stock human ragdoll pose is written. Frames
// are the native-world xyz + xyzw output of world_frames, indexed by asset bone.
bool write_render_pose(std::byte* image_base, std::byte* human,
                       std::span<const float> sr2_world_frames, RenderMetrics& metrics,
                       std::array<float, 3> world_offset = {},
                       RenderState allowed = RenderState::ragdoll) noexcept;

} // namespace sr2::pose
