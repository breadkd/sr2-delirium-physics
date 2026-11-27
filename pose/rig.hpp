#pragma once

#include <cstddef>
#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <span>
#include <vector>

namespace sr2::pose {

struct Rig {
    std::vector<std::string> names;
    std::vector<std::uint32_t> name_hashes;
    std::vector<std::int32_t> native_parents;
    // Delirium parents share the native bone order. Stock SR2 attaches the
    // spine to Root alongside Pelvis; the physics spine must move with Pelvis.
    std::vector<std::int32_t> parents;
    std::vector<std::int32_t> parts;
    // World bind frames, in Delirium metres, packed xyz + quaternion xyzw.
    std::vector<float> bind_frames;
    std::int32_t hips = -1;
    // Left and right wrist and middle two knuckles, in asset bone order.
    std::array<std::array<int, 3>, 2> palm_bones{{{-1, -1, -1}, {-1, -1, -1}}};
};

// Read an SR2 PC humanoid .rig_pc from the game's VFS, or from a local
// uncompressed v4 PC archive. These throw std::runtime_error on invalid input.
Rig parse_rig(const std::uint8_t* bytes, std::size_t size);
struct BindBone {
    std::string_view name;
    std::uint32_t hash;
    std::int32_t parent;
    std::array<float, 3> inverse_bind_position, local_position;
};
Rig from_bind_bones(std::span<const BindBone> bones);
Rig read_archive_rig(const std::filesystem::path& archive,
                     std::string_view stem = "sr2_main_rig");

// World-space palm centre between the wrist and the middle two knuckles.
// Uses the coordinate basis of the supplied seven-float bone frames.
std::optional<std::array<float, 3>> palm_center(const Rig& rig, std::span<const float> frames,
                                                bool left) noexcept;

// Rotate one native shoulder and elbow to bring the rendered palm toward a world
// target. Weight ranges from zero to one. The wrist and fingers follow the forearm.
bool place_palm(const Rig& rig, std::span<float> frames, bool left,
                std::array<float, 3> target, float weight) noexcept;

// The operation is its own inverse. Both arrays have seven floats; in-place
// conversion is supported. This changes both the position and rotation basis.
void change_frame_basis(const float* source, float* destination) noexcept;

// SR2 mat3 stores the right vector, then up, then forward (three floats each).
// A positive per-axis scale is removed when capturing an animated bone.
bool from_sr2_transform(const float axes[9], const float position[3], float sdk_frame[7]) noexcept;
bool to_sr2_transform(const float sdk_frame[7], float axes[9], float position[3]) noexcept;

// Interpolate unit xyzw rotations on their common hemisphere.
bool blend_rotation(const float from[4], const float to[4], float fraction, float result[4]) noexcept;

// The native pelvis collision shape starts at Root; animated pose capture
// still uses the actual Pelvis bone. All other shapes use their start bone.
int proxy_part(const Rig& rig, std::int32_t native_start_bone) noexcept;

// Reconstruct native world frames from nm_rig_pose's per-bone local xyzw
// rotations and trailing world hip xyz. The caller can reuse the output buffer.
// Returns false for invalid lengths, a mismatched hip index, or nonfinite input.
bool world_frames(const Rig& rig, const float* sdk_pose, std::size_t pose_floats,
                  std::int32_t hip_index, float* sr2_frames,
                  std::size_t frame_floats) noexcept;

} // namespace sr2::pose
