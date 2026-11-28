#include "render_pose.hpp"
#include "rig.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace sr2::pose {
namespace {
static_assert(sizeof(void*) == 4);
using Bytes = std::byte*;
using Vector = std::array<float, 3>;
struct Matrix { Vector axis[3], position; };
static_assert(sizeof(Matrix) == 0x30);

template<class T> T field(const std::byte* p, std::size_t offset) noexcept {
    T value;
    std::memcpy(&value, p + offset, sizeof(value));
    return value;
}
float dot(Vector a, Vector b) noexcept { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
Vector cross(Vector a, Vector b) noexcept {
    return {a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]};
}
Vector scaled(Vector v, float s) noexcept { return {v[0]*s, v[1]*s, v[2]*s}; }
Vector add(Vector a, Vector b) noexcept { return {a[0]+b[0], a[1]+b[1], a[2]+b[2]}; }
Vector subtract(Vector a, Vector b) noexcept { return {a[0]-b[0], a[1]-b[1], a[2]-b[2]}; }
float length(Vector v) noexcept { return std::sqrt(dot(v, v)); }
Vector rotate(const Matrix& m, Vector v) noexcept {
    return add(add(scaled(m.axis[0], v[0]), scaled(m.axis[1], v[1])), scaled(m.axis[2], v[2]));
}
Vector project(const Matrix& reciprocal, Vector v) noexcept {
    return {dot(reciprocal.axis[0], v), dot(reciprocal.axis[1], v), dot(reciprocal.axis[2], v)};
}
bool finite(Vector v) noexcept { return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]); }
}

bool write_render_pose(Bytes image, Bytes human, std::span<const float> frames, RenderMetrics& result,
                       Vector world_offset, RenderState allowed) noexcept {
    result = {};
    if (!image || !human) return false;
    const auto state = field<std::uint8_t>(human, 0x595);
    if (allowed == RenderState::vehicle_exit) {
        if (state > 1) return false;
    } else if (allowed == RenderState::standing_handoff) {
        if (state != 0) return false;
    } else if (state != 1 && state != 2 && !(state == 3 && allowed == RenderState::physical_rise)) {
        return false;
    }
    const auto animation = field<Bytes>(human, 0x5e0);
    if (!animation) return false;
    const int handle = field<int>(animation, 0);
    if (handle < 0) return false;
    const auto rig = image + (0x340d240 - 0x400000) + (handle % 190)*0x5e8;
    const auto asset = field<Bytes>(rig, 0x18), layout = field<Bytes>(rig, 0x228);
    const auto model = field<Bytes>(rig, 4), skin = field<Bytes>(rig, 0);
    if (!asset || !layout || !model || !skin || model == skin) return false;
    const auto records = field<Bytes>(asset, 0x38);
    const auto count = field<int>(layout, 4), asset_count = field<int>(asset, 0x24);
    // The native descriptor has 128 signed-word entries between +8 and +0x108.
    constexpr int capacity = 128;
    if (!records || count <= 0 || count > asset_count || asset_count > capacity ||
        frames.size() != static_cast<std::size_t>(asset_count)*7) return false;

    Matrix entity{}, reciprocal{};
    entity.position = field<Vector>(human, 0x14);
    std::memcpy(entity.axis, human + 0x20, sizeof(entity.axis));
    reciprocal.axis[0] = cross(entity.axis[1], entity.axis[2]);
    reciprocal.axis[1] = cross(entity.axis[2], entity.axis[0]);
    reciprocal.axis[2] = cross(entity.axis[0], entity.axis[1]);
    const float det = dot(entity.axis[0], reciprocal.axis[0]);
    if (!std::isfinite(det) || std::abs(det) < 1.e-6f || !finite(entity.position)) return false;
    for (auto& axis : reciprocal.axis) axis = scaled(axis, 1.f/det);

    std::array<Matrix, capacity> new_model, new_skin;
    RenderMetrics metrics{};
    for (int i = 0; i < count; ++i) {
        // 0xCEB730 / 0xCED271 translate compact LOD slots to asset indices.
        const int bone = field<std::int16_t>(layout, 8 + 2*i);
        if (bone < 0 || bone >= asset_count || field<std::int16_t>(layout, 0x108 + 2*bone) != i) return false;
        float sdk_frame[7], rotation[9];
        Vector position;
        change_frame_basis(frames.data() + 7*bone, sdk_frame);
        if (!to_sr2_transform(sdk_frame, rotation, position.data())) return false;
        position = add(position, world_offset);
        auto& m = new_model[i];
        const auto old = field<Matrix>(model, i*sizeof(Matrix));
        m.position = project(reciprocal, subtract(position, entity.position));
        float pos_error = length(subtract(add(entity.position, rotate(entity, m.position)), position));
        if (!std::isfinite(pos_error)) return false;
        metrics.max_position_error = std::max(metrics.max_position_error, pos_error);
        for (int axis = 0; axis < 3; ++axis) {
            Vector world_axis;
            std::copy_n(rotation + 3*axis, 3, world_axis.begin());
            // Keep the stock per-axis character/customization scale, including
            // hidden zero-scale helper bones. The solver supplies orientation.
            const float scale = length(old.axis[axis]);
            if (!std::isfinite(scale)) return false;
            m.axis[axis] = scaled(project(reciprocal, world_axis), scale);
            float axis_error = length(subtract(rotate(entity, m.axis[axis]), scaled(world_axis, scale)));
            if (!std::isfinite(axis_error)) return false;
            metrics.max_axis_error = std::max(metrics.max_axis_error, axis_error);
        }
        // 0x71756F composes the model bone with the inverse bind transform.
        // 0xCED271 confirms its basis is identity and its offset is at +4.
        new_skin[i] = m;
        const auto inverse_bind = field<Vector>(records, 36*bone + 4);
        new_skin[i].position = add(m.position, rotate(m, inverse_bind));
        const auto old_skin = field<Matrix>(skin, i*sizeof(Matrix));
        const float skin_shift = length(subtract(old_skin.position, new_skin[i].position));
        if (!std::isfinite(skin_shift)) return false;
        metrics.max_skin_shift = std::max(metrics.max_skin_shift, skin_shift);
    }
    const auto bytes = static_cast<std::size_t>(count)*sizeof(Matrix);
    // Commit the two complete palettes after all mappings and transforms pass.
    // During a seated exit SR2 still evaluates the seat, camera and native
    // collision proxies from the model palette. Publish the skin independently.
    if (allowed != RenderState::vehicle_exit) std::memcpy(model, new_model.data(), bytes);
    std::memcpy(skin, new_skin.data(), bytes);
    if ((allowed != RenderState::vehicle_exit && std::memcmp(model, new_model.data(), bytes)) ||
        std::memcmp(skin, new_skin.data(), bytes)) return false;
    metrics.bones = static_cast<unsigned>(count);
    result = metrics;
    return true;
}

} // namespace sr2::pose
