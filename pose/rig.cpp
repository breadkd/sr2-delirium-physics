#include "rig.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <utility>

namespace sr2::pose {
namespace {

using Bytes = std::vector<std::uint8_t>;

template<class T>
T field(const std::uint8_t* p) {
    // The game and the SDK adapter both use little-endian IEEE floats and ints.
    T result;
    std::memcpy(&result, p, sizeof result);
    return result;
}

std::string_view name_at(const std::uint8_t* data, std::size_t length, std::uint32_t offset) {
    if (offset >= length) throw std::runtime_error("SR2 name offset is outside its table");
    const auto* first = reinterpret_cast<const char*>(data + offset);
    const auto* end = static_cast<const char*>(std::memchr(first, 0, length - offset));
    if (!end) throw std::runtime_error("SR2 name is missing its terminator");
    return {first, static_cast<std::size_t>(end - first)};
}

bool same_name(std::string_view a, std::string_view b) {
    const auto lower = [](char c) { return c >= 'A' && c <= 'Z' ? c + ('a' - 'A') : int(c); };
    return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin(),
        [&](char left, char right) { return lower(left) == lower(right); });
}

int body_part(std::string_view name) {
    // SR2's first upper-arm twist is the shoulder joint. ForeTwist is the
    // elbow. The following twist bones sit midway down their respective limbs.
    // Delirium interpolates part 8 between Spine and Spine1.
    static constexpr std::string_view names[] = {
        "Pelvis", "L-Thigh", "L-Calf", "L-Foot", "R-Thigh", "R-Calf", "R-Foot",
        "Spine", "", "Spine1", "Spine2", "Neck", "Head",
        "L-Clavicle", "L-UpperArmTwist1", "L-ForeTwist", "L-Hand",
        "R-Clavicle", "R-UpperArmTwist1", "R-ForeTwist", "R-Hand",
    };
    for (int i = 0; i < 21; ++i) {
        if (!names[i].empty() && same_name(names[i], name)) return i;
    }
    return -1;
}

std::uint64_t align_block(std::uint64_t size) {
    return (size + 2047) & ~std::uint64_t(2047);
}

Bytes read_range(std::ifstream& file, std::uint64_t file_size, std::uint64_t begin,
                 std::uint32_t size) {
    if (begin > file_size || size > file_size - begin)
        throw std::runtime_error("Truncated SR2 archive");
    // Never allocate a large archive payload to read a small character rig.
    if (size > 32 * 1024 * 1024) throw std::runtime_error("Unexpectedly large SR2 rig table");
    Bytes data(size);
    file.seekg(static_cast<std::streamoff>(begin));
    if (size && !file.read(reinterpret_cast<char*>(data.data()), size))
        throw std::runtime_error("Cannot read the SR2 archive");
    return data;
}

struct Vec3 { float x, y, z; };
struct Quat { float x, y, z, w; };
Vec3 read3(const float* a) { return {a[0], a[1], a[2]}; }
Quat read4(const float* a) { return {a[0], a[1], a[2], a[3]}; }
void write(float* a, Vec3 v) { a[0] = v.x; a[1] = v.y; a[2] = v.z; }
void write(float* a, Quat q) { a[0] = q.x; a[1] = q.y; a[2] = q.z; a[3] = q.w; }
Vec3 operator+(Vec3 a, Vec3 b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
Vec3 operator-(Vec3 a, Vec3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
Vec3 operator*(Vec3 a, float scale) { return {a.x*scale, a.y*scale, a.z*scale}; }
Vec3 cross(Vec3 a, Vec3 b) { return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x}; }
float dot(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
Vec3 rotate(Quat q, Vec3 v) {
    const Vec3 xyz{q.x,q.y,q.z};
    const Vec3 twice_cross = cross(xyz,v) * 2.f;
    return v + twice_cross * q.w + cross(xyz,twice_cross);
}
Quat compose(Quat a, Quat b) {
    const Vec3 av{a.x,a.y,a.z}, bv{b.x,b.y,b.z};
    const Vec3 xyz = av*b.w + bv*a.w + cross(av,bv);
    return {xyz.x, xyz.y, xyz.z, a.w*b.w - dot(av,bv)};
}
bool normalize(Quat& q) {
    const float norm_sq = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    if (!std::isfinite(norm_sq) || norm_sq < 1.e-12f) return false;
    const float scale = 1.f / std::sqrt(norm_sq);
    q = {q.x*scale, q.y*scale, q.z*scale, q.w*scale};
    return true;
}

} // namespace

Rig parse_rig(const std::uint8_t* bytes, std::size_t size) {
    if (!bytes || size < 64) throw std::runtime_error("Truncated SR2 rig header");
    const auto count = field<std::uint32_t>(bytes + 0x24);
    const auto tags = field<std::uint32_t>(bytes + 0x30);
    const auto primary = field<std::uint32_t>(bytes + 0x28);
    const auto secondary = field<std::uint32_t>(bytes + 0x2c);
    const auto records = 64ull + 4ull*count;
    const auto names_at = records + 36ull*count + 60ull*tags;
    if (!count || std::uint64_t(primary) + secondary != count || names_at >= size)
        throw std::runtime_error("Inconsistent SR2 rig table lengths");

    std::vector<BindBone> bones;
    bones.reserve(count);
    for (std::uint32_t i = 0; i < count; ++i) {
        const auto* record = bytes + static_cast<std::size_t>(records) + 36ull*i;
        auto name = name_at(bytes + static_cast<std::size_t>(names_at),
                            size - static_cast<std::size_t>(names_at), field<std::uint32_t>(record));
        auto parent = field<std::int32_t>(record + 28);
        bones.push_back({name, field<std::uint32_t>(bytes + 64 + 4ull*i), parent,
            {field<float>(record+4), field<float>(record+8), field<float>(record+12)},
            {field<float>(record+16), field<float>(record+20), field<float>(record+24)}});
    }
    return from_bind_bones(bones);
}

Rig from_bind_bones(std::span<const BindBone> bones) {
    Rig rig;
    std::array<bool, 21> mapped{};
    for (std::size_t i = 0; i < bones.size(); ++i) {
        const auto& bone = bones[i];
        const auto name = bone.name;
        const auto parent = bone.parent;
        if (parent < -1 || parent >= static_cast<std::int64_t>(i))
            throw std::runtime_error("Invalid parent in SR2 rig");
        auto part = body_part(name);
        if (part != -1 && mapped[part]) throw std::runtime_error("Duplicate body part in SR2 rig");
        if (part != -1) mapped[part] = true;
        if (part == 0) rig.hips = static_cast<std::int32_t>(i);
        rig.names.emplace_back(name);
        rig.name_hashes.push_back(bone.hash);
        rig.native_parents.push_back(parent);
        rig.parts.push_back(part);

        // Bone records contain the negative model-space bind position followed
        // by parent-local translation. Both descriptions must agree.
        const auto& p0 = bone.inverse_bind_position;
        const auto& p1 = bone.local_position;
        const float world[] = {-p0[0], -p0[2], -p0[1]};
        const float local[] = {p1[0], p1[2], p1[1]};
        for (int k = 0; k < 3; ++k) {
            const float p = parent >= 0 ? rig.bind_frames[7*parent + k] : 0.f;
            if (!std::isfinite(world[k]) || !std::isfinite(local[k]) ||
                std::abs(world[k] - (p + local[k])) > 0.001f)
                throw std::runtime_error("Inconsistent SR2 bind positions");
        }
        rig.bind_frames.insert(rig.bind_frames.end(), {world[0],world[1],world[2],0.f,0.f,0.f,1.f});
    }
    for (int required : {0,1,3,4,6,12,14,15,16,18,19,20}) {
        if (!mapped[required]) throw std::runtime_error("Unsupported humanoid bone names in SR2 rig");
    }
    constexpr std::string_view palm_names[2][3] = {
        {"L-Hand", "L-Finger2", "L-Finger3"}, {"R-Hand", "R-Finger2", "R-Finger3"}
    };
    for (int side = 0; side < 2; ++side) {
        for (int i = 0; i < 3; ++i) {
            const auto bone = std::find_if(rig.names.begin(), rig.names.end(),
                [&](const auto& name) { return same_name(name, palm_names[side][i]); });
            if (bone != rig.names.end())
                rig.palm_bones[side][i] = static_cast<int>(bone - rig.names.begin());
        }
    }
    rig.parents = rig.native_parents;
    const auto root = rig.native_parents[rig.hips];
    if (root >= 0 && same_name(rig.names[root], "Root")) {
        // Give the torso and root-mounted attachments a moving parent during
        // physics. Their original parent is retained for native pose writeback.
        for (std::size_t i = rig.hips + 1; i < rig.parents.size(); ++i)
            if (rig.native_parents[i] == root) rig.parents[i] = rig.hips;
    }
    return rig;
}

std::optional<std::array<float, 3>> palm_center(const Rig& rig, std::span<const float> frames,
                                                bool left) noexcept {
    if (frames.size() != 7 * rig.names.size())
        return std::nullopt;
    std::array<const float*, 3> points{};
    const auto& bones = rig.palm_bones[left ? 0 : 1];
    for (std::size_t i = 0; i < bones.size(); ++i) {
        if (bones[i] < 0 || static_cast<std::size_t>(bones[i]) >= rig.names.size())
            return std::nullopt;
        points[i] = frames.data() + 7 * bones[i];
    }
    std::array<float, 3> palm;
    for (int axis = 0; axis < 3; ++axis) {
        const float wrist = points[0][axis];
        palm[axis] = wrist + 0.25f * ((points[1][axis] - wrist) + (points[2][axis] - wrist));
        if (!std::isfinite(palm[axis]))
            return std::nullopt;
    }
    return palm;
}

Rig read_archive_rig(const std::filesystem::path& archive, std::string_view stem) {
    std::ifstream file(archive, std::ios::binary | std::ios::ate);
    if (!file) throw std::runtime_error("Cannot open the SR2 rig archive");
    const auto end = file.tellg();
    if (end < 0) throw std::runtime_error("Cannot get the SR2 archive size");
    const auto file_size = static_cast<std::uint64_t>(end);
    auto header = read_range(file, file_size, 0, 384);
    const auto u32 = [&](unsigned p) { return field<std::uint32_t>(&header[p]); };
    if (u32(0) != 0x51890ace || u32(4) != 4 || (u32(0x14c) & 1))
        throw std::runtime_error("Expected an uncompressed Saints Row 2 PC v4 archive");
    const auto count = u32(0x154), index_size = u32(0x15c);
    const auto names_size = u32(0x160), extensions_size = u32(0x164);
    if (28ull*count != index_size) throw std::runtime_error("Invalid SR2 archive index size");
    const auto names_at = 2048 + align_block(index_size);
    const auto ext_at = names_at + align_block(names_size);
    const auto payload_at = ext_at + align_block(extensions_size);
    auto index = read_range(file, file_size, 2048, index_size);
    auto names = read_range(file, file_size, names_at, names_size);
    auto extensions = read_range(file, file_size, ext_at, extensions_size);
    for (std::uint32_t i = 0; i < count; ++i) {
        const auto* row = index.data() + 28ull*i;
        if (!same_name(name_at(names.data(), names.size(), field<std::uint32_t>(row)), stem) ||
            !same_name(name_at(extensions.data(), extensions.size(), field<std::uint32_t>(row+4)), "rig_pc"))
            continue;
        if (field<std::int32_t>(row + 20) != -1) throw std::runtime_error("Compressed SR2 rig entry");
        auto asset = read_range(file, file_size, payload_at + field<std::uint32_t>(row+12),
                                field<std::uint32_t>(row+16));
        return parse_rig(asset.data(), asset.size());
    }
    throw std::runtime_error("SR2 character rig was not found in its archive");
}

void change_frame_basis(const float* source, float* destination) noexcept {
    const auto v = read3(source);
    const auto q = read4(source+3);
    write(destination, Vec3{v.x,v.z,v.y});
    // Reflection exchanges the two axes. A quaternion's vector is an axial
    // vector, so its three components also change sign.
    write(destination+3, Quat{-q.x,-q.z,-q.y,q.w});
}

bool from_sr2_transform(const float axes[9], const float position[3], float sdk_frame[7]) noexcept {
    if (!axes || !position || !sdk_frame ||
        !std::all_of(position, position+3, [](float v) { return std::isfinite(v); })) return false;
    float m[3][3];  // column, row
    for (int i = 0; i < 3; ++i) {
        const Vec3 v = read3(axes+3*i);
        const float squared = dot(v,v);
        if (!std::isfinite(squared) || squared < 1.e-12f) return false;
        write(m[i], v*(1.f/std::sqrt(squared)));
    }
    const float handedness = dot(cross(read3(m[0]),read3(m[1])),read3(m[2]));
    if (handedness < 0.999f) return false;
    const float trace = m[0][0]+m[1][1]+m[2][2];
    float q[4];
    if (trace > 0.f) {
        const float s = 2.f*std::sqrt(1.f+trace);
        q[0] = (m[1][2]-m[2][1])/s;
        q[1] = (m[2][0]-m[0][2])/s;
        q[2] = (m[0][1]-m[1][0])/s;
        q[3] = 0.25f*s;
    } else {
        int i = m[0][0] > m[1][1] ? 0 : 1;
        if (m[2][2] > m[i][i]) i = 2;
        const int j = (i+1)%3, k = (i+2)%3;
        const float s = 2.f*std::sqrt(1.f+m[i][i]-m[j][j]-m[k][k]);
        q[i] = 0.25f*s;
        q[j] = (m[i][j]+m[j][i])/s;
        q[k] = (m[i][k]+m[k][i])/s;
        q[3] = (m[j][k]-m[k][j])/s;
    }
    Quat rot = read4(q);
    if (!normalize(rot)) return false;
    float frame[7];
    write(frame, read3(position));
    write(frame+3, rot);
    change_frame_basis(frame, sdk_frame);
    return true;
}

bool to_sr2_transform(const float sdk_frame[7], float axes[9], float position[3]) noexcept {
    if (!sdk_frame || !axes || !position ||
        !std::all_of(sdk_frame, sdk_frame+7, [](float v) { return std::isfinite(v); })) return false;
    float sr2[7];
    change_frame_basis(sdk_frame, sr2);
    auto q = read4(sr2+3);
    if (!normalize(q)) return false;
    write(axes, rotate(q,{1.f,0.f,0.f}));
    write(axes+3, rotate(q,{0.f,1.f,0.f}));
    write(axes+6, rotate(q,{0.f,0.f,1.f}));
    write(position, read3(sr2));
    return true;
}

int proxy_part(const Rig& rig, std::int32_t native_start_bone) noexcept {
    if (native_start_bone < 0 || static_cast<std::size_t>(native_start_bone) >= rig.parts.size())
        return -1;
    if (rig.hips >= 0 && static_cast<std::size_t>(rig.hips) < rig.native_parents.size() &&
        native_start_bone == rig.native_parents[rig.hips]) return 0;
    return rig.parts[native_start_bone];
}

bool blend_rotation(const float from[4], const float to[4], float fraction, float result[4]) noexcept {
    const auto a = read4(from), b = read4(to);
    const float sign = a.x*b.x + a.y*b.y + a.z*b.z + a.w*b.w < 0.f ? -1.f : 1.f;
    Quat q{std::lerp(a.x, sign*b.x, fraction), std::lerp(a.y, sign*b.y, fraction),
           std::lerp(a.z, sign*b.z, fraction), std::lerp(a.w, sign*b.w, fraction)};
    if (!normalize(q)) return false;
    write(result, q);
    return true;
}

bool world_frames(const Rig& rig, const float* sdk_pose, std::size_t pose_floats,
                  std::int32_t hip_index, float* out, std::size_t frame_floats) noexcept {
    const auto count = rig.parents.size();
    if (!out || !sdk_pose || hip_index < 0 || hip_index != rig.hips ||
        static_cast<std::size_t>(hip_index) >= count || pose_floats != 4*count + 3 ||
        frame_floats != 7*count || rig.bind_frames.size() != frame_floats ||
        rig.native_parents.size() != count)
        return false;
    if (!std::all_of(sdk_pose, sdk_pose + pose_floats, [](float v) { return std::isfinite(v); }))
        return false;
    for (std::size_t i = 0; i < count; ++i) {
        auto parent = rig.parents[i];
        auto pos = read3(&rig.bind_frames[i*7]);
        auto rot = read4(sdk_pose + i*4);
        if (parent >= 0) {
            if (static_cast<std::size_t>(parent) >= i) return false;
            auto parent_rot = read4(out + parent*7 + 3);
            auto offset = pos - read3(&rig.bind_frames[parent*7]);
            pos = read3(out + parent*7) + rotate(parent_rot, offset);
            rot = compose(parent_rot, rot);
        } else if (parent != -1) return false;
        if (!normalize(rot)) return false;
        write(out + i*7, pos);
        write(out + i*7 + 3, rot);
    }
    const auto shift = read3(sdk_pose + count*4) - read3(out + hip_index*7);
    for (std::size_t i = 0; i < count; ++i) {
        auto* f = out + i*7;
        write(f, read3(f) + shift);
        change_frame_basis(f, f);
    }
    return true;
}

} // namespace sr2::pose
