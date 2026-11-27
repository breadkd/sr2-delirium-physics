#include "standing_handoff.hpp"
#include "render_pose.hpp"
#include "standing_pose.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <utility>
#include <vector>

namespace sr2::standing_handoff {
namespace {
using native::Object;
constexpr float duration = .24f;

template<class T> T field(Object object, unsigned offset) noexcept {
    T value;
    std::memcpy(&value, object + offset, sizeof(value));
    return value;
}

struct Skeleton {
    Object animation{}, asset{}, binds{};
    int handle{-1};
    unsigned bones{};
    bool operator==(const Skeleton&) const = default;
};

struct Palette {
    Object layout{}, model{}, skin{};
    std::size_t bytes{};
    bool operator==(const Palette&) const = default;
};

Skeleton skeleton(Object human, Palette& palette) noexcept {
    const auto animation = field<Object>(human, 0x5e0);
    if (!animation) return {};
    const int handle = field<int>(animation, 0);
    if (handle < 0) return {};
    const auto rig = native::address(0x340d240) + (handle % 190) * 0x5e8;
    const auto asset = field<Object>(rig, 0x18), layout = field<Object>(rig, 0x228);
    const auto model = field<Object>(rig, 4), skin = field<Object>(rig, 0);
    if (!asset || !layout || !model || !skin || model == skin) return {};
    const auto binds = field<Object>(asset, 0x38);
    const int count = field<int>(layout, 4), total = field<int>(asset, 0x24);
    if (!binds || count <= 0 || count > total || total > 128) return {};
    palette = {layout, model, skin, 48u * static_cast<std::size_t>(count)};
    return {animation, asset, binds, handle, static_cast<unsigned>(total)};
}

struct Handoff {
    std::uint32_t owner{};
    Object human{};
    Skeleton skeleton{};
    pose::Rig rig;
    pose::StandingPose blend;
    std::vector<float> source, target;
    Palette published{};
    std::vector<std::byte> native_bytes, displayed_bytes;
    float elapsed{}, first_draw{};
    bool started{};
};

// The native pool slot can immediately belong to a new person while the
// former occupant is already walking. Index each short transition by owner.
std::vector<Handoff> handoffs;

bool standing(const Handoff& h) noexcept {
    return native::human_for_owner(h.owner) == h.human && native::npc(h.human) &&
           native::animated_on_foot(h.human) && !native::dead({h.owner, h.human});
}

void copy_palette(const Palette& p, std::vector<std::byte>& bytes) noexcept {
    std::memcpy(bytes.data(), p.model, p.bytes);
    std::memcpy(bytes.data() + p.bytes, p.skin, p.bytes);
}

void restore_if_unchanged(Handoff& h, const Palette& p) noexcept {
    // SR2 can reuse the same evaluated palette twice. Preserve its real
    // animation as the next target instead of applying our correction twice.
    if (p == h.published && p.bytes &&
        !std::memcmp(p.model, h.displayed_bytes.data(), p.bytes) &&
        !std::memcmp(p.skin, h.displayed_bytes.data() + p.bytes, p.bytes)) {
        std::memcpy(p.model, h.native_bytes.data(), p.bytes);
        std::memcpy(p.skin, h.native_bytes.data() + p.bytes, p.bytes);
    }
    h.published = {};
}

bool draw(Handoff& h, const Palette& palette) {
    restore_if_unchanged(h, palette);
    if (!native::sample_skeleton({h.owner, h.human}, h.rig, h.target)) return false;
    for (std::size_t i = 0; i < h.target.size(); i += 7)
        pose::change_frame_basis(h.target.data() + i, h.target.data() + i);
    if (!h.started) {
        if (!h.blend.begin(h.rig, h.source, h.target)) return false;
        // Normally the first locomotion draw follows in the same game frame.
        // A culled actor that reappears later rejoins the original deadline.
        h.first_draw = std::min(h.elapsed, 1.f / 30.f);
        h.started = true;
    }
    const float progress = (h.elapsed - h.first_draw) / duration;
    if (!h.blend.sample(h.target, progress, h.target)) return false;
    copy_palette(palette, h.native_bytes);
    pose::RenderMetrics metrics;
    if (!pose::write_render_pose(native::address(0x400000), h.human, h.target, metrics, {},
                                 pose::RenderState::standing_handoff)) return false;
    copy_palette(palette, h.displayed_bytes);
    h.published = palette;
    return true;
}
} // namespace

void begin(unsigned index, const native::Ragdoll& doll, const pose::Rig& rig,
           std::span<const float> last_native_world, native::Vec offset) noexcept {
    if (index >= 12 || !doll.human || native::human_for_owner(doll.owner) != doll.human) return;
    std::erase_if(handoffs, [&](const Handoff& h) { return h.human == doll.human || h.owner == doll.owner; });
    Palette palette;
    const auto signature = skeleton(doll.human, palette);
    if (!signature.asset || !native::finite(offset) || rig.names.size() != signature.bones ||
        last_native_world.size() != rig.names.size() * 7) return;
    try {
        Handoff h;
        h.owner = doll.owner;
        h.human = doll.human;
        h.skeleton = signature;
        h.rig = rig;
        h.source.assign(last_native_world.begin(), last_native_world.end());
        for (std::size_t i = 0; i < h.source.size(); i += 7)
            for (int k = 0; k < 3; ++k) h.source[i + k] += offset[k];
        h.target.resize(h.source.size());
        h.native_bytes.resize(2 * 48 * rig.names.size());
        h.displayed_bytes.resize(h.native_bytes.size());
        handoffs.push_back(std::move(h));
    } catch (...) {
        // Native locomotion is already active and owns this NPC on allocation failure.
    }
}

void advance(float seconds) noexcept {
    if (handoffs.empty()) return;
    const float step = std::isfinite(seconds) && seconds > 0.f ? seconds : 0.f;
    std::erase_if(handoffs, [step](Handoff& h) {
        Palette palette;
        if (!standing(h) || skeleton(h.human, palette) != h.skeleton) return true;
        restore_if_unchanged(h, palette);
        h.elapsed += step;
        return h.elapsed - h.first_draw >= duration;
    });
}

void render(Object human) noexcept {
    const auto entry = std::find_if(handoffs.begin(), handoffs.end(),
                                    [human](const Handoff& h) { return h.human == human; });
    if (entry == handoffs.end()) return;
    Palette palette;
    try {
        if (standing(*entry) && skeleton(human, palette) == entry->skeleton && draw(*entry, palette)) return;
    } catch (...) {}
    handoffs.erase(entry);
}

void clear() noexcept { handoffs.clear(); }
} // namespace sr2::standing_handoff
