#include "vehicle_contacts.hpp"
#include "hit_events.hpp"
#include <Windows.h>
#include <array>
#include <cmath>
#include <cstring>

namespace sr2::vehicle_contacts {
namespace {
using native::Object;
static_assert(sizeof(void*) == 4);

template <class T> T read(const void* address) noexcept {
    T value;
    std::memcpy(&value, address, sizeof(value));
    return value;
}

// Both native collectors and GeneralCollisionListener walk the hkpCdBody
// parent chain, then use hkpCollidable's signed owner offset on rigid entities.
Object rigid_body(Object shape) noexcept {
    if (!shape)
        return nullptr;
    while (const auto parent = read<Object>(shape + 0x0c))
        shape = parent;
    return read<unsigned char>(shape + 0x18) == 1 ? shape + read<signed char>(shape + 0x10) : nullptr;
}

std::uint32_t proxy_owner(Object body) noexcept {
    // Most world contacts are dynamic or static. Avoid taking the ownership
    // lock for those bodies; a keyframed body still needs an exact live match.
    return body && native::motion_type(body) == 6 ? hit_events::owned_keyframed_proxy(body) : 0;
}

std::uint32_t chassis_owner(Object body) noexcept {
    if (!body)
        return 0;
    const auto properties = read<Object>(body + 0x74);
    const int count = read<int>(body + 0x78);
    if (!properties)
        return 0;
    for (int index = 0; index < count; ++index) {
        const auto property = properties + 16 * index;
        if (read<unsigned>(property) != 1)
            continue;
        const auto owner = read<std::uint32_t>(property + 8);
        const auto vehicle = read<Object>(native::address(0x2149c64) + 16 * (owner & 0xfff));
        if (owner && vehicle && read<std::uint32_t>(vehicle + 0x44) == owner &&
            read<unsigned>(vehicle + 0x4c) == 5 && read<unsigned char>(vehicle + 0x84d8) == 1 &&
            read<Object>(vehicle + 0x554) == body)
            return owner;
        break;
    }
    return 0;
}

struct Pending {
    std::uint32_t owner{};
    Report report{};
};
// The low twelve bits uniquely address SR2's live object table. The full
// generation distinguishes an actor from a later occupant of the same slot.
std::array<Pending, 4096> pending{};
SRWLOCK report_lock = SRWLOCK_INIT;
enum class Source { chassis, wheel_ray, wheel_cast };

void record(std::uint32_t owner, Source source, std::uint32_t vehicle = 0, float speed = 0.f) noexcept {
    AcquireSRWLockExclusive(&report_lock);
    auto& row = pending[owner & 0xfff];
    if (row.owner != owner)
        row = {owner, {}};
    auto& report = row.report;
    switch (source) {
    case Source::chassis:
        ++report.chassis;
        if (!report.vehicle || speed > report.chassis_speed_mps) {
            report.vehicle = vehicle;
            report.chassis_speed_mps = speed;
        }
        break;
    case Source::wheel_ray: ++report.wheel_rays; break;
    case Source::wheel_cast: ++report.wheel_casts; break;
    }
    ReleaseSRWLockExclusive(&report_lock);
}

using Added = void(__thiscall*)(Object, Object);
using RayHit = void(__thiscall*)(Object, Object, Object);
using CastHit = void(__thiscall*)(Object, Object);
Added stock_added{};
RayHit stock_ray{};
CastHit stock_cast{};

void __fastcall contact_added(Object listener, void*, Object event) noexcept {
    stock_added(listener, event);
    // The game has dispatched its hit/damage handlers. hkpSimpleConstraintContactMgr
    // tests this same word after listeners for both manifold and time-of-impact hits.
    if (read<unsigned>(event + 0x20) != 0)
        return;
    const auto first = rigid_body(read<Object>(event));
    const auto second = rigid_body(read<Object>(event + 4));
    auto owner = proxy_owner(first);
    auto chassis = second;
    if (!owner) {
        owner = proxy_owner(second);
        chassis = first;
    }
    if (!owner)
        return;
    const auto vehicle = chassis_owner(chassis);
    if (!vehicle)
        return;
    const unsigned reject_contact = 1;
    std::memcpy(event + 0x20, &reject_contact, sizeof(reject_contact));
    const auto velocity = native::linear_velocity(chassis);
    record(owner, Source::chassis, vehicle,
           native::finite(velocity) ? std::hypot(velocity[0], velocity[1], velocity[2]) : 0.f);
}

void __fastcall wheel_ray_hit(Object collector, void*, Object shape, Object hit) noexcept {
    if (const auto owner = proxy_owner(rigid_body(shape))) {
        record(owner, Source::wheel_ray);
        return;
    }
    stock_ray(collector, shape, hit);
}

void __fastcall wheel_cast_hit(Object collector, void*, Object point) noexcept {
    // hkpCdPoint::m_cdBodyB is the candidate the stock linear collector tests.
    if (const auto owner = proxy_owner(rigid_body(read<Object>(point + 0x24)))) {
        record(owner, Source::wheel_cast);
        return;
    }
    stock_cast(collector, point);
}

// Each native wheel query constructs these two collectors on its own stack.
// Copy their RTTI prefix and destructor. Only wheel-local closest-hit methods
// change, so later road candidates can win the same query at their real depth.
using Table = std::array<const void*, 3>;
Table wheel_ray_table{}, wheel_cast_table{};
bool installed{};

struct Site {
    std::uintptr_t location, original;
    const void* replacement;
};
const std::array<Site, 3> sites{{
    {0xe18838, 0x70a730, contact_added},
    {0xb0055a, 0xe189ec, wheel_ray_table.data() + 1},
    {0xb00585, 0xe18a04, wheel_cast_table.data() + 1},
}};

bool patch(bool enable) noexcept {
    std::array<DWORD, sites.size()> protection{};
    std::size_t writable = 0;
    for (const auto& site : sites) {
        const auto location = native::address(site.location);
        const auto expected = enable ? native::address(site.original) : site.replacement;
        if (read<const void*>(location) != expected ||
            !VirtualProtect(location, sizeof(void*), PAGE_EXECUTE_READWRITE, &protection[writable]))
            break;
        ++writable;
    }
    const bool complete = writable == sites.size();
    if (complete) {
        for (const auto& site : sites) {
            const auto location = native::address(site.location);
            const auto value = enable ? site.replacement : native::address(site.original);
            std::memcpy(location, &value, sizeof(value));
            FlushInstructionCache(GetCurrentProcess(), location, sizeof(value));
        }
    }
    while (writable) {
        --writable;
        DWORD previous;
        VirtualProtect(native::address(sites[writable].location), sizeof(void*), protection[writable], &previous);
    }
    return complete;
}
} // namespace

bool supported() noexcept {
    if (installed)
        return true;
    for (const auto& site : sites)
        if (read<const void*>(native::address(site.location)) != native::address(site.original))
            return false;
    return std::memcmp(native::address(0xb00553), "\xc7\x84\x24\xb0\x00\x00\x00", 7) == 0 &&
           std::memcmp(native::address(0xb00581), "\xc7\x44\x24\x60", 4) == 0 &&
           std::memcmp(native::address(0xd49cca), "\x83\x7c\x24\x6c\x01", 5) == 0 &&
           read<Object>(native::address(0xe189ec)) == native::address(0x6f4d20) &&
           read<Object>(native::address(0xe189f0)) == native::address(0x6f4d70) &&
           read<Object>(native::address(0xe18a04)) == native::address(0x6f5050) &&
           read<Object>(native::address(0xe18a08)) == native::address(0x6f4ff0);
}

bool install() noexcept {
    if (installed)
        return true;
    if (!supported())
        return false;
    stock_added = reinterpret_cast<Added>(native::address(0x70a730));
    stock_ray = reinterpret_cast<RayHit>(native::address(0x6f4d20));
    stock_cast = reinterpret_cast<CastHit>(native::address(0x6f4ff0));
    wheel_ray_table = read<Table>(native::address(0xe189e8));
    wheel_cast_table = read<Table>(native::address(0xe18a00));
    wheel_ray_table[1] = wheel_ray_hit;
    wheel_cast_table[2] = wheel_cast_hit;
    installed = patch(true);
    return installed;
}

bool uninstall() noexcept {
    if (!installed)
        return true;
    if (!patch(false))
        return false;
    installed = false;
    AcquireSRWLockExclusive(&report_lock);
    pending.fill({});
    ReleaseSRWLockExclusive(&report_lock);
    return true;
}

bool take_report(std::uint32_t owner, Report& report) noexcept {
    report = {};
    if (!owner)
        return false;
    AcquireSRWLockExclusive(&report_lock);
    auto& row = pending[owner & 0xfff];
    const bool present = row.owner == owner;
    if (present) {
        report = row.report;
        row = {};
    }
    ReleaseSRWLockExclusive(&report_lock);
    return present;
}
} // namespace sr2::vehicle_contacts
