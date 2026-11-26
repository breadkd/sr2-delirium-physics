#pragma once

#include <cstdint>

namespace sr2::vehicle_contacts {

struct Report {
    std::uint32_t vehicle{};
    unsigned chassis{}, wheel_rays{}, wheel_casts{};
    float chassis_speed_mps{};
};

bool supported() noexcept;
bool install() noexcept;
bool uninstall() noexcept;
bool take_report(std::uint32_t owner, Report& report) noexcept;

} // namespace sr2::vehicle_contacts
