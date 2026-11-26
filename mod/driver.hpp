#pragma once
#include <windows.h>
#include <cstddef>

namespace sr2 {
bool open_driver(HMODULE game);
void before_havok(float seconds) noexcept;
void after_havok(float seconds) noexcept;
bool keep_dead_npc_ragdoll(std::byte* human) noexcept;
void after_native_pose(std::byte* human) noexcept;
} // namespace sr2
