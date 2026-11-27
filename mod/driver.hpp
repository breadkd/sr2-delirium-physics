#pragma once
#include <windows.h>
#include <cstddef>
#include "native_ragdoll.hpp"

namespace sr2 {
bool open_driver(HMODULE game);
bool can_retain_wounded_weapon() noexcept;
void before_havok(float seconds) noexcept;
void after_havok(float seconds) noexcept;
bool keep_dead_npc_ragdoll(std::byte* human) noexcept;
void after_native_pose(std::byte* human) noexcept;
void before_native_recovery(std::byte* human) noexcept;
native::GetupDecision on_native_getup(std::byte* human) noexcept;
bool hold_native_getup(std::byte* human) noexcept;
void sample_native_getup_target(std::byte* human) noexcept;
} // namespace sr2
