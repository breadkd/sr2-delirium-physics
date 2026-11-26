#pragma once

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

namespace sr2 {

// The game adapter returns true after it has registered its ragdoll callbacks.
// It must leave native ragdolls usable if registration fails.
bool start_ragdolls(HMODULE game_image) noexcept;

// A UTF-8 line in %LOCALAPPDATA%\SR2Delirium\host.log and the debugger output.
void host_log(const char* message) noexcept;

}
