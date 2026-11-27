#include "ragdoll_host.hpp"
#include "game_build.hpp"

#include <array>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

namespace sr2 {

void host_log(const char* message) noexcept {
    SYSTEMTIME now{};
    GetSystemTime(&now);
    char line[2048]{};
    std::snprintf(line, sizeof(line),
                  "%04u-%02u-%02uT%02u:%02u:%02u.%03uZ [%lu] %.1900s\r\n",
                  now.wYear, now.wMonth, now.wDay, now.wHour, now.wMinute, now.wSecond,
                  now.wMilliseconds, GetCurrentProcessId(), message);
    OutputDebugStringA(line);

    try {
        const DWORD size = GetEnvironmentVariableW(L"LOCALAPPDATA", nullptr, 0);
        if (size <= 1) {
            return;
        }
        std::wstring local_app_data(size, L'\0');
        const DWORD copied = GetEnvironmentVariableW(L"LOCALAPPDATA", local_app_data.data(), size);
        if (copied == 0 || copied >= size) {
            return;
        }
        local_app_data.resize(copied);
        const auto directory = std::filesystem::path(local_app_data) / L"SR2Delirium";
        std::error_code error;
        std::filesystem::create_directories(directory, error);
        if (!error) {
            std::ofstream(directory / L"host.log", std::ios::binary | std::ios::app) << line;
        }
    } catch (...) {
        // Debugger output is still available if the file cannot be created.
    }
}

void initialize_for_image(HMODULE game_image, const wchar_t* exe_path) noexcept {
    const HMODULE patch = GetModuleHandleW(L"DFEngine.dll");
    std::array<wchar_t, 32768> patch_path{};
    const DWORD size = patch ? GetModuleFileNameW(patch, patch_path.data(), static_cast<DWORD>(patch_path.size())) : 0;
    if (!size || size >= patch_path.size() || !GetProcAddress(patch, "CreateDFEngine") || !is_juiced_patch(patch_path.data())) {
        host_log("Juiced Patch is required. Choose Install with Juiced in setup. Delirium is inactive.");
        return;
    }
    switch (check_game_build(exe_path)) {
    case BuildCheck::original_steam:
        host_log("Waiting for Juiced's first-run Steam update. Finish its setup and launch the game again. Delirium is inactive.");
        return;
    case BuildCheck::unreadable:
        host_log("Unable to read the game executable. Ragdoll adapter initialization skipped.");
        return;
    case BuildCheck::different:
        host_log("Unsupported Saints Row 2 executable or physics layout. Ragdoll adapter initialization skipped.");
        return;
    case BuildCheck::supported:
        host_log("Recognized the loaded Juiced Patch and Saints Row 2 executable. Starting the ragdoll adapter.");
        break;
    }
    if (start_ragdolls(game_image)) {
        host_log("The game adapter registered its ragdoll callbacks.");
    } else {
        host_log("The game adapter declined activation.");
    }
}

}

namespace {

BOOL CALLBACK initialize(PINIT_ONCE, PVOID, PVOID*) {
    std::array<wchar_t, 32768> exe_path{};
    const HMODULE game_image = GetModuleHandleW(nullptr);
    const DWORD length = GetModuleFileNameW(game_image, exe_path.data(),
                                           static_cast<DWORD>(exe_path.size()));
    if (!game_image || length == 0 || length >= exe_path.size()) {
        sr2::host_log("Unable to resolve the running executable. Ragdoll adapter initialization skipped.");
        return TRUE;
    }
    sr2::initialize_for_image(game_image, exe_path.data());
    return TRUE;
}

}

// Ultimate ASI Loader invokes this export after loading the plugin.
extern "C" void __cdecl InitializeASI() noexcept {
    static INIT_ONCE once = INIT_ONCE_STATIC_INIT;
    InitOnceExecuteOnce(&once, initialize, nullptr, nullptr);
}
