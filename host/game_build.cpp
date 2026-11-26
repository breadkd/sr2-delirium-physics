#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <wincrypt.h>

#include <array>
#include "game_build.hpp"

namespace sr2 {
namespace {

// These Steam 1076239 executable files differ only in the PE large-address
// flag and checksum. Each complete file must match a known digest.
constexpr DWORD game_file_length = 12136448;
using Sha256 = std::array<BYTE, 32>;
constexpr Sha256 large_address_sha256 = {
    0x7d, 0x11, 0x99, 0x31, 0xc7, 0x35, 0x6a, 0x53,
    0x4f, 0x7a, 0x1b, 0x90, 0x3d, 0xd6, 0xf9, 0x20,
    0xe4, 0x17, 0x24, 0x9d, 0x12, 0x84, 0x38, 0xe9,
    0x39, 0xed, 0xb3, 0x5b, 0x0d, 0xc2, 0xf2, 0x44,
};
constexpr Sha256 standard_address_sha256 = {
    0x47, 0x3f, 0xa7, 0x1d, 0x11, 0xa9, 0x87, 0x31,
    0x65, 0xd0, 0xf5, 0x6c, 0xd8, 0x8a, 0xf4, 0x48,
    0xd0, 0xd4, 0x39, 0x81, 0x20, 0xc8, 0x3a, 0xc2,
    0x95, 0x47, 0x03, 0x3e, 0x80, 0xbe, 0xe4, 0x22,
};

}

BuildCheck check_game_build(const wchar_t* file_path) noexcept {
    const HANDLE file = CreateFileW(file_path, GENERIC_READ, FILE_SHARE_READ, nullptr,
                                    OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (file == INVALID_HANDLE_VALUE) {
        return BuildCheck::unreadable;
    }

    LARGE_INTEGER length{};
    if (!GetFileSizeEx(file, &length)) {
        CloseHandle(file);
        return BuildCheck::unreadable;
    }
    if (length.QuadPart != game_file_length) {
        CloseHandle(file);
        return BuildCheck::different;
    }

    const HANDLE mapping = CreateFileMappingW(file, nullptr, PAGE_READONLY, 0, 0, nullptr);
    CloseHandle(file);
    if (!mapping) {
        return BuildCheck::unreadable;
    }
    const auto* bytes = static_cast<const BYTE*>(MapViewOfFile(mapping, FILE_MAP_READ, 0, 0, 0));
    CloseHandle(mapping);
    if (!bytes) {
        return BuildCheck::unreadable;
    }

    Sha256 digest{};
    DWORD digest_size = static_cast<DWORD>(digest.size());
    const BOOL hashed = CryptHashCertificate2(L"SHA256", 0, nullptr, bytes, game_file_length,
                                              digest.data(), &digest_size);
    UnmapViewOfFile(bytes);
    if (!hashed || digest_size != digest.size()) {
        return BuildCheck::unreadable;
    }
    return digest == large_address_sha256 || digest == standard_address_sha256
               ? BuildCheck::supported : BuildCheck::different;
}

}
