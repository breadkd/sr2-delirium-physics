#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <wincrypt.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include "game_build.hpp"

namespace sr2 {
namespace {

using Digest = std::array<BYTE, 32>;

constexpr Digest steam_retail = {
    0xe2,0x01,0x56,0xa0,0x8a,0xce,0x80,0x2e,0x16,0xae,0x43,0x7d,0xb5,0x2c,0xdf,0x08,
    0x70,0x64,0x98,0x04,0xf3,0x6d,0xe5,0x43,0xfb,0xca,0x83,0xbf,0x85,0x79,0xcf,0xe8
};
constexpr Digest physics_digest = {
    0x20,0x4e,0xce,0xf2,0x84,0xfa,0xdc,0x95,0x70,0x7e,0x2a,0x59,0x92,0x03,0x57,0x21,
    0xb9,0xa5,0x3a,0x5c,0xb1,0xbb,0x64,0x97,0x97,0x55,0xc3,0x6e,0x4c,0x3c,0x12,0xe7
};
constexpr BYTE final_debug_id[] = {
    'R','S','D','S',0x9a,0xda,0x2d,0x0a,0xe0,0x3b,0x55,0x4e,0xa9,0xb7,0x2f,0xe1,
    0x03,0xe2,0x2b,0x89,0xaf,0x00,0x00,0x00
};

bool hash_is(const BYTE* bytes, DWORD size, const Digest& expected) noexcept {
    Digest result{};
    DWORD used = static_cast<DWORD>(result.size());
    return CryptHashCertificate2(L"SHA256", 0, nullptr, bytes, size, result.data(), &used)
        && used == result.size() && result == expected;
}

bool inside(std::size_t offset, std::size_t count, std::size_t length) noexcept {
    return offset <= length && count <= length - offset;
}

bool compatible_image(const BYTE* bytes, DWORD length) noexcept {
    if (length < sizeof(IMAGE_DOS_HEADER)) return false;
    IMAGE_DOS_HEADER dos{};
    std::memcpy(&dos, bytes, sizeof(dos));
    auto nt = static_cast<std::size_t>(dos.e_lfanew);
    if (dos.e_magic != IMAGE_DOS_SIGNATURE || !inside(nt, sizeof(IMAGE_NT_HEADERS32), length)) return false;
    IMAGE_NT_HEADERS32 pe{};
    std::memcpy(&pe, bytes + nt, sizeof(pe));
    const auto& file = pe.FileHeader;
    if (pe.Signature != IMAGE_NT_SIGNATURE || file.Machine != IMAGE_FILE_MACHINE_I386 ||
        file.TimeDateStamp != 0x49904c37 || file.SizeOfOptionalHeader != sizeof(IMAGE_OPTIONAL_HEADER32) ||
        pe.OptionalHeader.Magic != IMAGE_NT_OPTIONAL_HDR32_MAGIC || pe.OptionalHeader.ImageBase != 0x400000 ||
        pe.OptionalHeader.SizeOfImage < 0x3158000 || file.NumberOfSections > 32) return false;
    const auto table = nt + sizeof(pe);
    if (!inside(table, file.NumberOfSections * sizeof(IMAGE_SECTION_HEADER), length)) return false;
    IMAGE_SECTION_HEADER code{}, constants{}, globals{};
    for (unsigned i = 0; i < file.NumberOfSections; ++i) {
        IMAGE_SECTION_HEADER section{};
        std::memcpy(&section, bytes + table + i * sizeof(section), sizeof(section));
        if (!inside(section.PointerToRawData, section.SizeOfRawData, length)) return false;
        if (!std::memcmp(section.Name, ".text\0\0\0", 8)) code = section;
        if (!std::memcmp(section.Name, ".rdata\0\0", 8)) constants = section;
        if (!std::memcmp(section.Name, ".data\0\0\0", 8)) globals = section;
    }
    if (code.VirtualAddress != 0x1000 || code.Misc.VirtualSize < 0x9b6000 ||
        constants.VirtualAddress != 0x9b8000 || globals.VirtualAddress != 0xa80000 ||
        globals.Misc.VirtualSize < 0x2626000) return false;
    constexpr DWORD debug_offset = 0xa66940 - 0x9b8000;
    if (!inside(debug_offset, sizeof(final_debug_id), constants.SizeOfRawData) ||
        std::memcmp(bytes + constants.PointerToRawData + debug_offset, final_debug_id, sizeof(final_debug_id))) return false;

    // Identify the game's final physics, recovery, skeleton and vehicle routines by content.
    // Storefront-specific renderer changes and PE header flags fall outside these regions.
    struct Span { DWORD rva; DWORD size; };
    constexpr Span ranges[] = {{0x2f9000,0x2000}, {0x316000,0x4000}, {0x56f000,0x1000},
                               {0x59a000,0x1000}, {0x5a4000,0x7000}, {0x6e4000,0x1000}};
    std::array<BYTE, 0x10000> sample{};
    std::size_t used = 0;
    for (const Span range : ranges) {
        const DWORD offset = range.rva - code.VirtualAddress;
        if (!inside(offset, range.size, code.SizeOfRawData) || !inside(used, range.size, sample.size())) return false;
        std::memcpy(sample.data() + used, bytes + code.PointerToRawData + offset, range.size);
        used += range.size;
    }
    return used == sample.size() && hash_is(sample.data(), static_cast<DWORD>(used), physics_digest);
}

BuildCheck game_image(const BYTE* bytes, DWORD length) noexcept {
    if (length == 12480512 && hash_is(bytes, length, steam_retail)) return BuildCheck::original_steam;
    return compatible_image(bytes, length) ? BuildCheck::supported : BuildCheck::different;
}

template <std::size_t N>
bool contains_string(const BYTE* bytes, DWORD length, const char (&value)[N]) noexcept {
    return std::search(bytes, bytes + length, value, value + N) != bytes + length;
}

BuildCheck juiced_image(const BYTE* bytes, DWORD length) noexcept {
    IMAGE_DOS_HEADER dos{};
    if (length < sizeof(dos)) return BuildCheck::different;
    std::memcpy(&dos, bytes, sizeof(dos));
    const auto nt = static_cast<std::size_t>(dos.e_lfanew);
    if (dos.e_magic != IMAGE_DOS_SIGNATURE || !inside(nt, sizeof(IMAGE_NT_HEADERS32), length)) return BuildCheck::different;
    IMAGE_NT_HEADERS32 pe{};
    std::memcpy(&pe, bytes + nt, sizeof(pe));
    // Retail SR2 also ships DFEngine.dll and exports CreateDFEngine. Juiced adds
    // its INI and Lua entry point. Check the actual module, independently of its name.
    if (pe.Signature != IMAGE_NT_SIGNATURE || pe.FileHeader.Machine != IMAGE_FILE_MACHINE_I386 ||
        !(pe.FileHeader.Characteristics & IMAGE_FILE_DLL) || pe.OptionalHeader.Magic != IMAGE_NT_OPTIONAL_HDR32_MAGIC ||
        !contains_string(bytes, length, "CreateDFEngine") || !contains_string(bytes, length, "JuicedCall") ||
        !contains_string(bytes, length, "juiced.ini")) return BuildCheck::different;
    return BuildCheck::supported;
}

using Classifier = BuildCheck (*)(const BYTE*, DWORD) noexcept;
BuildCheck check_file(const wchar_t* file_path, Classifier classify) noexcept {
    const HANDLE file = CreateFileW(file_path, GENERIC_READ, FILE_SHARE_READ, nullptr,
                                    OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (file == INVALID_HANDLE_VALUE) return BuildCheck::unreadable;
    LARGE_INTEGER length{};
    if (!GetFileSizeEx(file, &length)) { CloseHandle(file); return BuildCheck::unreadable; }
    if (length.QuadPart < 1024 || length.QuadPart > 128 * 1024 * 1024) { CloseHandle(file); return BuildCheck::different; }
    const HANDLE mapping = CreateFileMappingW(file, nullptr, PAGE_READONLY, 0, 0, nullptr);
    CloseHandle(file);
    if (!mapping) return BuildCheck::unreadable;
    const auto* bytes = static_cast<const BYTE*>(MapViewOfFile(mapping, FILE_MAP_READ, 0, 0, 0));
    CloseHandle(mapping);
    if (!bytes) return BuildCheck::unreadable;
    const auto result = classify(bytes, static_cast<DWORD>(length.QuadPart));
    UnmapViewOfFile(bytes);
    return result;
}
}

BuildCheck check_game_build(const wchar_t* file_path) noexcept {
    return check_file(file_path, game_image);
}

bool is_juiced_patch(const wchar_t* file_path) noexcept {
    return check_file(file_path, juiced_image) == BuildCheck::supported;
}

}
