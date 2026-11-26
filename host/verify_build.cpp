#include <cstdio>
#include <cwchar>
#include "game_build.hpp"

int wmain(int argc, wchar_t** argv) {
    if (argc != 2) {
        std::fwprintf(stderr, L"Usage: sr2_verify_build.exe <path to SR2_pc.exe>\n");
        return 2;
    }
    switch (sr2::check_game_build(argv[1])) {
    case sr2::BuildCheck::supported:
        std::puts("The executable matches the supported Saints Row 2 build.");
        return 0;
    case sr2::BuildCheck::different:
        std::puts("The executable checksum differs from the supported build.");
        return 1;
    case sr2::BuildCheck::unreadable:
        std::puts("The executable could not be read.");
        return 2;
    }
    return 2;
}
