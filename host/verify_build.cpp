#include <cstdio>
#include <cwchar>
#include "game_build.hpp"

int wmain(int argc, wchar_t** argv) {
    if (argc == 3 && std::wcscmp(argv[1], L"--juiced") == 0) {
        if (sr2::is_juiced_patch(argv[2])) {
            std::puts("Recognized Juiced Patch.");
            return 0;
        }
        std::puts("Juiced Patch is required. Choose Install with Juiced in setup.");
        return 1;
    }
    if (argc != 2) {
        std::fwprintf(stderr, L"Usage: sr2_verify_build.exe <SR2_pc.exe> or --juiced <DFEngine.dll>\n");
        return 2;
    }
    switch (sr2::check_game_build(argv[1])) {
    case sr2::BuildCheck::original_steam:
        std::puts("Original Steam game recognized. Complete Juiced's first-run update before playing with Delirium.");
        return 0;
    case sr2::BuildCheck::supported:
        std::puts("Recognized the Saints Row 2 PC 1.2 physics build.");
        return 0;
    case sr2::BuildCheck::different:
        std::puts("This executable does not match the supported Saints Row 2 PC 1.2 physics layout.");
        return 1;
    case sr2::BuildCheck::unreadable:
        std::puts("The executable could not be read.");
        return 2;
    }
    return 2;
}
