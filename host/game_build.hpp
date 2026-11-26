#pragma once

namespace sr2 {

enum class BuildCheck { supported, different, unreadable };

BuildCheck check_game_build(const wchar_t* file_path) noexcept;

}
