#pragma once

namespace sr2 {

enum class BuildCheck { supported, original_steam, different, unreadable };

BuildCheck check_game_build(const wchar_t* file_path) noexcept;
bool is_juiced_patch(const wchar_t* file_path) noexcept;

}
