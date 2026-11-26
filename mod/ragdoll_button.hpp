#pragma once
#include <cstdint>

namespace sr2 {
class RagdollKeyState {
  public:
    constexpr bool pressed(bool focused, std::uint16_t sample) noexcept {
        const bool down = (sample & 0x8000u) != 0;
        const bool tapped = (sample & 1u) != 0;
        const bool just_pressed = focused && focused_ && !held_ && (down || tapped);
        focused_ = focused;
        held_ = down;
        return just_pressed;
    }

  private:
    bool focused_{};
    bool held_{};
};
} // namespace sr2
