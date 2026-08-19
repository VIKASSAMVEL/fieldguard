#pragma once
#include "IButton.h"

namespace fieldguard {

class FakeButton : public IButton {
public:
    bool pressed() override { return is_pressed; }
    bool is_pressed = false;
};

}  // namespace fieldguard
