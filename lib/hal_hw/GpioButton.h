#pragma once
#include "IButton.h"

namespace fieldguard {

class GpioButton : public IButton {
public:
    explicit GpioButton(int pin);
    bool pressed() override;

private:
    int pin_;
};

}  // namespace fieldguard
