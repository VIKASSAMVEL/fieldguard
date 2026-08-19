#pragma once

namespace fieldguard {

class IButton {
public:
    virtual ~IButton() = default;
    virtual bool pressed() = 0;
};

}  // namespace fieldguard
