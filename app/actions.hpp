#pragma once

#include "types.hpp"

namespace robot
{
enum class ActionRequest : uint8_t
{
    pause = 0,
    first_pair = 1,
    second_pair = 2,
    hold_first = 3
};

class Actions
{
public:
    const ServoCommands& update(ActionRequest request);

private:
    ServoCommands commands_{};
    ActionRequest previous_ = ActionRequest::pause;
};
} // namespace robot