#pragma once

#include "actions.hpp"
#include "types.hpp"

namespace robot
{
class Mission
{
public:
    bool allow_drive(const Remote& remote, bool chassis_ready);
    void disarm_drive();
    ActionRequest action_request(const Remote& remote, uint8_t value);

private:
    bool r1_released_ = false;
    bool action_input_armed_ = false;
};
} // namespace robot