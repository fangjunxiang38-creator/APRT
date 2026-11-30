#include "mission.hpp"

#include "remoter.hpp"

namespace robot
{
bool Mission::allow_drive(const Remote& remote, bool chassis_ready)
{
    constexpr uint16_t r1_mask = 1U << 11;
    if (!chassis_ready || !remote.valid || !remotes::enabled())
    {
        disarm_drive();
        return false;
    }

    // 上电、失联或执行失败后，从有效输入重新确认 R1 已松开。
    if ((remote.buttons & r1_mask) == 0U)
    {
        r1_released_ = true;
        return false;
    }

    return r1_released_;
}

void Mission::disarm_drive()
{
    r1_released_ = false;
}

ActionRequest Mission::action_request(const Remote& remote, uint8_t value)
{
    if (!remote.valid || !remotes::enabled())
    {
        action_input_armed_ = false;
        return ActionRequest::pause;
    }

    const auto request = static_cast<ActionRequest>(value);
    switch (request)
    {
        case ActionRequest::pause:
            action_input_armed_ = true;
            return ActionRequest::pause;

        case ActionRequest::first_pair:
        case ActionRequest::second_pair:
        case ActionRequest::hold_first:
            return action_input_armed_ ? request : ActionRequest::pause;

        default:
            action_input_armed_ = false;
            return ActionRequest::pause;
    }
}

} // namespace robot
