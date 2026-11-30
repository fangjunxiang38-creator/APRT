#include "actions.hpp"

namespace robot
{
const ServoCommands& Actions::update(ActionRequest request)
{
    if (request == previous_)
    {
        return commands_;
    }
    previous_ = request;

    switch (request)
    {
        case ActionRequest::first_pair:
            commands_[0] = {ServoMode::move_to, 1650};
            commands_[1] = {ServoMode::move_to, 1350};
            break;

        case ActionRequest::second_pair:
            commands_[2] = {ServoMode::move_to, 1600};
            commands_[3] = {ServoMode::move_to, 1400};
            break;

        case ActionRequest::hold_first:
            commands_[0] = {};
            break;

        case ActionRequest::pause:
        default:
            commands_ = {};
            break;
    }

    return commands_;
}
} // namespace robot