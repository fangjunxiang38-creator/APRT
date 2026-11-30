#pragma once

#include "status.hpp"
#include "types.hpp"

namespace robot::servo_control
{
struct ChannelState
{
    bool started = false;
    uint32_t pulse_us = 0;
    pnxtypes::status result = pnxtypes::status::ok;
};

using State = std::array<ChannelState, servo_count>;

void update(const ServoCommands& commands);
const State& state();
} // namespace robot::servo_control