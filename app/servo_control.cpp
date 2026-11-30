#include "servo_control.hpp"

#include "bsp_pwm.hpp"
#include "main.h"
#include "robot_pins.hpp"
#include "user_config.hpp"

#include <algorithm>
#include <iterator>

namespace robot::servo_control
{
namespace
{
namespace cfg = user_config::robot::servo;
using pnxtypes::status;

constexpr auto& timer = user_config::servo_timer;
constexpr auto& channels = user_config::servo_channels;
static_assert(std::size(channels) == servo_count);

constexpr uint32_t update_ms = 20;
constexpr float step_us = cfg::rate_us_s * update_ms / 1000.0f;

State outputs{};
std::array<float, servo_count> position_us{};
uint32_t last_update_ms = 0;
bool timer_prepared = false;
status timer_result = status::ok;

status prepare_timer()
{
    for (const auto channel : channels)
    {
        const auto result = bsp::pwm::set_pulse_width_us(timer, channel, 0);
        if (result != status::ok)
        {
            return result;
        }
    }

    board::latch_servo_pulses(timer);
    return status::ok;
}

void update_channel(std::size_t i, const ServoCommand& command)
{
    auto& output = outputs[i];
    if (command.mode == ServoMode::hold || output.result != status::ok)
    {
        return;
    }

    const auto channel = channels[i];
    if (!output.started)
    {
        output.result = bsp::pwm::start(timer.instance, channel);
        if (output.result != status::ok)
        {
            return;
        }

        output.started = true;
        output.result = bsp::pwm::set_pulse_width_us(timer, channel, cfg::home_us);
        if (output.result == status::ok)
        {
            output.pulse_us = cfg::home_us;
            position_us[i] = static_cast<float>(cfg::home_us);
        }
        return;
    }

    const auto bounded = std::clamp(command.target_us, cfg::min_us, cfg::max_us);
    const float target = static_cast<float>(bounded);
    const float next = position_us[i] + std::clamp(target - position_us[i], -step_us, step_us);
    const auto pulse = static_cast<uint32_t>(next + 0.5f);

    if (pulse != output.pulse_us)
    {
        output.result = bsp::pwm::set_pulse_width_us(timer, channel, pulse);
        if (output.result != status::ok)
        {
            return;
        }
        output.pulse_us = pulse;
    }

    position_us[i] = next;
}
} // namespace

void update(const ServoCommands& commands)
{
    if constexpr (timer.instance == bsp::pwm::handle::none)
    {
        return;
    }

    if (timer_result != status::ok)
    {
        return;
    }

    const uint32_t now = HAL_GetTick();
    if (uint32_t(now - last_update_ms) < update_ms)
    {
        return;
    }
    last_update_ms = now;

    if (!timer_prepared)
    {
        const bool requested = std::any_of(commands.begin(), commands.end(),
            [](const ServoCommand& cmd)
            {
                return cmd.mode == ServoMode::move_to;
            });
        if (!requested)
        {
            return;
        }

        timer_result = prepare_timer();
        if (timer_result != status::ok)
        {
            for (auto& output : outputs)
            {
                output.result = timer_result;
            }
            return;
        }
        timer_prepared = true;
    }

    for (std::size_t i = 0; i < commands.size(); ++i)
    {
        update_channel(i, commands[i]);
    }
}

const State& state()
{
    return outputs;
}
} // namespace robot::servo_control