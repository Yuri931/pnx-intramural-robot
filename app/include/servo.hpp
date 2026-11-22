#pragma once

#include "bsp_pwm.hpp"

#include <cmath>
#include <cstdint>

namespace servo
{

enum class servo_role : uint8_t
{
    base,
    elbow,
    gripper,
    stair
};

struct config
{
    bsp::pwm::config timer;
    bsp::pwm::channel output;
    uint32_t min_pulse_us;
    uint32_t max_pulse_us;
    servo_role role;
};

inline pnxtypes::status configure_timer( // 设置定时器周期
    const bsp::pwm::config& timer, uint32_t period_us) noexcept
{
    return bsp::pwm::set_period_us(timer, period_us);
}

inline pnxtypes::status set_pulse_width_us( // 设置脉宽
    const config& output, uint32_t pulse_us) noexcept
{
    if (output.min_pulse_us > output.max_pulse_us || pulse_us < output.min_pulse_us ||
        pulse_us > output.max_pulse_us)
    {
        return pnxtypes::status::invalid_arg;
    }

    return bsp::pwm::set_pulse_width_us(output.timer, output.output, pulse_us);
}

inline pnxtypes::status set_normalized(const config& output, float value) noexcept
{
    if (!std::isfinite(value) || output.min_pulse_us > output.max_pulse_us)
    {
        return pnxtypes::status::invalid_arg;
    }

    if (value < -1.0f)
    {
        value = -1.0f;
    }
    else if (value > 1.0f)
    {
        value = 1.0f;
    }

    const uint32_t range_us = output.max_pulse_us - output.min_pulse_us;
    const float mapped = output.min_pulse_us + (value + 1.0f) * 0.5f * range_us;
    const auto pulse_us = static_cast<uint32_t>(mapped + 0.5f);

    return set_pulse_width_us(output, pulse_us);
}

inline pnxtypes::status start(const config& output, uint32_t initial_pulse_us) noexcept
{
    auto result = bsp::pwm::ready(output.timer, output.output);
    if (result != pnxtypes::status::ok)
    {
        return result;
    }

    result = set_pulse_width_us(output, initial_pulse_us);
    if (result != pnxtypes::status::ok)
    {
        return result;
    }

    return bsp::pwm::start(output.timer.instance, output.output);
}

inline pnxtypes::status stop(const config& output) noexcept
{
    return bsp::pwm::stop(output.timer.instance, output.output);
}
} // namespace servo