#include "stair.hpp"

#include "ps2_remote.hpp"
#include "servo.hpp"
#include "tuning.hpp"

#include <algorithm>

namespace
{
constexpr uint8_t arm_count = 3;
constexpr uint8_t front_left = 0;
constexpr uint8_t front_right = 1;
constexpr uint8_t rear = 2;
static_assert(sizeof(tuning::stair_arms) / sizeof(tuning::stair_arms[0]) == arm_count);

enum class phase : uint8_t
{
    retract_start,
    press,
    hold_press,
    advance,
    rear_down,
    pull,
    retract_end,
};

stair::mode state = stair::mode::off;
float pulse_us[arm_count]{};
uint32_t last_tick_ms = 0;
bool tick_started = false;
phase current_phase = phase::retract_start;
uint32_t phase_started_ms = 0;
float auto_vx = 0.0f;
float auto_vx_goal = 0.0f;

float approach(float value, float goal, float delta) noexcept
{
    if (value < goal)
    {
        return std::min(value + delta, goal);
    }
    if (value > goal)
    {
        return std::max(value - delta, goal);
    }
    return value;
}

uint32_t to_us(float value) noexcept
{
    return static_cast<uint32_t>(value + 0.5f);
}

bool at_us(float value, uint32_t us) noexcept
{
    return value == static_cast<float>(us);
}

void publish_pulses() noexcept
{
    stair::debug.front_left_us = to_us(pulse_us[front_left]);
    stair::debug.front_right_us = to_us(pulse_us[front_right]);
    stair::debug.rear_us = to_us(pulse_us[rear]);

    uint8_t limits = 0;
    for (uint8_t i = 0; i < arm_count; ++i)
    {
        if (at_us(pulse_us[i], tuning::stair_arms[i].down_us))
        {
            limits = static_cast<uint8_t>(limits | (1U << i));
        }
    }
    stair::debug.down_limit = limits;
}

void publish_mode() noexcept
{
    stair::debug.mode = static_cast<uint8_t>(state);
}

void move_arm(uint8_t index, uint32_t goal_us, float delta) noexcept
{
    const float before = pulse_us[index];
    pulse_us[index] = approach(pulse_us[index], static_cast<float>(goal_us), delta);
    const uint32_t now_us = to_us(pulse_us[index]);
    if (now_us != to_us(before))
    {
        (void)servo::set_pulse_width_us(tuning::stair_arms[index].servo_cfg, now_us);
    }
}

bool all_home() noexcept
{
    for (uint8_t i = 0; i < arm_count; ++i)
    {
        if (!at_us(pulse_us[i], tuning::stair_arms[i].home_us))
        {
            return false;
        }
    }
    return true;
}

bool fronts_down() noexcept
{
    return at_us(pulse_us[front_left], tuning::stair_arms[front_left].down_us) &&
           at_us(pulse_us[front_right], tuning::stair_arms[front_right].down_us);
}

bool rear_down() noexcept
{
    return at_us(pulse_us[rear], tuning::stair_arms[rear].down_us);
}

bool tick_due(uint32_t now_ms, float& delta_s) noexcept
{
    if (!tick_started)
    {
        tick_started = true;
        last_tick_ms = now_ms;
        return false;
    }
    const uint32_t elapsed = now_ms - last_tick_ms;
    if (elapsed < tuning::stair.period_ms)
    {
        return false;
    }
    last_tick_ms = now_ms;
    delta_s = static_cast<float>(std::min<uint32_t>(elapsed, 100U)) / 1000.0f;
    return true;
}

void reset_runtime() noexcept
{
    tick_started = false;
    current_phase = phase::retract_start;
    phase_started_ms = 0;
    auto_vx = 0.0f;
    auto_vx_goal = 0.0f;
    stair::debug.step = 0;
}
} // namespace

namespace stair
{
volatile telemetry debug{};

pnxtypes::status init() noexcept
{
    for (uint8_t i = 0; i < arm_count; ++i)
    {
        const auto& cfg = tuning::stair_arms[i];
        auto result = servo::configure_timer(cfg.servo_cfg.timer, 20000U);
        if (result != pnxtypes::status::ok)
        {
            return result;
        }

        if (cfg.home_us < cfg.servo_cfg.min_pulse_us || cfg.home_us > cfg.servo_cfg.max_pulse_us ||
            cfg.down_us < cfg.servo_cfg.min_pulse_us || cfg.down_us > cfg.servo_cfg.max_pulse_us)
        {
            return pnxtypes::status::invalid_arg;
        }

        result = servo::start(cfg.servo_cfg, cfg.home_us);
        if (result != pnxtypes::status::ok)
        {
            return result;
        }
        pulse_us[i] = static_cast<float>(cfg.home_us);
    }

    state = mode::off;
    reset_runtime();
    publish_mode();
    publish_pulses();
    return pnxtypes::status::ok;
}

void enter_debug() noexcept
{
    state = mode::debug;
    reset_runtime();
    publish_mode();
}

void leave() noexcept
{
    state = mode::off;
    reset_runtime();
    publish_mode();
}

bool active() noexcept
{
    return state != mode::off;
}

bool automatic() noexcept
{
    return state == mode::automatic;
}

bool begin_auto(uint32_t now_ms) noexcept
{
    if (state == mode::off)
    {
        return false;
    }
    state = mode::automatic;
    reset_runtime();
    phase_started_ms = now_ms;
    publish_mode();
    return true;
}

void stop_auto() noexcept
{
    if (state == mode::automatic)
    {
        state = mode::debug;
    }
    reset_runtime();
    publish_mode();
}

void manual(uint16_t buttons, uint32_t now_ms) noexcept
{
    if (state != mode::debug)
    {
        return;
    }

    float delta_s = 0.0f;
    if (!tick_due(now_ms, delta_s))
    {
        return;
    }

    const float delta = tuning::stair.pulse_rate_us_per_s * delta_s;
    const bool up = (buttons & ps2_remote::button_circle) != 0;
    const bool front = (buttons & ps2_remote::button_l2) != 0;
    const bool small = (buttons & ps2_remote::button_r2) != 0;

    for (uint8_t i = 0; i < arm_count; ++i)
    {
        const auto& cfg = tuning::stair_arms[i];
        if (up)
        {
            move_arm(i, cfg.home_us, delta);
        }
        else if ((i == rear) ? small : front)
        {
            move_arm(i, cfg.down_us, delta);
        }
    }

    debug.step = 0;
    publish_pulses();
}

result update_auto(uint32_t now_ms, chassis::target& target) noexcept
{
    target = {};
    if (state != mode::automatic)
    {
        return result::done;
    }

    float delta_s = 0.0f;
    if (tick_due(now_ms, delta_s))
    {
        const float delta = tuning::stair.pulse_rate_us_per_s * delta_s;
        result outcome = result::running;

        switch (current_phase)
        {
            case phase::retract_start:
                for (uint8_t i = 0; i < arm_count; ++i)
                {
                    move_arm(i, tuning::stair_arms[i].home_us, delta);
                }
                auto_vx_goal = 0.0f;
                if (all_home())
                {
                    current_phase = phase::press;
                    phase_started_ms = now_ms;
                }
                else if (now_ms - phase_started_ms >= tuning::stair.retract_timeout_ms)
                {
                    outcome = result::failed;
                }
                break;

            case phase::press:
                move_arm(front_left, tuning::stair_arms[front_left].down_us, delta);
                move_arm(front_right, tuning::stair_arms[front_right].down_us, delta);
                move_arm(rear, tuning::stair_arms[rear].home_us, delta);
                auto_vx_goal = tuning::stair.climb_velocity;
                if (fronts_down())
                {
                    current_phase = phase::hold_press;
                    phase_started_ms = now_ms;
                }
                else if (now_ms - phase_started_ms >= tuning::stair.down_timeout_ms)
                {
                    outcome = result::failed;
                }
                break;

            case phase::hold_press:
                move_arm(front_left, tuning::stair_arms[front_left].down_us, delta);
                move_arm(front_right, tuning::stair_arms[front_right].down_us, delta);
                move_arm(rear, tuning::stair_arms[rear].home_us, delta);
                auto_vx_goal = tuning::stair.climb_velocity;
                if (now_ms - phase_started_ms >= tuning::stair.press_hold_ms)
                {
                    current_phase = phase::advance;
                    phase_started_ms = now_ms;
                }
                break;

            case phase::advance:
                move_arm(front_left, tuning::stair_arms[front_left].down_us, delta);
                move_arm(front_right, tuning::stair_arms[front_right].down_us, delta);
                move_arm(rear, tuning::stair_arms[rear].home_us, delta);
                auto_vx_goal = tuning::stair.climb_velocity;
                if (now_ms - phase_started_ms >= tuning::stair.advance_ms)
                {
                    current_phase = phase::rear_down;
                    phase_started_ms = now_ms;
                }
                break;

            case phase::rear_down:
                move_arm(rear, tuning::stair_arms[rear].down_us, delta);
                auto_vx_goal = tuning::stair.pull_velocity;
                if (rear_down())
                {
                    current_phase = phase::pull;
                    phase_started_ms = now_ms;
                }
                else if (now_ms - phase_started_ms >= tuning::stair.down_timeout_ms)
                {
                    outcome = result::failed;
                }
                break;

            case phase::pull:
                auto_vx_goal = tuning::stair.pull_velocity;
                if (now_ms - phase_started_ms >= tuning::stair.pull_ms)
                {
                    current_phase = phase::retract_end;
                    phase_started_ms = now_ms;
                }
                break;

            case phase::retract_end:
                move_arm(rear, tuning::stair_arms[rear].home_us, delta);
                if (at_us(pulse_us[rear], tuning::stair_arms[rear].home_us))
                {
                    move_arm(front_left, tuning::stair_arms[front_left].home_us, delta);
                    move_arm(front_right, tuning::stair_arms[front_right].home_us, delta);
                }
                auto_vx_goal = 0.0f;
                if (all_home())
                {
                    outcome = result::done;
                }
                else if (now_ms - phase_started_ms >= tuning::stair.retract_timeout_ms)
                {
                    outcome = result::failed;
                }
                break;

            default:
                outcome = result::failed;
                break;
        }

        debug.step = static_cast<uint8_t>(current_phase);
        publish_pulses();

        if (outcome != result::running)
        {
            return outcome;
        }
    }

    const float delta_v = tuning::stair.accel_mps2 * tuning::control_period_s;
    auto_vx = approach(auto_vx, auto_vx_goal, delta_v);
    target.vx = auto_vx;
    target.vy = 0.0f;
    target.omega = 0.0f;

    return result::running;
}
} // namespace stair