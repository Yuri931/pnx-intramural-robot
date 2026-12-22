#include "chassis.hpp"
#include "main.h"

#include "bsp_can.hpp"
#include "bsp_dwt.hpp"
#include "dji_manager.hpp"
#include "m2006.hpp"
#include "tuning.hpp"

#include <cmath>

namespace
{
using pnxtypes::status;

motor::dji::m2006 wheels[tuning::wheel_count]{};
// CAN 回调记录实际到达时间，避免线程被延迟时用循环次数低估反馈年龄。
uint32_t last_rx[tuning::wheel_count]{};
bool seen[tuning::wheel_count]{};
uint8_t active = 0; // 单轮台架测试
chassis::mode selected = chassis::mode::relax;
chassis::target requested{};

// volatile float debug_ref = 0.0f; // 目标速度，rad/s
// volatile float debug_fdb = 0.0f; // 实测速度，rad/s
// volatile float debug_out = 0.0f; // PID 输出，电流计数

volatile float debug_ref[tuning::wheel_count]{};
volatile float debug_fdb[tuning::wheel_count]{};
volatile float debug_out[tuning::wheel_count]{};
volatile float debug_current[tuning::wheel_count]{};

bool send(void*, uint8_t slot,
    const motor::dji::frame_t& frame) noexcept // 将一帧电控命令发到总线上
{
    if (slot != tuning::drive_slot)
    {
        return false;
    }
    return bsp::can::transmit(tuning::drive_bus, frame.id, frame.data, frame.length) == status::ok;
}

motor::dji::manager drivetrain{send};

void receive(bsp::can::handle, const bsp::can::rx_frame& frame) noexcept
{
    if (frame.id_kind != bsp::can::id_type::standard || frame.len != 8)
    {
        return;
    }
    if (frame.id < tuning::feedback_base || frame.id >= tuning::feedback_base + tuning::wheel_count)
    {
        return;
    }
    if (drivetrain.receive(tuning::drive_slot, static_cast<uint16_t>(frame.id), frame.data))
    {
        const auto i = frame.id - tuning::feedback_base;
        last_rx[i] = HAL_GetTick();
        seen[i] = true;
    }
}

void relax_all() noexcept
{
    for (auto& item : wheels)
    {
        if (item.motor_mode != motor::mode::relax)
        {
            item.speed_pid.clear();
        }
        item.motor_mode = motor::mode::relax;
        item.cmd.current = 0;
        item.cmd.velocity = 0.0f;
    }
}

void apply_bench() noexcept
{
    for (uint8_t i = 0; i < tuning::wheel_count; ++i)
    {
        auto& item = wheels[i];
        if (i != active)
        {
            item.motor_mode = motor::mode::relax;
            continue;
        }
        if (selected == chassis::mode::current)
        {
            item.motor_mode = motor::mode::current;
            item.cmd.current = static_cast<int16_t>(std::lround(requested.current));
        }
        else
        {
            item.motor_mode = motor::mode::vel;
            item.cmd.velocity = requested.velocity;
        }
    }
}

void apply_wheel() noexcept
{
    // 麦轮逆运动学：v 为轮心线速度，w 的系数是半长 + 半宽。
    const float rotation = requested.omega * (tuning::half_length + tuning::half_width);
    const float linear[tuning::wheel_count]{
        requested.vx - requested.vy - rotation,
        requested.vx + requested.vy + rotation,
        requested.vx + requested.vy - rotation,
        requested.vx - requested.vy + rotation,
    };
    for (uint8_t i = 0; i < tuning::wheel_count; ++i)
    {
        wheels[i].motor_mode = motor::mode::vel;
        wheels[i].cmd.velocity = tuning::direction[i] * linear[i] / tuning::wheel_radius;
    }
}
} // namespace

namespace chassis
{
status init() noexcept
{
    auto result =
        bsp::can::register_rx_callback(tuning::drive_bus, bsp::can::rx_callback::bind<receive>());
    if (result == status::ok)
    {
        result = bsp::can::init(tuning::drive_config);
    }
    if (result != status::ok)
    {
        return result;
    }

    const auto pid_mode = control::pid_mode::position | control::pid_mode::trapezoid_integral |
                          control::pid_mode::integral_limit;
    for (uint8_t i = 0; i < tuning::wheel_count; ++i)
    {
        auto& item = wheels[i];

        auto& pid = tuning::speed_pid[i];
        item.speed_pid.mode = pid_mode;
        item.speed_pid.max_out = pid.max_output;
        item.speed_pid.max_iout = pid.max_iout;
        item.speed_pid.tune(pid.kp, pid.ki, pid.kd);
        item.motor_mode = motor::mode::relax;
        if (!drivetrain.register_motor(item, tuning::drive_slot,
                static_cast<uint16_t>(tuning::feedback_base + i)))
        {
            return status::error;
        }
    }
    drivetrain.set_period(tuning::control_period_s);
    if (!drivetrain.set_tx_period(tuning::drive_slot, 0x200, tuning::tx_period_us))
    {
        return status::invalid_arg;
    }
    return status::ok;
}

void set(mode value) noexcept
{
    selected = value;
}

void select(uint8_t index) noexcept
{
    active = index < tuning::wheel_count ? index : 0;
}

void command(const target& value) noexcept
{
    requested = value;
}

bool measure(target& value, uint32_t max_age_ms) noexcept
{
    static_assert(tuning::wheel_count == 4);
    value = {};
    float v[4]{};
    bool ok = true;
    // 关中断只覆盖快照。四个速度已是轮侧 rad/s，不能再除 36。
    const auto mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = HAL_GetTick();
    for (uint8_t i = 0; i < 4; ++i)
    {
        v[i] = wheels[i].fdb.velocity;
        if (!seen[i] || now - last_rx[i] > max_age_ms ||
            wheels[i].motor_state != motor::state::online)
        {
            ok = false;
        }
    }
    __set_PRIMASK(mask);
    if (!ok)
    {
        return false;
    }
    for (uint8_t i = 0; i < 4; ++i)
    {
        v[i] *= tuning::direction[i] * tuning::wheel_radius;
    }
    const float k = tuning::half_length + tuning::half_width;
    value.vx = (v[0] + v[1] + v[2] + v[3]) * 0.25f;
    value.vy = (-v[0] + v[1] + v[2] - v[3]) * 0.25f;
    value.omega = (-v[0] + v[1] - v[2] + v[3]) * 0.25f / k;
    return true;
}

void update() noexcept
{
    if (selected == mode::wheel)
    {
        apply_wheel();
    }
    else if (selected == mode::current || selected == mode::velocity)
    {
        apply_bench();
    }
    else
    {
        relax_all();
    }

    drivetrain.update();

    const uint8_t watched = (selected == mode::wheel) ? 0 : active;
    // debug_ref = wheels[watched].speed_pid.ref;
    // debug_fdb = wheels[watched].fdb.velocity;
    // debug_out = wheels[watched].speed_pid.result;

    for (uint8_t i = 0; i < tuning::wheel_count; ++i)
    {
        debug_ref[i] = wheels[i].speed_pid.ref; // 给定轮速，rad/s
        debug_fdb[i] = wheels[i].fdb.velocity;  // 实际轮速，rad/s
        // debug_out[i] = wheels[i].speed_pid.result; // PID 输出，电流计数
        // debug_current[i] = wheels[i].fdb.current;  // 实际电流反馈，需先加字段
    }

    // 反馈超时的电机强制退到空转：断线、上电顺序错、电调没接上都表现为这里被清掉。
    for (auto& item : wheels)
    {
        if (item.motor_state != motor::state::online)
        {
            item.motor_mode = motor::mode::relax;
            item.speed_pid.clear();
            // manager 已经算过 output，单改 mode 不会让本次 CAN 帧归零。
            (void)item.update();
        }
    }
    drivetrain.transmit(static_cast<uint32_t>(bsp::dwt::timeline_us()));
}
} // namespace chassis
