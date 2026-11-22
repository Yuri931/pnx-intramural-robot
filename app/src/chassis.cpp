#include "chassis.hpp"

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
uint8_t active = 0; // 单轮台架测试
chassis::mode selected = chassis::mode::relax;
chassis::target requested{};

volatile float debug_ref = 0.0f; // 目标速度，rad/s
volatile float debug_fdb = 0.0f; // 实测速度，rad/s
volatile float debug_out = 0.0f; // PID 输出，电流计数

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
    // 中断上下文写入反馈，1 kHz 线程只读同一批 32 字节对齐的标量，不需要额外加锁；
    // 编码器累加只在中断里做，避免多写入者。
    (void)drivetrain.receive(tuning::drive_slot, static_cast<uint16_t>(frame.id & 0x7FFU),
        frame.data);
}

void relax_all() noexcept
{
    for (auto& item : wheels)
    {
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
        item.speed_pid.mode = pid_mode;
        item.speed_pid.max_out = tuning::speed_max_output;
        item.speed_pid.max_iout = tuning::speed_max_iout;
        item.speed_pid.tune(tuning::speed_kp, tuning::speed_ki, tuning::speed_kd);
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
    debug_ref = wheels[watched].speed_pid.ref;
    debug_fdb = wheels[watched].fdb.velocity;
    debug_out = wheels[watched].speed_pid.result;
    // 反馈超时的电机强制退到空转：断线、上电顺序错、电调没接上都表现为这里被清掉。
    for (auto& item : wheels)
    {
        if (item.motor_state != motor::state::online)
        {
            item.motor_mode = motor::mode::relax;
        }
    }
    drivetrain.transmit(static_cast<uint32_t>(bsp::dwt::timeline_us()));
}
} // namespace chassis
