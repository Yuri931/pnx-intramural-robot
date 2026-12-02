#include "chassis.hpp"
#include "tuning.hpp"

#include "bsp_dwt.hpp"
#include "bsp_usart.hpp"
#include "main.h"
#include "memory.hpp"
#include "ps2_remote.hpp"
#include "remoter.hpp"
#include "tx_api.h"
#include "user_config.hpp"

#include "bsp_pwm.hpp"
#include "servo.hpp"
#include <algorithm>
#include "led.hpp"
#include "arm.hpp"
#include <cstring>

namespace
{
constexpr uint32_t remote_priority = 4;
constexpr uint32_t control_priority = 5;
constexpr ULONG remote_stack_size = 2048;
constexpr ULONG control_stack_size = 2048;
constexpr uint32_t pending_capacity = 128;
constexpr uint32_t window_capacity = remotes::dr16::frame_size * 2;

TX_THREAD remote_thread{};
TX_THREAD control_thread{};
alignas(8) uint8_t remote_stack[remote_stack_size]{};
alignas(8) uint8_t control_stack[control_stack_size]{};

memory::buffer<64> dr16_dma RAM_D1_BSS;
volatile uint8_t pending[pending_capacity]{};
volatile uint32_t pending_count = 0;

remotes::reading snapshot{};
uint32_t snapshot_ms = 0;
bool snapshot_valid = false;

void collect(bsp::usart::handle, uint8_t* bytes, uint32_t size) noexcept
{
    if (bytes == nullptr || size > pending_capacity - pending_count)
    {
        return;
    }
    for (uint32_t i = 0; i < size; ++i)
    {
        pending[pending_count++] = bytes[i];
    }
}

void publish(const remotes::reading& value, uint32_t now) noexcept
{
    TX_INTERRUPT_SAVE_AREA
    TX_DISABLE
    snapshot = value;
    snapshot_ms = now;
    snapshot_valid = true;
    TX_RESTORE
}

remotes::reading fetch(uint32_t& now, bool& valid) noexcept
{
    TX_INTERRUPT_SAVE_AREA
    TX_DISABLE
    const auto value = snapshot;
    now = snapshot_ms;
    valid = snapshot_valid;
    TX_RESTORE
    return value;
}

constexpr uint8_t servo_count =
    static_cast<uint8_t>(sizeof(tuning::servos) / sizeof(tuning::servos[0]));

// LED 只在"该亮/该灭"变化时才写一次：WS2812 是阻塞 SPI，
// 1 kHz 循环里每帧写会拖垮控制周期。
struct led_state
{
    chassis::mode stage = chassis::mode::relax;
    bool lit = false;
    bool valid = false;
};

void show_stage(chassis::mode value) noexcept; 
void update_led(led_state& state, chassis::mode stage, bool steady, uint32_t now) noexcept
{
    // steady = 整臂模式：常亮；否则以 250 ms 半周期闪。
    const bool want = steady || (((now / 250U) % 2U) == 0U);

    if (state.valid && state.stage == stage && state.lit == want)
    {
        return;
    }

    state.stage = stage;
    state.lit = want;
    state.valid = true;

    if (want)
    {
        show_stage(stage);
    }
    else
    {
        (void)led::all_off();
    }
}



bool solve_and_write(float x, float y, arm::pose& out) noexcept
{
    const float r = std::sqrt(x * x + y * y);
    if (r > tuning::arm.reach_max_mm || r < tuning::arm.reach_min_mm)
    {
        return false;
    }

    if (!arm::inverse(x, y, tuning::arm.l1_mm, tuning::arm.l3_mm, tuning::arm.c_rad,
            tuning::arm.elbow_up, out))
    {
        return false;
    }

    if (servo::set_angle(tuning::servos[0], out.q1) != pnxtypes::status::ok)
    {
        return false;
    }
    return servo::set_angle(tuning::servos[1], out.theta2) == pnxtypes::status::ok;
}

pnxtypes::status init_servos() noexcept
{
    for (const auto& output : tuning::servos)
    {
        if (output.role == servo::servo_role::gripper)
        {
            const auto result = servo::start(output, 1000);
            if (result != pnxtypes::status::ok)
            {
                return result;
            }
        }
        else if (output.role == servo::servo_role::base)
        {
            const uint32_t center_us = (output.min_pulse_us + output.max_pulse_us) / 2;
            const auto result = servo::start(output, center_us);
            if (result != pnxtypes::status::ok)
            {
                return result;
            }
        }
        else if (output.role == servo::servo_role::elbow)
        {
            const uint32_t center_us = (output.min_pulse_us + output.max_pulse_us) / 2;
            const auto result = servo::start(output, center_us);
            if (result != pnxtypes::status::ok)
            {
                return result;
            }
        }
        else
        {
            return pnxtypes::status::invalid_arg;
        }
    }
    return pnxtypes::status::ok;
}

// DBUS 没有帧头，只能滑动找 18 字节的合法帧：解码器会检查五个通道落在 1024±660、
// 两个开关不为 0，错位窗口几乎必然被拒。

void run_remote(ULONG)
{
    using pnxtypes::status;
    const auto port = user_config::dr16_uart.instance;
    auto result = bsp::usart::configure(port, user_config::dr16_line);
    if (result == status::ok)
    {
        // 遥控接收口只有 RX DMA（C 板是 USART3），发送走阻塞模式即可。
        const auto method =
            user_config::dr16_uart.dma.tx ? bsp::usart::mode::dma : bsp::usart::mode::block;
        result = bsp::usart::init(user_config::dr16_uart, method);
    }
    if (result == status::ok)
    {
        result =
            bsp::usart::start_rx_to_idle(port, dr16_dma, bsp::usart::rx_callback::bind<collect>());
    }
    if (result != status::ok)
    {
        return; // 串口没起来：不再发布新帧，控制线程按失联处理。
    }

    uint8_t window[window_capacity]{};
    uint32_t length = 0;
    for (;;)
    {
        uint8_t bytes[pending_capacity]{};
        uint32_t count = 0;
        {
            TX_INTERRUPT_SAVE_AREA
            TX_DISABLE
            count = pending_count;
            for (uint32_t i = 0; i < count; ++i)
            {
                bytes[i] = pending[i];
            }
            pending_count = 0;
            TX_RESTORE
        }

        uint8_t scratch[window_capacity + pending_capacity]{};
        std::memcpy(scratch, window, length);
        std::memcpy(scratch + length, bytes, count);
        uint32_t total = length + count;
        uint32_t offset = 0;
        while (total - offset >= remotes::dr16::frame_size)
        {
            remotes::reading decoded{};
            if (remotes::dr16::decode(scratch + offset, remotes::dr16::frame_size, decoded) ==
                status::ok)
            {
                publish(decoded, HAL_GetTick());
                offset += remotes::dr16::frame_size;
            }
            else
            {
                ++offset;
            }
        }
        length = total - offset;
        std::memcpy(window, scratch + offset, length);
        tx_thread_sleep(1);
    }
}


void show_stage(chassis::mode value) noexcept
{
    switch (value)
    {
        case chassis::mode::current: // 台架速度环
        {
            (void)led::on(led::color::blue);
            break;
        }

        case chassis::mode::velocity: // 台架（velocity 在此兼作“台架”标记）
        {

            (void)led::on(led::color::blue);
            break;
        }
        case chassis::mode::wheel: // 整车
        {
            (void)led::on(led::color::green);
            break;
        }
        case chassis::mode::relax: // relax
            (void)led::on(led::color::white);
            break;
        default:
        {
            (void)led::on(led::color::red);
            break;
        }
    }
}

void run_control(ULONG)
{
    // 输入源二选一：DBUS 接收机走本文件的快照，PS2 手柄由 ps2_remote 模块自带线程。
    remotes::reading (*const read_input)(uint32_t&, bool&) =
        tuning::remote_use_ps2 ? ps2_remote::fetch : fetch;

    uint8_t bench = 0;
    chassis::mode latched = chassis::mode::relax;

    // 机械臂：整臂 / 单舵机
    bool whole_arm = true;
    uint8_t arm_index = 0;

    float arm_x = tuning::arm.x0_mm;
    float arm_y = tuning::arm.y0_mm;
    arm::pose pose{};
    bool have_pose = false;
    float joint_angle[servo_count]{tuning::servos[0].zero_angle_rad,
        tuning::servos[1].zero_angle_rad};

    uint16_t last_buttons = 0;
    led_state ui{};

    update_led(ui, latched, whole_arm, HAL_GetTick());

    for (;;)
    {
        uint32_t stamp = 0;
        bool valid = false;
        const auto remote = read_input(stamp, valid); // remote读数
        const uint32_t now = HAL_GetTick();
        const bool online = valid && now - stamp <= user_config::remoter::offline_timeout_ms;
        const uint16_t buttons = online ? remote.buttons : 0;
        const uint16_t pressed = static_cast<uint16_t>(buttons & ~last_buttons); // 新按下的

        // ── 底盘：L1 循环 relax -> 台架 -> 整车 -> relax ────────────────────
        if ((pressed & ps2_remote::button_l1) != 0)
        {
            latched = (latched == chassis::mode::relax)      ? chassis::mode::velocity
                      : (latched == chassis::mode::velocity) ? chassis::mode::wheel
                                                             : chassis::mode::relax;
            bench = 0;
        }

        // ── 台架：L2 切换待测电机 ──────────────────────────────────────────
        if ((pressed & ps2_remote::button_l2) != 0 && latched == chassis::mode::velocity)
        {
            bench = static_cast<uint8_t>((bench + 1) % tuning::wheel_count);
        }

        // ── 机械臂：R1 切整臂/单舵机，R2 单舵机模式下换舵机 ────────────────
        if ((pressed & ps2_remote::button_r1) != 0)
        {
            whole_arm = !whole_arm;

            // 进单舵机模式时接管当前姿态，否则第一下会把臂拽回中位。
            if (!whole_arm && have_pose)
            {
                joint_angle[0] = pose.q1;
                joint_angle[1] = pose.theta2;
            }
        }

        if ((pressed & ps2_remote::button_r2) != 0 && !whole_arm)
        {
            arm_index = static_cast<uint8_t>((arm_index + 1) % servo_count);
        }

        // ── 底盘指令 ──────────────────────────────────────────────────────
        chassis::mode now_mode = chassis::mode::relax;
        chassis::target target{};

        if (online && latched != chassis::mode::relax)
        {
            if (latched == chassis::mode::velocity) // 台架：速度环
            {
                now_mode = chassis::mode::velocity;
                target.velocity = remote.wheel * tuning::bench_max_velocity;
            }
            else // 整车：麦轮解算
            {
                now_mode = chassis::mode::wheel;
                target.vx = remote.right_x * tuning::body_max_velocity;
                target.vy = remote.right_y * tuning::body_max_velocity;
                target.omega = remote.left_x * tuning::body_max_omega;
            }
        }

        // ── 机械臂：与底盘模式正交，始终响应 ──────────────────────────────
        if (online)
        {
            const bool up = (pressed & ps2_remote::button_up) != 0;
            const bool down = (pressed & ps2_remote::button_down) != 0;
            const bool left = (pressed & ps2_remote::button_left) != 0;
            const bool right = (pressed & ps2_remote::button_right) != 0;

            if (whole_arm)
            {
                float nx = arm_x;
                float ny = arm_y;
                bool moved = false;
                const float step = tuning::arm.step_mm;

                if (up) //////！！！这里要加最大限制
                {
                    ny += step;
                    moved = true;
                }
                if (down)
                {
                    ny -= step;
                    moved = true;
                }
                if (left)
                {
                    nx -= step;
                    moved = true;
                }
                if (right)
                {
                    nx += step;
                    moved = true;
                }

                arm::pose solved{};
                if (moved && solve_and_write(nx, ny, solved))
                {
                    arm_x = nx; // 更新arm_x，arm_y，pose，have_pose全局数据
                    arm_y = ny;
                    pose = solved;
                    have_pose = true;
                }
                // 解不出：目标不推进，臂停在原地等下一帧。
            }
            else
            {
                const float step = tuning::calib_step_deg * 0.01745329f;
                bool jogged = false;

                if (up)
                {
                    joint_angle[arm_index] += step;
                    jogged = true;
                }
                if (down)
                {
                    joint_angle[arm_index] -= step;
                    jogged = true;
                }

                if (jogged)
                {
                    (void)servo::set_angle(tuning::servos[arm_index], joint_angle[arm_index]);
                }
            }
        }

        update_led(ui, latched, whole_arm, now);

        chassis::select(bench);
        chassis::set(now_mode);
        chassis::command(target);
        chassis::update();
        last_buttons = buttons;
        tx_thread_sleep(1);
    }
}
} // namespace

extern "C" void app_start()
{
    (void)bsp::dwt::init();
    if (chassis::init() != pnxtypes::status::ok)
    {
        Error_Handler();
        return;
    }

    if (init_servos() != pnxtypes::status::ok) // 初始化给的是中位
    {
        Error_Handler();
        return;
    }
    // 输入设备二选一：PS2 手柄（模块自带采集线程）或 DBUS 接收机（本文件跑 UART 线程）。
    if (tuning::remote_use_ps2)
    {
        if (ps2_remote::start(remote_priority) != pnxtypes::status::ok)
        {
            Error_Handler();
            return;
        }
    }
    else if (tx_thread_create(&remote_thread, const_cast<CHAR*>("remote"), run_remote, 0,
                 remote_stack, sizeof(remote_stack), remote_priority, remote_priority,
                 TX_NO_TIME_SLICE, TX_AUTO_START) != TX_SUCCESS) // PS2 手柄线程
    {
        Error_Handler();
        return;
    }
    if (tx_thread_create(&control_thread, const_cast<CHAR*>("chassis"), run_control, 0,
            control_stack, sizeof(control_stack), control_priority, control_priority,
            TX_NO_TIME_SLICE, TX_AUTO_START) != TX_SUCCESS)
    {
        Error_Handler();
    }
}
