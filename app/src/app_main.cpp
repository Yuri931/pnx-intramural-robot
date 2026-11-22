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

const int8_t led_state = -1;

void run_control(ULONG)
{
    // 输入源二选一：DBUS 接收机走本文件的快照，PS2 手柄由 ps2_remote 模块自带线程。
    remotes::reading (*const read_input)(uint32_t&, bool&) =
        tuning::remote_use_ps2 ? ps2_remote::fetch : fetch;
    uint8_t bench = 0;
    bool last_button = false; // 底盘bench模式

    bool servo_mode = true;
    bool last_select = false; // 舵机测试模式

    chassis::mode now_mode = chassis::mode::relax;
    chassis::mode last_mode = chassis::mode::relax;

    for (;;)
    {
        uint32_t stamp = 0;
        bool valid = false;
        const auto remote = read_input(stamp, valid);
        const uint32_t now = HAL_GetTick();
        const bool online = valid && now - stamp <= user_config::remoter::offline_timeout_ms;
        const bool select_down = online && ((remote.buttons & ps2_remote::button_select) != 0);

        if (select_down && !last_select)
        {
            // 按一次 Select 在舵机测试模式和原底盘模式之间切换。
            servo_mode = !servo_mode;
        }
        last_select = select_down;

        now_mode = chassis::mode::relax;
        last_mode = now_mode;
        chassis::target target{};
        if (online && servo_mode)
        {
            for (const auto& output : tuning::servos)
            {
                if (servo::set_normalized(output, remote.wheel) != pnxtypes::status::ok)
                {
                    Error_Handler();
                    return;
                }
            }

            // 舵机测试时明确让底盘进入 relax，不改变底盘控制接口。
            bench = 0;
            now_mode = chassis::mode::relax;
            last_mode = now_mode;
            target = {};
            last_button = remote.button;
        }
        // else if (servo_mode)
        // {
        //     for (const auto& output : tuning::servos)
        //     {
        //         if (servo::set_pulse_width_us(output, 1000) != pnxtypes::status::ok)
        //         {
        //             Error_Handler();
        //             return;
        //         } // 现在下电的时候全是0°
        //         tx_thread_sleep(1000);
        //         if (servo::set_pulse_width_us(output, 1500) != pnxtypes::status::ok)
        //         {
        //             Error_Handler();
        //             return;
        //         }
        //         tx_thread_sleep(1000);
        //         // if (servo::set_pulse_width_us(output, 1600) != pnxtypes::status::ok)
        //         // {
        //         //     Error_Handler();
        //         //     return;
        //         // }
        //         // tx_thread_sleep(1000);
        //     }

        //     // 舵机测试时明确让底盘进入 relax，不改变底盘控制接口。
        //     bench = 0;
        //     mode = chassis::mode::relax;
        //     target = {};
        //     last_button = remote.button;
        // }
        else if (online && !servo_mode)
        {
            if ()
            {
                if (remote.left_sw == remotes::sw_state::mid) // 左位档位mid
                {
                    // 台架：按钮轮换待测电机，右拨杆选电流还是速度环。
                    if (remote.button && !last_button)
                    {
                        bench = static_cast<uint8_t>((bench + 1) % tuning::wheel_count); // 电机循环
                    }
                    mode = remote.right_sw == remotes::sw_state::low
                               ? chassis::mode::current // 右位选模式
                               : chassis::mode::velocity;
                    target.current = remote.wheel * tuning::bench_max_current;
                    target.velocity = remote.wheel * tuning::bench_max_velocity;
                }
                else if (remote.left_sw == remotes::sw_state::up)
                {
                    mode = chassis::mode::wheel;
                    target.vx = remote.right_x * tuning::body_max_velocity;
                    target.vy = remote.right_y * tuning::body_max_velocity;
                    target.omega = remote.left_x * tuning::body_max_omega;
                }
                else
                {
                    bench = 0; // 低档＝总停，下一次进台架从 1 号电机开始。
                }
            }
            last_button = remote.button;
        }

        chassis::select(bench);
        chassis::set(mode);
        chassis::command(target);
        chassis::update();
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
