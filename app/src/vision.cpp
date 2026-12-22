#include "vision.hpp"
#include "bsp_usart.hpp"
#include "main.h"
#include "ps2_remote.hpp"
#include "user_config.hpp"

namespace vision
{
using pnxtypes::status;
exchange state{};
decoder parser{};
bool loaded = false;
uint32_t rx_errors = 0;
uint32_t tx_errors = 0;
uint32_t claw_errors = 0;

namespace
{
constexpr auto port = uart.instance;
static_assert(port != user_config::rfid_uart.instance, "RFID and vision need separate UARTs");
static_assert(!user_config::remoter_vt03_enabled || port != user_config::vt03_uart.instance,
    "Free the VT03 port first");

bool closed = false;
uint32_t closed_ms = 0;
bool first = true;

uint32_t claw_pulse_us = open_us;
uint32_t last_claw_move_ms = 0;
bool manual_closing = false;
constexpr uint32_t claw_step_us = 10;
constexpr uint32_t claw_step_period_ms = 16;

memory::buffer<96> dma_rx RAM_D1_BSS;

// 单生产者中断，单消费者控制线程。队列满则丢弃并使本轮自动控制失效。
struct chunk
{
    uint32_t stamp;
    unsigned size;
    uint8_t bytes[96];
};

constexpr unsigned slots = 8;
chunk queue[slots]{};
volatile unsigned head = 0;
volatile unsigned tail = 0;
volatile bool overflow = false;

void receive(bsp::usart::handle, uint8_t* data, uint32_t n)
{
    const unsigned next = (head + 1) % slots;
    if (next == tail || n > sizeof(queue[0].bytes))
    {
        overflow = true;
        return;
    }
    auto& part = queue[head];
    part.stamp = HAL_GetTick();
    part.size = n;
    std::memcpy(part.bytes, data, n);
    __DMB();
    head = next;
}

bool write_claw(uint32_t pulse)
{
    if (!claw_enabled || servo::set_pulse_width_us(claw, pulse) != status::ok)
    {
        ++claw_errors;
        return false;
    }
    return true;
}

bool release()
{
    closed = false;
    loaded = false;
    manual_closing = false;
    claw_pulse_us = open_us;
    return write_claw(open_us);
}

bool submit(const uint8_t* data, unsigned size)
{
    static bool busy = false;
    static uint32_t since = 0;
    const auto result = bsp::usart::transmit(port, data, size, 0);
    if (result == status::ok)
    {
        busy = false;
        return true;
    }
    const auto now = HAL_GetTick();
    if (!busy)
    {
        busy = true;
        since = now;
    }
    // 最长 15 字节约 1.3 ms，给调度和中断留余量。
    if (now - since > 10)
    {
        ++tx_errors;
        (void)bsp::usart::abort_tx(port);
        busy = false;
        if (state.automatic)
        {
            state.fail();
        }
    }
    return false;
}
} // namespace

status init() noexcept
{
    // CubeMX 的 USART1 初始为 921600。BSP 重新配置后才选择 DMA 模式。
    auto result = bsp::usart::configure(port, bsp::usart::line_config{115200});
    if (result == status::ok)
    {
        result = bsp::usart::init(uart, bsp::usart::mode::dma);
    }
    if (result == status::ok)
    {
        result =
            bsp::usart::start_rx_to_idle(port, dma_rx, bsp::usart::rx_callback::bind<receive>());
    }
    if (result == status::ok && claw_enabled)
    {
        result = servo::start(claw, open_us);
    }
    return result;
}

void manual_claw(uint16_t pressed, uint16_t held, uint32_t now) noexcept
{
    if (!claw_enabled)
    {
        return;
    }
    if (pressed & ps2_remote::button_cross)
    {
        (void)release();
    }
    else if (held & ps2_remote::button_triangle)
    {
        if (!manual_closing)
        {
            manual_closing = true;
            closed = false;
            loaded = false;
            last_claw_move_ms = now;
        }

        if (now - last_claw_move_ms >= claw_step_period_ms)
        {
            if (closed_us > open_us)
            {
                if (claw_pulse_us + claw_step_us < closed_us)
                {
                    claw_pulse_us += claw_step_us;
                }
                else
                {
                    claw_pulse_us = closed_us;
                }
            }
            else
            {
                if (claw_pulse_us > closed_us + claw_step_us)
                {
                    claw_pulse_us -= claw_step_us;
                }
                else
                {
                    claw_pulse_us = closed_us;
                }
            }

            last_claw_move_ms = now;
            closed = false;
            loaded = false;
            (void)write_claw(claw_pulse_us);
        }
    }
    else if (manual_closing)
    {
        manual_closing = false;
        closed = true;
        closed_ms = now;
        // 不重新写 PWM，保持松开三角键前的最后脉宽
    }
    else if (pressed & (ps2_remote::button_up | ps2_remote::button_down | ps2_remote::button_left |
                           ps2_remote::button_right))
    {
        loaded = false;
    }
    else if ((pressed & ps2_remote::button_square) && closed && now - closed_ms >= closing_ms)
    {
        loaded = true;
    }
}

bool update(bool automatic, chassis::mode& mode, chassis::target& target) noexcept
{
    const bool switching = first || automatic != state.automatic;
    first = false;
    unsigned end;
    bool lost;
    {
        TX_INTERRUPT_SAVE_AREA
        TX_DISABLE
        end = head;
        lost = overflow;
        overflow = false;
        if (switching || lost)
        {
            tail = end;
        }
        TX_RESTORE
    }
    const uint32_t now = HAL_GetTick();
    if (switching)
    {
        parser.used = 0;
        state.enter(automatic, loaded, now);
        loaded = false;
    }

    const bool failed = bsp::usart::rx_status(port) != status::ok;
    if (lost || failed)
    {
        parser.used = 0;
        ++rx_errors;
        if (automatic)
        {
            state.fail();
        }
        if (failed)
        {
            (void)bsp::usart::restart_rx(port);
        }
    }

    chassis::target actual{};
    const bool ok = chassis::measure(actual, can_timeout_ms);
    const speed measured{actual.vx, actual.vy, actual.omega};
    state.tick(now, ok, opening_ms); // 故障、速度超时，开爪判定

    // 只处理本周期开头已有的块，避免串口流量占满控制线程。
    while (tail != end)
    {
        const auto& part = queue[tail];
        if (!lost && !failed)
        {
            for (unsigned i = 0; i < part.size; ++i)
            {
                parser.push(part.bytes[i], part.stamp,
                    [&](uint16_t id, uint8_t seq, const uint8_t* data, unsigned n)
                    {
                        state.receive(id, seq, data, n, part.stamp, now, max_speed, max_spin,
                            release);
                    });
            }
        }
        __DMB();
        tail = (tail + 1) % slots;
    }

    // state.tx.send(now, ok ? &measured : nullptr, submit);
    constexpr bool speed_test = false;

    // 手动设置需要发送给视觉的模拟速度
    const speed test_speed{
        0.12f,  // vx，前进速度 m/s
        -0.23f, // vy，横移速度 m/s
        0.34f   // omega，旋转速度 rad/s
    };

    if (speed_test)
    {
        // 发送模拟速度
        state.tx.send(now, &test_speed, submit);
    }
    else
    {
        // 正常运行时发送真实编码器反馈
        state.tx.send(now, ok ? &measured : nullptr, submit);
    }

    if (automatic)
    {
        target = {};
        mode = chassis::mode::relax;
        if (state.driving())
        {
            mode = chassis::mode::wheel;
            target.vx = state.target.vx;
            target.vy = state.target.vy;
            target.omega = state.target.omega;
        }
    }
    return automatic;
}
} // namespace vision
