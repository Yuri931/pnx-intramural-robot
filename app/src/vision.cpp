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

void manual_claw(uint16_t pressed, uint32_t now) noexcept
{
    if (!claw_enabled)
    {
        return;
    }
    if (pressed & ps2_remote::button_cross)
    {
        (void)release();
    }
    else if (pressed & ps2_remote::button_triangle)
    {
        loaded = false;
        closed = write_claw(closed_us);
        closed_ms = now;
    }
    else if (pressed & (ps2_remote::button_up | ps2_remote::button_down | ps2_remote::button_left |
                           ps2_remote::button_right))
    {
        // 确认后再动机械臂，释放点可能变化，需要重新确认；
        loaded = false;
    }
    else if ((pressed & ps2_remote::button_select) && closed && now - closed_ms >= closing_ms)
    {
        // 无夹持传感器，必须由操作手在进区前确认物体和投放姿态。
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
    state.tick(now, ok, opening_ms);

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

    state.tx.send(now, ok ? &measured : nullptr, submit);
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
