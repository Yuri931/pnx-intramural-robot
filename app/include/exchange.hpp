#pragma once

#include "vision_link.hpp"

namespace vision
{
// 一次 RFID 自动区间最多放一次。速度闭环仍由 chassis::update 执行。
struct exchange
{
    link tx{};
    speed target{};
    bool automatic = false;
    bool fault = false;
    bool stopped = false;
    bool ready = false;
    bool opening = false;
    bool done = false;
    bool have_action = false;
    uint8_t last_action = 0;
    uint8_t last_seq = 0;
    uint32_t start_ms = 0;
    uint32_t open_ms = 0;
    uint32_t speed_ms = 0;
    bool live = false;
    bool timed_out = false;
    uint32_t timeouts = 0;
    uint32_t valid_speeds = 0;
    uint32_t rejected = 0;
    uint32_t duplicates = 0;
    uint32_t invalid = 0;

    void enter(bool automatic_now, bool loaded, uint32_t now)
    {
        automatic = automatic_now;
        start_ms = now;
        fault = false;
        stopped = false;
        ready = automatic && loaded;
        opening = false;
        done = false;
        live = false;
        timed_out = false;
        have_action = false;
        target = {};
        tx.mode.set(automatic ? 1 : 0);
        tx.event = {};
        if (automatic)
        {
            tx.event.set(ready ? 1 : 2);
        }
    }

    void fail()
    {
        if (!fault)
        {
            fault = true;
            ready = false;
            live = false;
            target = {};
            tx.mode.set(2);
            tx.event.set(2);
        }
    }

    // 只有有效速度帧能喂狗。收到全零是有效命令，仍然闭环控零速。
    void tick(uint32_t now, bool motors_ok, uint32_t opening_ms)
    {
        if (!automatic || fault)
        {
            return;
        }

        // 仅限无 CAN、无底盘动力的串口联调
        constexpr bool uart_test = true;

        if (!uart_test && (!motors_ok || now - start_ms >= 60000))
        {
            fail();
            return;
        }
        // if (!motors_ok || now - start_ms >= 60000)
        // {
        //     fail();
        //     return;
        // }
        if (!timed_out && now - (live ? speed_ms : start_ms) > 100)
        {
            ++timeouts;
            timed_out = true;
            live = false;
            target = {};
        }
        if (opening && now - open_ms >= opening_ms)
        {
            opening = false;
            done = true;
            tx.event.set(3);
        }
    }

    bool driving() const
    {
        return automatic && !fault && live && !tx.mode.active;
    }

    // now 与 stamp 分别是处理和 DMA 到达时刻。open() 只写一次 PWM，绝不等待。
    template <class Open>
    void receive(uint16_t id, uint8_t seq, const uint8_t* data, unsigned n, uint32_t stamp,
        uint32_t now, float vmax, float wmax, Open open)
    {
        if (id == 3 && n == 3)
        {
            tx.confirm(data);
            return;
        }
        if (id == 1 && n == 12)
        {
            speed v{};
            if (!unpack(data, v) || std::fabs(v.vx) > 5 || std::fabs(v.vy) > 5 ||
                std::fabs(v.omega) > 20 || now - stamp > 100)
            {
                ++invalid;
                return;
            }
            ++valid_speeds;
            if (!automatic || fault || tx.mode.active)
            {
                return;
            }
            const float norm = std::sqrt(v.vx * v.vx + v.vy * v.vy);
            if (norm > vmax)
            {
                const float scale = vmax / norm;
                v.vx *= scale;
                v.vy *= scale;
            }
            v.omega = std::clamp(v.omega, -wmax, wmax);
            speed_ms = stamp;
            timed_out = false;
            live = true;
            target = stopped ? speed{} : v;
            return;
        }
        if (id != 2 || n != 1 || (data[0] != 1 && data[0] != 2))
        {
            return;
        }
        // ACK 只表示收到了。拒绝过的动作也要去重，避免重发时意外生效。
        tx.acknowledge(seq);
        if (have_action && last_seq == seq && last_action == data[0])
        {
            ++duplicates;
            return;
        }
        have_action = true;
        last_seq = seq;
        last_action = data[0];
        if (!automatic || fault)
        {
            ++rejected;
            return;
        }
        if (data[0] == 2)
        {
            // v0.5 没定义解除停止，本版锁到下次切模式。零速帧不会解锁。
            stopped = true;
            target = {};
            ready = false;
            if (!opening && !done)
            {
                tx.event.set(2);
            }
            return;
        }
        if (!driving() || stopped || !ready || tx.event.active || now - stamp > 50 ||
            now - speed_ms > 100)
        {
            ++rejected;
            if (!done && !opening)
            {
                ready = false;
                tx.event.set(2);
            }
            return;
        }
        ready = false;
        if (!open())
        {
            fail();
            return;
        }
        opening = true;
        open_ms = now;
        // 保持跟随。后续继续接收视觉速度，不在松爪瞬间刹车。
    }
};
} // namespace vision
