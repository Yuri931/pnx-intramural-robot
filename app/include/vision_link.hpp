#pragma once

#include "crc.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

// v0.5 字节流。只有控制线程读写这些对象。中断不得直接调用 push 或 send。
namespace vision
{
struct speed
{
    float vx = 0;    // 前为正，m/s
    float vy = 0;    // 左为正，m/s
    float omega = 0; // 逆时针为正，rad/s
};

inline uint16_t get16(const uint8_t* p)
{
    return static_cast<uint16_t>(p[0] | (uint16_t(p[1]) << 8));
}

inline void put16(uint8_t* p, uint16_t v)
{
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
}

// F407 与测试用 x86 均为小端。避免把未对齐的 data 强转成 float*。
inline bool unpack(const uint8_t* p, speed& v)
{
    static_assert(sizeof(float) == 4);
    std::memcpy(&v.vx, p, 4);
    std::memcpy(&v.vy, p + 4, 4);
    std::memcpy(&v.omega, p + 8, 4);
    return std::isfinite(v.vx) && std::isfinite(v.vy) && std::isfinite(v.omega);
}

inline uint16_t quantize(float value, float scale)
{
    const float bounded = std::clamp(value * scale, -32768.0f, 32767.0f);
    return static_cast<uint16_t>(std::lround(bounded));
}

// 仅给本模块的定长消息调用。返回整帧长度，out 至少有 n + 9 字节。
inline unsigned encode(uint8_t* out, uint16_t id, uint8_t seq, const uint8_t* data, uint8_t n)
{
    out[0] = 0xA5;
    put16(out + 1, n);
    out[3] = seq;
    crc::append_crc8_checksum(out, 5);
    put16(out + 5, id);
    std::memcpy(out + 7, data, n);
    crc::append_crc16_checksum(out, n + 9);
    return n + 9;
}

struct decoder
{
    uint8_t buf[73]{};
    unsigned used = 0;
    uint32_t errors = 0;
    uint32_t last_byte = 0;

    // 回调只在双 CRC 通过后执行。错误时从缓存里寻找下一个可能的帧头。
    template <class Handler> void push(uint8_t byte, uint32_t stamp, Handler handle)
    {
        if (used && stamp - last_byte > 15)
        {
            used = 0;
            ++errors;
        }
        last_byte = stamp;
        buf[used++] = byte;
        while (used)
        {
            if (buf[0] == 0xA5)
            {
                if (used < 5)
                {
                    return;
                }
                const unsigned n = get16(buf + 1);
                if (n <= 64 && crc::verify_crc8_checksum(buf, 5))
                {
                    const unsigned total = 9 + n;
                    if (used < total)
                    {
                        return;
                    }
                    if (crc::verify_crc16_checksum(buf, total))
                    {
                        handle(get16(buf + 5), buf[3], buf + 7, n);
                        used -= total;
                        std::memmove(buf, buf + total, used);
                        continue;
                    }
                }
                ++errors;
            }
            --used;
            std::memmove(buf, buf + 1, used);
        }
    }
};

struct pending
{
    bool active = false;
    bool sent = false;
    uint8_t value = 0;
    uint8_t seq = 0;
    uint32_t stamp = 0;

    void set(uint8_t v)
    {
        active = true;
        sent = false;
        value = v;
    }

    void confirm(uint8_t s)
    {
        if (active && sent && seq == s)
        {
            active = false;
        }
    }
};

struct link
{
    pending mode{};
    pending event{};
    uint8_t next = 0;
    uint8_t acks[16]{};
    unsigned count = 0;
    uint32_t ack_overflow = 0;
    uint32_t retries = 0;
    uint32_t feedback_time = 0;

    void confirm(const uint8_t* data)
    {
        const auto id = get16(data);
        if (id == 0x11)
        {
            mode.confirm(data[2]);
        }
        if (id == 0x13)
        {
            event.confirm(data[2]);
        }
    }

    void acknowledge(uint8_t seq)
    {
        if (count < sizeof(acks))
        {
            acks[count++] = seq;
        }
        else
        {
            ++ack_overflow;
        }
    }

    // DMA 忙就保留待发状态。只有 BSP 真正接收一帧后才推进序号和重发计时。
    template <class Sender> void send(uint32_t now, const speed* measured, Sender submit)
    {
        uint8_t packet[15]{};
        if (count)
        {
            const uint8_t data[]{2, 0, acks[0]};
            const auto n = encode(packet, 0x12, next, data, 3);
            if (submit(packet, n))
            {
                ++next;
                --count;
                std::memmove(acks, acks + 1, count);
            }
            return;
        }

        // 先确认模式，再发该模式下的事件。状态更新后只重发最新值。
        pending& item = mode.active ? mode : event;
        if (item.active && (!item.sent || now - item.stamp >= 50))
        {
            const uint8_t seq = item.sent ? item.seq : next;
            const auto n = encode(packet, mode.active ? 0x11 : 0x13, seq, &item.value, 1);
            if (submit(packet, n))
            {
                if (item.sent)
                {
                    ++retries;
                }
                else
                {
                    item.sent = true;
                    item.seq = next++;
                }
                item.stamp = now;
            }
            return;
        }

        if (measured && now - feedback_time >= 33)
        {
            uint8_t data[6]{};
            put16(data, quantize(measured->vx, 10000));
            put16(data + 2, quantize(measured->vy, 10000));
            put16(data + 4, quantize(measured->omega, 1000));
            const auto n = encode(packet, 0x14, next, data, 6);
            if (submit(packet, n))
            {
                ++next;
                feedback_time = now;
            }
        }
    }
};
} // namespace vision
