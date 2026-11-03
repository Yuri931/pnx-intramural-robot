#pragma once

#include "status.hpp"

#include <cstdint>

namespace chassis
{
enum class mode : uint8_t
{
    relax,    // 四个电机全部空转，输出恒为 0
    current,  // 台架：单个电机开环电流
    velocity, // 台架：单个电机速度环
    wheel,    // 整车：麦轮速度环
};

struct target // 由上层下发的给定，整车模式下是车体速度，台架模式下是单轮电流或轮速
{
    float current = 0.0f;  // mode::current，C610 计数 -10000..10000
    float velocity = 0.0f; // mode::velocity，轮速 rad/s
    float vx = 0.0f;       // mode::wheel，车体系 m/s
    float vy = 0.0f;       // mode::wheel，车体系 m/s
    float omega = 0.0f;    // mode::wheel，rad/s
};

{
    float current = 0.0f;  // mode::current，C610 计数 -10000..10000
    float velocity = 0.0f; // mode::velocity，轮速 rad/s
    float vx = 0.0f;       // mode::wheel，车体系 m/s
    float vy = 0.0f;       // mode::wheel，车体系 m/s
    float omega = 0.0f;    // mode::wheel，rad/s
};

// 注册四个 C610 并启动 FDCAN2；在 ThreadX 初始化后调用一次。
pnxtypes::status init() noexcept;

// 依次调用：先选模式、选台架电机、下指令，最后 update()。
void set(mode value) noexcept;
void select(uint8_t index) noexcept;
void command(const target& value) noexcept;

// 1 kHz 调用：按当前模式下发给定、跑速度环 PID、发送 0x200 控制帧。
void update() noexcept;
} // namespace chassis
