#pragma once

#include "chassis.hpp"
#include "status.hpp"

#include <cstdint>

namespace stair
{
enum class mode : uint8_t
{
    off,
    debug,
    automatic,
};

enum class result : uint8_t
{
    running,
    done,
    failed,
};

struct telemetry
{
    volatile uint32_t front_left_us = 0;
    volatile uint32_t front_right_us = 0;
    volatile uint32_t rear_us = 0;
    volatile uint8_t mode = 0;       // 0 off / 1 debug / 2 automatic
    volatile uint8_t step = 0;       // 自动阶段号
    volatile uint8_t down_limit = 0; // bit0 前左, bit1 前右, bit2 小摇臂

    volatile float target_vx = 0.0f; // 下发给底盘的车体速度，m/s
    volatile float target_vy = 0.0f;
    volatile float target_omega = 0.0f; // rad/s

    volatile float speed_vx = 0.0f; // chassis::measure 实测车体速度
    volatile float speed_vy = 0.0f;
    volatile float speed_omega = 0.0f;
    volatile uint8_t speed_valid = 0; // 四个轮都有新鲜反馈时为 1
};

// 调试器 Live Watch 直接看这个结构。
extern volatile telemetry debug;

pnxtypes::status init() noexcept;

void enter_debug() noexcept;
void leave() noexcept;
bool active() noexcept;
bool automatic() noexcept;

bool begin_auto(uint32_t now_ms) noexcept;
result update_auto(uint32_t now_ms, chassis::target& target) noexcept;
void stop_auto() noexcept;

// 调试模式：L2 前两臂向下，R2 小摇臂向下，○ 三臂回收起位。
void manual(uint16_t buttons, uint32_t now_ms) noexcept;
} // namespace stair