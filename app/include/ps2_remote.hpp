#pragma once

#include "ps2.hpp"
#include "remoter.hpp"
#include "status.hpp"
#include <stdint.h>

namespace ps2_remote
{
// 接收机处理一帧需要时间，20 ms 足够且不丢帧。
inline constexpr uint32_t period_ms = 20;
// 摇杆中位抖动约 ±0.02，留一点余量再当 0。
inline constexpr float deadzone = 0.05f;

// 按钮位号与 PS2X 库一致。decode 已把原始字节取反，bit = 1 表示按下。
inline constexpr uint16_t button_select = 0x0001;
inline constexpr uint16_t button_l2 = 0x0100;
inline constexpr uint16_t button_r2 = 0x0200;
inline constexpr uint16_t button_l1 = 0x0400;
inline constexpr uint16_t button_r1 = 0x0800;
inline constexpr uint16_t button_up = 0x0010;
inline constexpr uint16_t button_right = 0x0020;
inline constexpr uint16_t button_down = 0x0040;
inline constexpr uint16_t button_left = 0x0080;
inline constexpr uint16_t button_triangle = 0x1000;
inline constexpr uint16_t button_circle = 0x2000;
inline constexpr uint16_t button_cross = 0x4000;
inline constexpr uint16_t button_square = 0x8000;
inline constexpr uint16_t button_start = 0x0008;
pnxtypes::status start(uint32_t priority) noexcept;

// 最近一帧。没有新帧时 valid = false，stamp 是最后一次成功解码的 HAL 毫秒。
remotes::reading fetch(uint32_t& stamp_ms, bool& valid) noexcept;

// 上机第一层验证用：GDB 里直接 watch ps2_remote::last_raw.bytes，
// 期望 [0]=0xFF、[1]=0x73、[2]=0x5A；last_sample 看摇杆，last_ms 判失联。
extern remotes::ps2::frame last_raw;
extern remotes::ps2::sample last_sample;
extern uint32_t last_ms;
} // namespace ps2_remote
