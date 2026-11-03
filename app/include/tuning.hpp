#pragma once

// 机械装配完成前就能用的台架参数：轮半径、装配方向符号、速度环初值。
// 这些值上整车后需要换成实测值；量出来之前不要相信任何"能动就行"的数字。

#include "bsp_can.hpp"

namespace tuning
{
inline constexpr uint8_t wheel_count = 4;

// C610 挂在 FDCAN2（PB5/PB6，CubeMX 里已配 1 Mbps 经典帧）；FDCAN1 留给 DM 电机 IMU。
inline constexpr bsp::can::handle drive_bus = bsp::can::handle::fdcan2;
inline constexpr bsp::can::config drive_config{drive_bus, bsp::can::id_type::standard};
// manager 内部的总线槽位，与上面的物理总线编号无关，四个电调共用一条即可。
inline constexpr uint8_t drive_slot = 0;         // 总线通道，8各槽位
inline constexpr uint16_t feedback_base = 0x201; // C610 出厂 ID 0x201..0x204
inline constexpr uint32_t tx_period_us = 1000;
inline constexpr float control_period_s = 0.001f;

// 机械参数：装上麦轮后实测，单位 m。
inline constexpr float wheel_radius = 0.030f; // 车轮半径
inline constexpr float half_length = 0.140f;  // 轮轴到车体中心纵向距离
inline constexpr float half_width = 0.140f;   // 轮轴到车体中心横向距离

// 每个轮子单独的方向符号：装配反了只改这里，不动运动学。
// 顺序：左前、右前、左后、右后。
inline constexpr float direction[wheel_count]{1.0f, -1.0f, 1.0f, -1.0f}; // 修正方向

// 速度环初值。输入 rad/s，输出 C610 电流计数（±10000 对应 ±10 A）。
// 台架空载从 kp=0.1 起调，先把 ki/kd 保持 0，等稳态误差出来再加积分。
inline constexpr float speed_kp = 0.1f;
inline constexpr float speed_ki = 0.0f;
inline constexpr float speed_kd = 0.0f;
inline constexpr float speed_max_output = 10000.0f;
inline constexpr float speed_max_iout = 2000.0f;

// 台架指令幅值：遥控摇杆满量程对应的给定。
inline constexpr float bench_max_current = 3000.0f; // 空载试转先给 30% 电流
inline constexpr float bench_max_velocity = 30.0f;  // rad/s 量级
inline constexpr float body_max_velocity = 1.0f;    // 整车平移 m/s
inline constexpr float body_max_omega = 3.0f;       // 整车自转 rad/s
} // namespace tuning
