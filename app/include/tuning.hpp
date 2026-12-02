#pragma once

// 机械装配完成前就能用的台架参数：轮半径、装配方向符号、速度环初值。
// 这些值上整车后需要换成实测值；量出来之前不要相信任何"能动就行"的数字。

#include "bsp_can.hpp"
#include "bsp_gpio.hpp"
#include "bsp_pwm.hpp"
#include "servo.hpp"

namespace tuning
{
inline constexpr uint8_t wheel_count = 4;

// C610 挂在 C 板的 CAN1（PD0/PD1，CubeMX 里已配 1 Mbps 经典帧）。
// 改接 CAN2（PB5/PB6）时只需把这里换成 can2，运动学与 PID 都不用动。
inline constexpr bsp::can::handle drive_bus = bsp::can::handle::can1;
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

// 速度环初值。给定是轮侧角速度 rad/s，输出是 C610 电流计数（±10000 对应 ±10 A）。
// kp=0.1 在 rad/s 量纲下等于没给：10 rad/s 的误差只出 1 个计数，电机不会转。
// 200 是起步值：误差 10 rad/s 出 2000 计数（2 A，正好被下面的 20% 限幅截住）。
struct speed_pid_config
{
    float kp = 200.0f;
    float ki = 0.0f;
    float kd = 0.0f;
    float max_output = 2000.0f; // 电流计数 ±10000 对应 ±10 A，20% 电流
    float max_iout = 300.0f;    // 积分限幅 ±3 A
};

inline constexpr speed_pid_config speed_pid[wheel_count]{
    {200.0f, 0.0f, 0.0f, 2000.0f, 300.0f}, // 左前
    {200.0f, 0.0f, 0.0f, 2000.0f, 300.0f}, // 右前
    {200.0f, 0.0f, 0.0f, 2000.0f, 300.0f}, // 左后
    {200.0f, 0.0f, 0.0f, 2000.0f, 300.0f}  // 右后
};
// 首版只放 20% 电流：台架确认方向和响应后再改回 10000。

// 台架指令幅值：遥控摇杆满量程对应的给定。
inline constexpr float bench_max_current = 3000.0f; // 空载试转先给 30% 电流
inline constexpr float bench_max_velocity = 5.0f;   // rad/s，约 95 rpm 输出轴，台架不要给太高
inline constexpr float body_max_velocity = 2.0f;    // 整车平移 m/s
inline constexpr float body_max_omega = 3.0f;       // 整车自转 rad/s

// ── 遥控选型 ─────────────────────────────────────────────────────────────
// true = PS2 手柄（app/src/ps2_remote.cpp，SPI 六针接收机）；false = DBUS 接收机（UART）。
// 接线与按钮映射都归 ps2_remote 模块管，这里只留一个开关。
inline constexpr bool remote_use_ps2 = true;

// PS2 接收机接 C 板「用户 SPI」排针，即 SPI2；板载 BMI088 占的是 SPI1（PB3/PB4/PA7），
// 那组引脚在 PCB 上只连到 IMU，外壳排针没有引出，接手柄会读全 0。
// 引脚对应：SCK=PB13、MISO=PB14、MOSI=PB15、CS=PB12（SPI2_NSS 当普通输出用）。
inline constexpr auto ps2_spi = bsp::spi::handle::spi2;
inline constexpr bsp::gpio::config ps2_cs{bsp::gpio::port::b, 12, bsp::active_level::low};
// 手柄要求片选拉低后先稳住再打时钟。实测直接发送时读回的帧头是错位的
// （期望 FF 73 5A，实得 FF E7 A0），加 5 us 建立时间排除这一项。
inline constexpr uint32_t ps2_cs_setup_us = 10;

// TIM1 周期由 F407 的 CubeMX 配置统一设置；这里只配置各舵机脉宽范围。
inline constexpr servo::config servos[] = {
    {bsp::peripherals::tim1, bsp::pwm::channel::ch1, 500, 2500, servo::servo_role::base, 1.5707964f,
        1500.0f, 636.6f}, // 大臂：水平时为中位
    {bsp::peripherals::tim1, bsp::pwm::channel::ch2, 500, 2500, servo::servo_role::elbow, 0.0f,
        1500.0f, 636.6f}, // 小臂：指向 +x 时为中位

};

inline constexpr float calib_step_deg = 0.5f; // 单舵机微调步长,度

struct arm_config
{
    float l1_mm = 150.0f;       // 大臂 O->E
    float l3_mm = 150.0f;       // 长臂 E->P
    float c_rad = 2.0943951f;   // theta2 = phi + C，装配后标定（先给 120deg）
    float step_mm = 5.0f;       // 方向键步长
    float reach_min_mm = 20.0f; // 软限位，避开原点和奇异
    float reach_max_mm = 290.0f;
    float x0_mm = 0.0f; // 上电目标
    float y0_mm = 150.0f;
    bool elbow_up = true;
};

inline constexpr arm_config arm{};

} // namespace tuning
