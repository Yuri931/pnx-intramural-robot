#pragma once

#include "bsp_can.hpp"
#include "bsp_gpio.hpp"
#include "bsp_pwm.hpp"
#include "servo.hpp"

namespace tuning
{
inline constexpr uint8_t wheel_count = 4;

inline constexpr bsp::can::handle drive_bus = bsp::can::handle::can1;
inline constexpr bsp::can::config drive_config{drive_bus, bsp::can::id_type::standard};
// manager 内部的总线槽位，四个电调共用一条。
inline constexpr uint8_t drive_slot = 0;         // 总线通道，8各槽位
inline constexpr uint16_t feedback_base = 0x201; // C610 出厂 ID 0x201..0x204
inline constexpr uint32_t tx_period_us = 1000;
inline constexpr float control_period_s = 0.001f;

// 机械参数：装上麦轮后实测，单位 m。
inline constexpr float wheel_radius = 0.038f; // 车轮半径
inline constexpr float half_length = 0.099f;  // 轮轴到车体中心纵向距离
inline constexpr float half_width = 0.136f;   // 轮轴到车体中心横向距离

// 顺序：左前、右前、左后、右后。
inline constexpr float direction[wheel_count]{1.0f, -1.0f, 1.0f, -1.0f};

// 速度环初值。给定是轮侧角速度 rad/s，输出是 C610 电流计数（±10000 对应 ±10 A）。
// kp=0.1 在 rad/s 量纲下等于没给：10 rad/s 的误差只出 1 个计数，电机不会转。
// 200 是起步值：误差 10 rad/s 出 2000 计数（2 A，正好被下面的 20% 限幅截住）。
struct speed_pid_config
{
    float kp = 200.0f;
    float ki = 0.0f;
    float kd = 0.0f;
    float max_output = 3000.0f; // 电流计数3 A，
    float max_iout = 300.0f;    // 积分限幅 ±3 A
};

inline constexpr speed_pid_config speed_pid[wheel_count]{
    {1200.0f, 300.0f, 0.0f, 3000.0f, 300.0f}, // 左前
    {2000.0f, 300.0f, 0.0f, 3000.0f, 300.0f}, // 右前
    {2000.0f, 100.0f, 0.0f, 3000.0f, 300.0f}, // 左后
    {2000.0f, 100.0f, 0.0f, 3000.0f, 300.0f}  // 右后
};
// 首版只放 20% 电流：台架确认方向和响应后再改回 10000。

// 台架指令幅值：遥控摇杆满量程对应的给定。
inline constexpr float bench_max_current = 3000.0f; // 空载试转先给 30% 电流
inline constexpr float bench_max_velocity = 20.0f;  // rad/s，约 95 rpm 输出轴，台架不要给太高
inline constexpr float body_max_velocity = 0.60f;   // 整车平移 m/s
inline constexpr float body_max_omega = 1.50f;      // 整车自转 rad/s

inline constexpr float body_linear_decel = 1.0f;   // 平移减速 m/s²
inline constexpr float body_angular_decel = 0.10f; // 自转减速 rad/s²

// 引脚对应：SCK=PB13、MISO=PB14、MOSI=PB15、CS=PB12
inline constexpr auto ps2_spi = bsp::spi::handle::spi2;
inline constexpr bsp::gpio::config ps2_cs{bsp::gpio::port::b, 12, bsp::active_level::low};

inline constexpr uint32_t ps2_cs_setup_us = 5; // 稳定cs

// TIM1 周期由 F407 的 CubeMX 配置统一设置；这里只配置各舵机脉宽范围。
inline constexpr servo::config servos[] = {
    {bsp::peripherals::tim1, bsp::pwm::channel::ch1, 1000, 2000, servo::servo_role::base,
        0.83775804f, 1500.0f, 636.6f}, // 大臂：水平时为中位
    {bsp::peripherals::tim1, bsp::pwm::channel::ch2, 900, 1900, servo::servo_role::elbow,
        2.05948852f, 1500.0f, -636.6f}, // 小臂：指向 +x 时为中位

};

inline constexpr float calib_step_deg = 2.0f; // 单舵机微调步长,度

struct arm_config
{
    float l1_mm = 190.0f;      // 大臂 O->E
    float l3_mm = 190.0f;      // 小臂 E->P
    float c_rad = 3.23758576f; // theta2 = phi + C，装配后标定（先给 120deg）
    float step_mm = 10.0f;     // 方向键步长
    // float reach_min_mm = 20.0f; // 软限位，避开原点和奇异
    // float reach_max_mm = 290.0f;
    float x0_mm = 199.84467f; // 上电目标
    float y0_mm = -34.33959f;
    bool elbow_up = true;
    float grip_width = 100.0f; // 小臂末端到夹爪中心的距离
    // float x_min_mm = -290.0f;
    // float x_max_mm = 290.0f;
    // float y_min_mm = -290.0f;
    // float y_max_mm = 290.0f;
    uint32_t step_period_ms = 100; // 按住方向键时，每 100 ms 走一步
    uint32_t reset_base_us = 1500; // 复位
    uint32_t reset_elbow_us = 1500;
    uint32_t reset_step_us = 3; // 缓冲
    uint32_t reset_period_ms = 20;
};

inline constexpr arm_config arm{};

// 台阶摇臂：前左 TIM8_CH1(PI5)、前右 TIM8_CH2(PI6)、小摇臂 TIM8_CH3(PI7)。
struct stair_arm_config
{
    servo::config servo_cfg;
    uint32_t home_us; // 收起位脉宽
    uint32_t down_us; // 向下软限位脉宽
};

// ！！！下面 home_us/down_us 是占位值，必须按实机标定后修改！！！
// 脉宽到 down_us 就是“向下到限位”，与方向本身无关：
// down_us < home_us 表示减小脉宽是向下，down_us > home_us 表示增大脉宽是向下。
// 如果左右大摇臂是镜像安装，两侧的 down_us 通常一个小于 1500、一个大于 1500。
inline constexpr stair_arm_config stair_arms[] = {
    {{bsp::peripherals::tim1, bsp::pwm::channel::ch4, 500, 2500, servo::servo_role::stair, 0.0f,
         1500.0f, 1.0f},
        1500, 990}, // 前左大摇臂
    {{bsp::peripherals::tim8, bsp::pwm::channel::ch2, 500, 2500, servo::servo_role::stair, 0.0f,
         1500.0f, 1.0f},
        1500, 2010}, // 前右大摇臂
    {{bsp::peripherals::tim8, bsp::pwm::channel::ch3, 500, 2500, servo::servo_role::stair, 0.0f,
         1500.0f, 1.0f},
        1500, 900}, // 底盘小摇臂
};

struct stair_config
{
    uint32_t period_ms = 20;            // 摇臂控制节拍
    float pulse_rate_us_per_s = 350.0f; // 摇臂脉宽变化速度，us/s
    float accel_mps2 = 0.5f;            // 自动阶段车速斜坡，m/s²

    float climb_velocity = 0.15f;     // S1/S2：前臂下压、前移时的车速，m/s
    float pull_velocity = 0.15f;      // S3/S4：小臂下压、前拉时的车速，m/s
    float debug_velocity_max = 0.25f; // 调试模式平移限速，m/s
    float debug_omega_max = 1.0f;     // 调试模式自转限速，rad/s

    uint32_t down_timeout_ms = 3000;    // 前臂或小臂未到限位的超时
    uint32_t retract_timeout_ms = 3000; // 归位超时
    uint32_t press_hold_ms = 300;       // 前臂到位后保持时间
    uint32_t advance_ms = 1500;         // 前臂保持下压继续前移的时间
    uint32_t pull_ms = 800;             // 小臂到位后继续前拉的时间
};

inline constexpr stair_config stair{};

} // namespace tuning
