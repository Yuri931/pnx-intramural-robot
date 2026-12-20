#include "chassis.hpp"
#include "vision.hpp"
#include "tuning.hpp"

#include "bsp_dwt.hpp"

#include "main.h"

#include "ps2_remote.hpp"
#include "remoter.hpp"
#include "tx_api.h"
#include "user_config.hpp"

#include "bsp_pwm.hpp"
#include "servo.hpp"
#include <algorithm>
#include "led.hpp"
#include "arm.hpp"
#include <cstring>
#include "arm_bench.hpp"

volatile bool whole_arm = true;
volatile uint8_t arm_index = 0;

volatile float arm_x = tuning::arm.x0_mm;
volatile float arm_y = tuning::arm.y0_mm;

namespace
{
constexpr uint32_t remote_priority = 4;
constexpr uint32_t control_priority = 5;
constexpr ULONG control_stack_size = 4096;
TX_THREAD control_thread{};

alignas(8) uint8_t control_stack[control_stack_size]{};

constexpr uint8_t servo_count =
    static_cast<uint8_t>(sizeof(tuning::servos) / sizeof(tuning::servos[0]));

// LED 只在"该亮/该灭"变化时才写一次：WS2812 是阻塞 SPI，
// 1 kHz 循环里每帧写会拖垮控制周期。
struct led_state
{
    chassis::mode stage = chassis::mode::relax;
    bool lit = false;
    bool valid = false;
};

void show_stage(chassis::mode value) noexcept;

void update_led(led_state& state, chassis::mode stage, bool steady, uint32_t now) noexcept
{
    // steady = 整臂模式：常亮；否则以 250 ms 半周期闪。
    const bool want = steady || (((now / 250U) % 2U) == 0U);

    if (state.valid && state.stage == stage && state.lit == want)
    {
        return;
    }

    state.stage = stage;
    state.lit = want;
    state.valid = true;

    if (want)
    {
        show_stage(stage);
    }
    else
    {
        (void)led::all_off();
    }
}

bool solve_and_write(float x, float y, arm::pose& out) noexcept
{
    // 1. 工作半径限制
    const float r = std::sqrt(x * x + y * y);
    if (r > tuning::arm.reach_max_mm || r < tuning::arm.reach_min_mm)
    {
        return false;
    }

    // 2. 逆解
    if (!arm::inverse(x, y, tuning::arm.l1_mm, tuning::arm.l3_mm, tuning::arm.c_rad,
            tuning::arm.elbow_up, out))
    {
        return false;
    }

    // 3. 舵机限位
    const auto& s1 = tuning::servos[0];
    const auto& s2 = tuning::servos[1];

    float pwm1 = s1.zero_pulse_us + (out.q1 - s1.zero_angle_rad) * s1.us_per_rad;
    float pwm2 = s2.zero_pulse_us + (out.theta2 - s2.zero_angle_rad) * s2.us_per_rad;

    if (pwm1 < s1.min_pulse_us || pwm1 > s1.max_pulse_us || pwm2 < s2.min_pulse_us ||
        pwm2 > s2.max_pulse_us)
    {
        return false;
    }

    // 4. 输出舵机
    if (servo::set_angle(s1, out.q1) != pnxtypes::status::ok)
    {
        return false;
    }

    return servo::set_angle(s2, out.theta2) == pnxtypes::status::ok;
}

pnxtypes::status init_servos() noexcept
{
    for (const auto& output : tuning::servos)
    {
        auto result = servo::start(output, static_cast<uint32_t>(output.zero_pulse_us));

        if (result != pnxtypes::status::ok)
        {
            return result;
        }
    }
    return pnxtypes::status::ok;
}

void show_stage(chassis::mode value) noexcept
{
    switch (value)
    {
        case chassis::mode::current: // 台架速度环
        {
            (void)led::on(led::color::blue);
            break;
        }

        case chassis::mode::velocity: // 台架（velocity 在此兼作“台架”标记）
        {

            (void)led::on(led::color::blue);
            break;
        }
        case chassis::mode::wheel: // 整车
        {
            (void)led::on(led::color::green);
            break;
        }
        case chassis::mode::relax: // relax
            (void)led::on(led::color::white);
            break;
        default:
        {
            (void)led::on(led::color::red);
            break;
        }
    }
}

void run_control(ULONG)
{
    uint8_t bench = 0;
    chassis::mode latched = chassis::mode::relax;

    // 机械臂：整臂 / 单舵机

    arm::pose pose{};
    bool have_pose = false;
    float joint_angle[servo_count]{tuning::servos[0].zero_angle_rad,
        tuning::servos[1].zero_angle_rad};

    uint16_t last_buttons = 0;
    bool wait_neutral = true;
    uint32_t last_auto_ms = 0;
    led_state ui{};

    update_led(ui, latched, whole_arm, HAL_GetTick());

    for (;;)
    {
        chassis::mode now_mode = chassis::mode::relax;
        chassis::target target{};
        // RFID
        if (vision::update(!remotes::enabled(), now_mode, target))
        {
            latched = chassis::mode::relax;
            bench = 0;
            last_buttons = 0;
            wait_neutral = true;
            last_auto_ms = HAL_GetTick();
            update_led(ui, now_mode, false, last_auto_ms);
            chassis::set(now_mode);
            chassis::command(target);
            chassis::update();
            tx_thread_sleep(1);
            continue;
        }

        uint32_t stamp = 0;
        bool valid = false;
        const auto remote = ps2_remote::fetch(stamp, valid); // remote读数
        const uint32_t now = HAL_GetTick();
        const bool fresh = valid && now - stamp <= user_config::remoter::offline_timeout_ms;
        // 上电、手柄重连、自动结束后先等新样本回中，再允许新的按键沿。
        if (!fresh)
        {
            wait_neutral = true;
            latched = chassis::mode::relax;
        }
        if (fresh && now - last_auto_ms > 120 && remote.buttons == 0 && remote.right_x == 0 &&
            remote.right_y == 0 && remote.left_x == 0)
        {
            wait_neutral = false;
        }
        const bool online = fresh && !wait_neutral && remotes::enabled();
        const uint16_t buttons = online ? remote.buttons : 0;
        const uint16_t pressed = static_cast<uint16_t>(buttons & ~last_buttons); // 新按下的

        // ── 底盘：L1 循环 relax -> 台架 -> 整车 -> relax ────────────────────
        if ((pressed & ps2_remote::button_l1) != 0)
        {
            latched = (latched == chassis::mode::relax)      ? chassis::mode::velocity
                      : (latched == chassis::mode::velocity) ? chassis::mode::wheel
                                                             : chassis::mode::relax;
            bench = 0;
        }

        // ── 台架：L2 切换待测电机 ──────────────────────────────────────────
        if ((pressed & ps2_remote::button_l2) != 0 && latched == chassis::mode::velocity)
        {
            bench = static_cast<uint8_t>((bench + 1) % tuning::wheel_count);
        }

        // ── 机械臂：R1 切整臂/单舵机，R2 单舵机模式下换舵机 ────────────────
        if ((pressed & ps2_remote::button_r1) != 0)
        {
            whole_arm = !whole_arm;

            // 进单舵机模式时接管当前姿态，否则第一下会把臂拽回中位。
            if (!whole_arm && have_pose)
            {
                joint_angle[0] = pose.q1;
                joint_angle[1] = pose.theta2;
            }
        }

        if ((pressed & ps2_remote::button_r2) != 0 && !whole_arm)
        {
            arm_index = static_cast<uint8_t>((arm_index + 1) % servo_count);
        }

        // ── 底盘指令 ──────────────────────────────────────────────────────
        if (online && latched != chassis::mode::relax)
        {
            if (latched == chassis::mode::velocity) // 台架：速度环
            {
                now_mode = chassis::mode::velocity;
                target.velocity = remote.wheel * tuning::bench_max_velocity;
            }
            else // 整车：麦轮解算
            {
                now_mode = chassis::mode::wheel;
                target.vx = remote.right_x * tuning::body_max_velocity;
                target.vy = remote.right_y * tuning::body_max_velocity;
                target.omega = remote.left_x * tuning::body_max_omega;
            }
        }

        // ── 机械臂：与底盘模式正交，始终响应 ──────────────────────────────
        if (online)
        {
            vision::manual_claw(pressed, now);
            const bool up = (pressed & ps2_remote::button_up) != 0;
            const bool down = (pressed & ps2_remote::button_down) != 0;
            const bool left = (pressed & ps2_remote::button_left) != 0;
            const bool right = (pressed & ps2_remote::button_right) != 0;

            if (whole_arm)
            {
                float nx = arm_x;
                float ny = arm_y;
                bool moved = false;
                const float step = tuning::arm.step_mm;

                if (up) //////！！！这里要加最大限制
                {
                    ny += step;
                    moved = true;
                }
                if (down)
                {
                    ny -= step;
                    moved = true;
                }
                if (left)
                {
                    nx += step;
                    moved = true;
                }
                if (right)
                {
                    nx -= step;
                    moved = true;
                }

                arm::pose solved{};
                if (moved && solve_and_write(nx, ny, solved))
                {
                    arm_x = nx; // 更新arm_x，arm_y，pose，have_pose全局数据
                    arm_y = ny;
                    pose = solved;
                    have_pose = true;
                }
                // 解不出：目标不推进，臂停在原地等下一帧。
            }
            else
            {
                const float step = tuning::calib_step_deg * 0.01745329f;
                bool jogged = false;

                if (up)
                {
                    joint_angle[arm_index] += step;
                    jogged = true;
                }
                if (down)
                {
                    joint_angle[arm_index] -= step;
                    jogged = true;
                }

                if (jogged)
                {
                    (void)servo::set_angle(tuning::servos[arm_index], joint_angle[arm_index]);
                }
            }
        }

        update_led(ui, latched, whole_arm, now);

        chassis::select(bench);
        chassis::set(now_mode);
        chassis::command(target);
        chassis::update();
        last_buttons = buttons;
        tx_thread_sleep(1);
    }
}
} // namespace

extern "C" void app_start()
{
    // arm_bench::start();
    // return;

    (void)bsp::dwt::init();
    if (chassis::init() != pnxtypes::status::ok)
    {
        Error_Handler();
        return;
    }

    if (init_servos() != pnxtypes::status::ok) // 初始化给的是中位
    {
        Error_Handler();
        return;
    }
    if (vision::init() != pnxtypes::status::ok)
    {
        Error_Handler();
        return;
    }
    if (ps2_remote::start(remote_priority) != pnxtypes::status::ok)
    {
        Error_Handler();
        return;
    }

    if (tx_thread_create(&control_thread, const_cast<CHAR*>("chassis"), run_control, 0,
            control_stack, sizeof(control_stack), control_priority, control_priority,
            TX_NO_TIME_SLICE, TX_AUTO_START) != TX_SUCCESS)
    {
        Error_Handler();
    }
}
