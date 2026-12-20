#pragma once

// F407 C 板临时台架入口。独占 TIM1，不启动底盘或原整臂线程。
// 默认只算数值。三线插头同时供电，关闭 PWM 不保证舵机卸力。
#include "bsp_dwt.hpp"
#include "ps2_remote.hpp"
#include "remoter.hpp"
#include "tuning.hpp"
#include "tim.h"
#include "tx_api.h"

namespace arm_bench
{
// 只在确认该通道独立驱动、有装配记录、姿态匹配且支撑可靠后配置实机。
// first_us 必须来自这只舵机在当前装配姿态的已知记录，0 表示未知。
inline constexpr bool simulate = false;
inline constexpr unsigned axis = 1; // 0 = CH1，1 = CH2
inline constexpr int first_us = 1500;
inline constexpr int window_us = 0; // 实机首次保持 0，核对后逐步设为 5、10

static_assert(axis < 2);
inline constexpr auto motor = tuning::servos[axis];
static_assert(motor.timer.instance == bsp::peripherals::tim1.instance);
static_assert(motor.output == (axis == 0 ? bsp::pwm::channel::ch1 : bsp::pwm::channel::ch2));
static_assert(window_us >= 0 && window_us <= 20 && window_us % 5 == 0);
static_assert(simulate || (first_us >= 1000 + window_us && first_us <= 2000 - window_us),
    "Missing reference or outside conservative bench limits");
inline constexpr int reference = simulate ? 1500 : first_us;
inline constexpr int radius = simulate ? 20 : window_us;
static_assert(reference - radius >= static_cast<int>(motor.min_pulse_us));
static_assert(reference + radius <= static_cast<int>(motor.max_pulse_us));

// Watch 用。0 等待松键，1 待命，2 长按确认中，3 已确认，4 点动，5 已结束，9 错误。
inline volatile unsigned stage = 0;
inline volatile int requested_us = 0;
inline volatile uint16_t keys = 0;
inline volatile bool online = false;
inline TX_THREAD thread{};
alignas(8) inline uint8_t stack[2048]{};
inline char name[] = "arm_bench";

inline void clear_timer() noexcept
{
    // 本调试入口独占 TIM1。关闭输出后把原 2000 的预装值和活动值都清零。
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    TIM1->CR1 &= ~TIM_CR1_CEN;
    TIM1->CCER = 0;
    TIM1->CCR1 = 0;
    TIM1->CCR2 = 0;
    TIM1->CCR3 = 0;
    TIM1->CCR4 = 0;
    TIM1->CNT = 0;
    TIM1->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
}

inline void finish(unsigned result) noexcept
{
    requested_us = 0;
    if constexpr (!simulate)
    {
        // 零占空比在下个更新事件生效，避免中途截短一个有效脉冲。
        TIM1->CCR1 = 0;
        TIM1->CCR2 = 0;
    }
    stage = result;
}

inline bool write_command(int us) noexcept
{
    if (us < reference - radius)
    {
        us = reference - radius;
    }
    if (us > reference + radius)
    {
        us = reference + radius;
    }
    if constexpr (!simulate)
    {
        if (servo::set_pulse_width_us(motor, static_cast<uint32_t>(us)) != pnxtypes::status::ok)
        {
            return false;
        }
    }
    requested_us = us;
    return true;
}

inline void run(ULONG)
{
    constexpr uint16_t hold = ps2_remote::button_r1;
    constexpr uint16_t confirm = hold | ps2_remote::button_triangle;
    constexpr uint16_t plus = hold | ps2_remote::button_up;
    constexpr uint16_t minus = hold | ps2_remote::button_down;
    uint32_t since = 0;
    uint32_t last_step = 0;
    uint16_t previous = 0;
    int pulse = reference;
    for (;;)
    {
        uint32_t stamp = 0;
        bool valid = false;
        const auto sample = ps2_remote::fetch(stamp, valid);
        const uint32_t now = HAL_GetTick();
        const bool fresh = valid && remotes::enabled() && now - stamp < 100U;
        const uint16_t b = fresh ? sample.buttons : 0;
        online = fresh;
        keys = b;
        if (stage >= 5)
        {
            if (fresh && b == 0)
            {
                stage = 0;
                pulse = reference;
                previous = 0;
            }
            // 结束后需松开全部按键，重新按 R1+三角形确认。
        }
        else if (!fresh)
        {
            // 掉线：立即清零输出，但回到等待松键态 0，不锁死到 5
            if (stage != 0 || requested_us != 0)
            {
                finish(0);
            }
            pulse = reference;
            previous = 0;
        }
        else if (stage == 0)
        {
            if (b == 0)
            {
                stage = 1;
            }
        }
        else if (stage == 1)
        {
            if (b == confirm)
            {
                since = now;
                stage = 2;
            }
            else if (b != 0 && b != hold && b != ps2_remote::button_triangle)
            {
                stage = 0;
            }
        }
        else if (stage == 2)
        {
            if (b != confirm)
            {
                stage = 0;
            }
            else if (now - since >= 1000U)
            {
                last_step = now;
                if (write_command(pulse))
                {
                    stage = 3;
                }
                else
                {
                    finish(9);
                }
            }
        }
        else if (stage == 3)
        {
            if (b == hold)
            {
                stage = 4;
            }
            else if (b != confirm)
            {
                finish(5);
            }
        }
        else if (b != hold && b != plus && b != minus)
        {
            finish(5);
        }
        else if (previous == hold && (b == plus || b == minus) && now - last_step >= 300U)
        {
            const int next = pulse + (b == plus ? 5 : -5);
            if (next >= reference - radius && next <= reference + radius)
            {
                if (write_command(next))
                {
                    pulse = next;
                    last_step = now;
                }
                else
                {
                    finish(9);
                }
            }
        }
        previous = b;
        tx_thread_sleep(1);
    }
}

inline void start()
{
    clear_timer();
    if (TIM1->PSC != 167U || TIM1->ARR != 19999U ||
        (TIM1->CCMR1 & (TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE)) !=
            (TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE) ||
        bsp::dwt::init() != pnxtypes::status::ok || ps2_remote::start(4) != pnxtypes::status::ok)
    {
        stage = 9;
        return;
    }
    if constexpr (!simulate)
    {
        // 仅启动选中通道，CCR=0，直到确认才有正脉宽。
        if (servo::start(motor, static_cast<uint32_t>(reference)) != pnxtypes::status::ok)
        {
            clear_timer();
            stage = 9;
            return;
        }
    }
    if (tx_thread_create(&thread, name, run, 0, stack, sizeof(stack), 5, 5, TX_NO_TIME_SLICE,
            TX_AUTO_START) != TX_SUCCESS)
    {
        clear_timer();
        stage = 9;
    }
}
} // namespace arm_bench