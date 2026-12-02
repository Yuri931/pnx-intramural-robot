#include "ps2_remote.hpp"

#include "bsp_dwt.hpp"
#include "bsp_gpio.hpp"
#include "bsp_spi.hpp"
#include "main.h"
#include "tuning.hpp"
#include "tx_api.h"

namespace ps2_remote
{
namespace
{
constexpr ULONG stack_size = 2048;
// 一帧 9 字节 @328 kHz 约 0.22 ms，5 ms 超时足够且不会把 20 ms 周期拖长。
constexpr uint32_t transfer_timeout_ms = 5;

// CS 低有效，而 gpio::config 的 active 默认是 high
// （boards/wrapper/f407_cboard/include/config.hpp:58）。这里必须显式给 low，
// 否则 set_active(cs, true) 会把 CS 拉高，手柄永远不被选中，读回来全是 0xFF。
// 引脚与 SPI 实例统一放在 tuning.hpp：接的是用户排针 SPI2（CS=PB12）。

TX_THREAD thread{};
alignas(8) uint8_t stack[stack_size]{};

remotes::reading snapshot{}; // 摇杆数据快照
uint32_t snapshot_ms = 0;    // 快照时间
bool snapshot_valid = false; // 成功收到快照

// CS 拉低 → 9 字节 → CS 拉高。阻塞方式（不走中断）：164 kHz 下一帧约 0.44 ms，
// 在 20 ms 周期里可忽略，也就不用管 SPI 中断在 bsp 层是否被使能。
bool transfer(const uint8_t* tx, uint8_t* rx) noexcept
{
    if (bsp::gpio::set_active(tuning::ps2_cs, true) != pnxtypes::status::ok)
    {
        return false;
    }
    // 片选建立时间：手柄从 CS 拉低到第一个时钟沿要留余量，否则首字节采样在拐点上。
    bsp::dwt::delay_us(tuning::ps2_cs_setup_us);
    bool ok = true;
    for (uint8_t i = 0; i < remotes::ps2::frame_size; ++i)
    {
        if (bsp::spi::transmit_receive(tuning::ps2_spi, &tx[i], &rx[i], 1, transfer_timeout_ms) !=
            pnxtypes::status::ok)
        {
            ok = false;
            break;
        }
        bsp::dwt::delay_us(16);
    }
    // 收发失败也必须把 CS 抬回去，否则总线一直被占，下一帧必定失败。
    (void)bsp::gpio::set_active(tuning::ps2_cs, false);
    return ok;
}

// 手柄上电可能是数字模式（ID 0x41），此时 5..8 字节不是模拟量，decode 会一直拒帧。
// 0x43 进配置 → 0x44 打开模拟并锁定（byte4 = 0x01 防止误按 ANALOG 键切回）→ 0x4F 退出，
// 之后才能用 0x42 正常读。成功后 raw[1] 应该变成 0x73。
void enter_analog() noexcept
{
    static constexpr uint8_t enter[remotes::ps2::frame_size]{0x01, 0x43, 0x00, 0x01, 0x00, 0x00,
        0x00, 0x00, 0x00};
    static constexpr uint8_t analog[remotes::ps2::frame_size]{0x01, 0x44, 0x00, 0x01, 0x00, 0x00,
        0x00, 0x00, 0x00};
    static constexpr uint8_t leave[remotes::ps2::frame_size]{0x01, 0x4F, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00};
    uint8_t rx[remotes::ps2::frame_size]{};
    if (!transfer(enter, rx))
    {
        return;
    }
    tx_thread_sleep(20);
    if (!transfer(analog, rx))
    {
        return;
    }
    tx_thread_sleep(20);
    (void)transfer(leave, rx);
    tx_thread_sleep(20);
}

// 手柄没有拨杆：把按钮翻译成 driver 层的档位语义，控制线程就不用区分输入设备。
// 按住 L1 = 台架，按住 R1 = 整车，都不按 = 停；台架里 L2 选电流环/速度环，R2 轮换电机。
remotes::reading translate(const remotes::ps2::sample& sample) noexcept
{
    remotes::reading reading{};
    reading.buttons = sample.buttons;
    if ((sample.buttons & button_l1) != 0U)
    {
        reading.left_sw = remotes::sw_state::mid; // 台架
    }
    else if ((sample.buttons & button_r1) != 0U)
    {
        reading.left_sw = remotes::sw_state::up; // 整车
    }
    reading.right_sw =
        (sample.buttons & button_l2) != 0U ? remotes::sw_state::low : remotes::sw_state::mid;
    reading.button = (sample.buttons & button_r2) != 0U;
    reading.wheel = sample.ly;    // 台架给定：左摇杆前后
    reading.right_x = sample.ly;  // 整车 vx
    reading.right_y = -sample.lx; // 整车 vy
    reading.left_x = -sample.rx;  // 整车 omega
    return reading;
}

void publish(const remotes::reading& value) noexcept
{
    TX_INTERRUPT_SAVE_AREA
    TX_DISABLE
    snapshot = value;
    snapshot_ms = HAL_GetTick();
    snapshot_valid = true;
    TX_RESTORE
}

void run(ULONG) // 线程入口
{
    static constexpr uint8_t query[remotes::ps2::frame_size]{0x01, 0x42, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00};
    uint8_t rx[remotes::ps2::frame_size]{};
    (void)bsp::gpio::set_active(tuning::ps2_cs, false);

    tx_thread_sleep(50);
    enter_analog(); // 进入模拟模式

    for (;;)
    {
        if (transfer(query, rx))
        {
            remotes::ps2::frame raw{};
            for (uint8_t i = 0; i < remotes::ps2::frame_size; ++i)
            {

                raw.bytes[i] = rx[i];
            }
            if (raw.bytes[1] == 0x79U)
            {
                raw.bytes[1] = 0x73U;
            }
            remotes::ps2::sample sample{};
            if (remotes::ps2::decode(raw, sample, deadzone) == pnxtypes::status::ok)
            {
                last_raw = raw;
                last_sample = sample;
                last_ms = HAL_GetTick();
                publish(translate(sample));
            }
        }
        // 解码失败就不发布：控制线程按 offline_timeout_ms 判失联，自动回 relax。
        tx_thread_sleep(period_ms);
    }
}
} // namespace

// 不在匿名 namespace 里：上机时要在 GDB 里按名字 watch，符号必须带外部链接。
remotes::ps2::frame last_raw{};
remotes::ps2::sample last_sample{};
uint32_t last_ms = 0;

pnxtypes::status start(uint32_t priority) noexcept
{
    const auto created = tx_thread_create(&thread, const_cast<CHAR*>("ps2"), run, 0, stack,
        sizeof(stack), priority, priority, TX_NO_TIME_SLICE, TX_AUTO_START);
    return created == TX_SUCCESS ? pnxtypes::status::ok : pnxtypes::status::error;
}

remotes::reading fetch(uint32_t& stamp_ms, bool& valid) noexcept
{
    TX_INTERRUPT_SAVE_AREA
    TX_DISABLE
    const auto value = snapshot;
    stamp_ms = snapshot_ms;
    valid = snapshot_valid;
    TX_RESTORE
    return value;
}
} // namespace ps2_remote
