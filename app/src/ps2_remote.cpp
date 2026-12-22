#include "ps2_remote.hpp"

#include "bsp_dwt.hpp"
#include "bsp_gpio.hpp"
#include "bsp_spi.hpp"
#include "main.h"
#include "tuning.hpp"
#include "tx_api.h"
#include "user_config.hpp"

namespace ps2_remote
{
// Cortex Live Watch 展开 ps2_remote::diag。只由遥控线程写，控制线程仍用 fetch。
struct diagnostics
{
    uint32_t polls = 0;       // 普通查询次数
    uint32_t io_errors = 0;   // GPIO 或 SPI 调用失败（含配置命令）
    uint32_t bad_frames = 0;  // SPI 已完成，但帧头或模式不符合要求
    uint32_t good_frames = 0; // 收到有效模拟帧
    uint32_t retries = 0;     // 重新配置次数
    bool io_ok = false;       // 最近一次普通查询的 SPI 传输结果
    bool waiting = true;      // 等待松开按键、摇杆回中
    bool permitted = false;   // RFID 遥控权限
};

volatile diagnostics diag{};

namespace
{
constexpr ULONG stack_size = 2048;
constexpr uint32_t retry_interval_ms = 500;
constexpr uint32_t timeout_ms = user_config::remoter::offline_timeout_ms;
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
template <unsigned N> bool transfer(const uint8_t (&tx)[N], uint8_t* rx) noexcept
{
    static_assert(N <= remotes::ps2::frame_size);
    if (bsp::gpio::set_active(tuning::ps2_cs, true) != pnxtypes::status::ok)
    {
        ++diag.io_errors;
        return false;
    }
    // 片选建立时间：手柄从 CS 拉低到第一个时钟沿要留余量，否则首字节采样在拐点上。
    bsp::dwt::delay_us(tuning::ps2_cs_setup_us);
    bool ok = true;
    for (uint8_t i = 0; i < N; ++i)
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
    if (bsp::gpio::set_active(tuning::ps2_cs, false) != pnxtypes::status::ok)
    {
        ok = false;
    }
    if (!ok)
    {
        ++diag.io_errors;
    }
    return ok;
}

// 按 PS2X 的顺序请求模拟模式。配置结束后用下一次 0x42 查询实际确认。
// 0x43 的第 4 字节决定进入/退出。0x4F 用来设置返回数据格式。
void enter_analog() noexcept
{
    static constexpr uint8_t enter[]{1, 0x43, 0, 1, 0};
    static constexpr uint8_t analog[]{1, 0x44, 0, 1, 3, 0, 0, 0, 0};
    static constexpr uint8_t leave[]{1, 0x43, 0, 0, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A};
    uint8_t rx[remotes::ps2::frame_size]{};
    if (transfer(enter, rx))
    {
        tx_thread_sleep(20);
        (void)transfer(analog, rx);
    }
    // 即使中间失败，也尝试退出配置，避免设备一直停在配置态。
    tx_thread_sleep(20);
    (void)transfer(leave, rx);
    tx_thread_sleep(20);
}

// 底盘模式由 app_main.cpp 处理，保持原摇杆映射。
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
    (void)bsp::gpio::set_active(tuning::ps2_cs, false);

    tx_thread_sleep(50);
    // 先正常轮询，已在模拟模式就不打断。连续失联后才触发配置。
    uint32_t last_good = HAL_GetTick();
    uint32_t last_retry = last_good - retry_interval_ms;

    for (;;)
    {
        remotes::ps2::frame raw{};
        ++diag.polls;
        const bool received = transfer(query, raw.bytes);
        const uint32_t now = HAL_GetTick();
        diag.io_ok = received;
        diag.permitted = remotes::enabled();
        if (now - last_good > timeout_ms || !diag.permitted)
        {
            diag.waiting = true;
        }
        bool valid = false;
        remotes::ps2::sample sample{};
        if (received)
        {
            // 调试用原始帧在解码前保存。0x41、0xF3、全 FF 等也可以观察。
            last_raw = raw;
            if (raw.bytes[1] == 0x79U)
            {
                raw.bytes[1] = 0x73U;
            }
            // RFID 禁用时设备层会直接返回中立值，需先独立检查帧头。
            valid = raw.bytes[0] == 0xFF && raw.bytes[2] == 0x5A &&
                    (raw.bytes[1] == 0x73 || raw.bytes[1] == 0x53) &&
                    remotes::ps2::decode(raw, sample, deadzone) == pnxtypes::status::ok;
            if (!valid)
            {
                ++diag.bad_frames;
            }
        }
        if (valid)
        {
            last_good = now;
            last_ms = now;
            last_sample = sample;
            ++diag.good_frames;
            // 防止重连时仍按住 SELECT / L1 造成误切换。先松键、回中再允许控制。
            if (diag.permitted && sample.buttons == 0 && sample.lx == 0 && sample.ly == 0 &&
                sample.rx == 0 && sample.ry == 0)
            {
                diag.waiting = false;
            }
            if (!diag.waiting && diag.permitted)
            {
                publish(translate(sample));
            }
        }
        else if (now - last_good > timeout_ms && now - last_retry >= retry_interval_ms)
        {
            last_retry = now;
            ++diag.retries;
            enter_analog();
        }
        // 坏帧和配置命令均不刷新控制快照，保留 app_main 的失联保护。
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
