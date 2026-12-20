#include "tx_api.h"
#include "main.h"
#include "crc.h"
#include "dma.h"
#include "can.h"
#include "spi.h"
#include "spi2.hpp"
#include "tim.h"
#include "usart.h"
#include "usb_otg.h"
#include "gpio.h"

extern "C" void SystemClock_Config(void);
extern "C" void PeriphCommonClock_Config(void);

extern "C"
{
    SPI_HandleTypeDef hspi2;
}

// SPI2 is the C board user header: CS PB12, SCK PB13, MISO PB14, MOSI PB15.
// The IOC has no SPI2 block, so clock, pins and handle are set up here instead of in a
// generated MX_SPI2_Init(). HAL_SPI_MspInit() only knows SPI1 and stays a no-op for this
// handle, which is why the GPIO work is explicit.
// PS2 receivers tolerate far less than 10 MHz; APB1 = 42 MHz, /128 gives 328.125 kHz.
static void board_init_spi2(void)
{
    __HAL_RCC_SPI2_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitTypeDef pin{};
    pin.Mode = GPIO_MODE_AF_PP;
    pin.Pull = GPIO_PULLUP;
    pin.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    pin.Alternate = GPIO_AF5_SPI2;
    pin.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    HAL_GPIO_Init(GPIOB, &pin);

    // CS is plain output: SPI2 uses software NSS, so PB12 must idle high (receiver not
    // selected) and must never be driven by the peripheral.
    pin.Mode = GPIO_MODE_OUTPUT_PP;
    pin.Pull = GPIO_NOPULL;
    pin.Speed = GPIO_SPEED_FREQ_LOW;
    pin.Pin = GPIO_PIN_12;
    HAL_GPIO_Init(GPIOB, &pin);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);

    hspi2.Instance = SPI2;
    hspi2.Init.Mode = SPI_MODE_MASTER;
    hspi2.Init.Direction = SPI_DIRECTION_2LINES;
    hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi2.Init.CLKPolarity = SPI_POLARITY_HIGH; // CPOL = 1
    hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;      //  CPHA = 1  → SPI Mode 3
    hspi2.Init.NSS = SPI_NSS_SOFT;
    // 手柄排线是长杜邦线，328 kHz（/128）下实测帧头位错位（FF E7 A0，应为 FF 73 5A）；
    // 降到 164 kHz（/256），一帧 9 字节也只要 0.44 ms，20 ms 周期完全够。
    // SPI2 挂在 APB1（42 MHz），/256 已经是这个外设能达到的最慢档。
    hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256; // 分频 256
    hspi2.Init.FirstBit = SPI_FIRSTBIT_LSB;                   //// 低位先发
    hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi2.Init.CRCPolynomial = 10;
    if (HAL_SPI_Init(&hspi2) != HAL_OK)
    {
        Error_Handler();
    }
}

// static void board_init_tim1_servo(void)
// {
//     htim1.Init.Prescaler = 168 - 1;
//     __HAL_TIM_SET_PRESCALER(&htim1, 168 - 1);
//     __HAL_TIM_SET_AUTORELOAD(&htim1, 20000 - 1);
//     __HAL_TIM_SET_COUNTER(&htim1, 0);
//     // PSC 是影子寄存器，要靠更新事件装载。手动打一次 UG，否则第一帧
//     // 还按 4 MHz 跑，周期和脉宽都不对（UG 会置 UIF，顺手清掉）。
//     htim1.Instance->EGR = TIM_EGR_UG;
//     __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
// }

int main(void)
{

    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_CAN1_Init();
    MX_CAN2_Init();
    MX_SPI1_Init();
    board_init_spi2();
    MX_TIM1_Init();

    MX_TIM2_Init();
    MX_TIM4_Init();
    MX_TIM5_Init();
    MX_TIM8_Init();
    MX_TIM10_Init();
    MX_USART3_UART_Init();
    MX_CRC_Init();
    MX_USART6_UART_Init();
    MX_USART1_UART_Init();
    MX_USB_OTG_FS_PCD_Init();
    MX_USART2_UART_Init();
    MX_TIM7_Init();
    tx_kernel_enter();
    return 1;
}
