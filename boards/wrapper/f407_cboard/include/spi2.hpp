#pragma once

#include "main.h"

// SPI2 drives the user header (PB12 CS, PB13 SCK, PB14 MISO, PB15 MOSI).
// f407_cboard.ioc does not describe SPI2, and boards/cubemx/** is generated code, so the
// handle lives here and board_init_spi2() in src/init.cpp owns clock/GPIO/Init.
// If CubeMX later gains an SPI2 block, delete both and use the generated one.
extern "C"
{
extern SPI_HandleTypeDef hspi2;
}
